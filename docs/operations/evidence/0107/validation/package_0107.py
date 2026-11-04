"""Validate and atomically archive a new, immutable collision candidate package."""
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import zlib
from datetime import datetime, timezone, timedelta
from pathlib import Path

root = Path(__file__).resolve().parents[3]
logs = root / 'out/logs/collision-0107'
stage = root / 'out/staging/flash-0107'
dest = root / 'docs/operations/evidence/0107'
build = root / 'app/build/BenchSteering'
version = 'patrol-chassis-0.2.107'
assert not dest.exists(), 'Never overwrite immutable evidence'
assert not stage.exists() or '--resume-stage' in sys.argv, 'Failed staging requires explicit resume'
before = re.findall(r'^FAIL: (.+)$', (logs/'baseline-tests.log').read_text(encoding='utf-8-sig'), re.M)
after_text = (logs/'full-tests-final.log').read_text(encoding='utf-8-sig')
after = re.findall(r'^FAIL: (.+)$', after_text, re.M)
assert len(before) == 10 and len(after) == 9 and set(after) <= set(before)
assert 'Ran 59 tests' in after_text and 'FAILED (failures=9)' in after_text and '\nERROR:' not in after_text
stage.mkdir(parents=True,exist_ok=True)
validation = stage/'validation'; validation.mkdir(exist_ok=True)
artifacts = stage/'artifacts'; artifacts.mkdir(exist_ok=True)

def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def writejson(p, data): p.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def run(args, name):
    env = os.environ.copy(); env['PYTHONUTF8'] = '1'
    result = subprocess.run(list(map(str,args)),cwd=root,env=env,capture_output=True,encoding='utf-8',errors='replace')
    (validation/name).write_text(result.stdout+result.stderr,encoding='utf-8')
    assert result.returncode == 0, name + ': ' + (result.stdout+result.stderr)[-2000:]
    return result.stdout

for name in ('baseline-tests.log','full-tests-final.log','arm-build-final.log','can2-stack-final.log'):
    shutil.copy2(logs/name,validation/name)
run([sys.executable,'-X','utf8','tools/verify_bench_stack.py',build],'bench-stack.log')
run([sys.executable,'-X','utf8','tools/verify_can2_stack.py',build],'can2-stack.log')
run(['pwsh','-NoProfile','-File','platform/tools/validate_flash_layout.ps1','-BootLinker',
     'platform/targets/stm32f105_abox_boot/STM32F105xx_FLASH.ld','-AppLinker','app/STM32F105xx_FLASH.ld'],'layout.log')
boot_path = root/'platform/targets/stm32f105_abox_boot/dist/ABox_Boot.bin'
run([sys.executable,'platform/targets/stm32f105_abox_boot/tools/verify_boot_artifact.py',boot_path],'frozen-boot.log')
run([sys.executable,'tools/artifact_store.py','--root',root,'--stage',root/'out/candidates/bench-drive',
     '--destination','out/candidates/bench-drive','--validate-only'],'candidate-validation.log')
candidate = json.loads((root/'out/candidates/bench-drive/candidate.manifest.json').read_text())
app_path = build/'Patrol_Vehicle_Chassis_App.bin'
app = app_path.read_bytes(); boot = boot_path.read_bytes()
assert sha(app_path) == candidate['sha256'].lower() and candidate['version'] == version
assert candidate['active_car'] == 0 and candidate['actuation_enabled'] and not candidate['startup_permit']
assert app == (root/'out/candidates/bench-drive/Patrol_Vehicle_Chassis_App.bin').read_bytes()
assert sha(boot_path) == '981409ef107d5f5c56a1a80fce107c0292e2c1165668c0279ba6158f24a61c63'
assert len(boot) == 0x8000 and len(app) <= 0x36000
assert ('PATROL_VEHICLE_CHASSIS_FW_VERSION='+version).encode() in app
sp, reset = struct.unpack_from('<II',app)
assert 0x20000000 <= sp <= 0x20010000 and sp % 8 == 0 and reset & 1
assert 0x08008000 <= (reset & ~1) < 0x08008000 + len(app)
(stage/'Patrol_Vehicle_Chassis_Full.bin').write_bytes(boot+app)
for suffix in ('bin','elf','map'):
    shutil.copy2(build/('Patrol_Vehicle_Chassis_App.'+suffix),artifacts)
shutil.copy2(root/'out/candidates/bench-drive/candidate.manifest.json',artifacts)
run([sys.executable,'tools/make_bootstate_image.py','--app',artifacts/'Patrol_Vehicle_Chassis_App.bin',
     '--version',version,'--state-a',stage/'BootState_A.bin','--state-b',stage/'BootState_B.bin'],'state-create.log')
template = root/'docs/operations/evidence/2026-10-27-target-commit-flash-20261027-112403-819758/verify-state-0.2.102.c'
verifier = template.read_text().replace('patrol-chassis-0.2.102',version)
verifier = re.sub(r'assert\(app_size == \d+\);',f'assert(app_size == {len(app)});',verifier)
(validation/'verify-state.c').write_text(verifier,encoding='utf-8')
run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-I'+str(root/'platform/components/boot_v2/include'),
     '-I'+str(root/'platform/components/core/include'),validation/'verify-state.c',
     root/'platform/components/boot_v2/src/abox_boot_v2_state.c',root/'platform/components/boot_v2/src/abox_boot_v2_boot.c',
     '-o',validation/'verify-state.exe'],'state-parser-build.log')
run([validation/'verify-state.exe',stage/'BootState_A.bin',stage/'BootState_B.bin',
     artifacts/'Patrol_Vehicle_Chassis_App.bin'],'state-parser.log')
assert (stage/'BootState_B.bin').read_bytes() == b'\xff'*2048

gccroot = Path('E:/Tools/arm-gcc-14.2/bin')
layout_c = validation/'arm-layout.c'
layout_c.write_text('#include "motion_internal.h"\n#include <stddef.h>\n'
    '__attribute__((section(".layout"))) const unsigned sizes[]={sizeof(ChassisFeedback),sizeof(ChassisControl),'
    'sizeof(SteeringCoordinate),sizeof(PatrolMotion),sizeof(BenchDrive),offsetof(ChassisControl,collision)};\n')
includes = ['-I'+str(root/'app/Core/User'/m/'include') for m in ('motion','system','cloud','board','ota','common','mqtt')]
includes += ['-I'+str(root/'shared/include')]
run([gccroot/'arm-none-eabi-gcc.exe','-fshort-enums',*includes,'-I'+str(root/'app/Core/User/motion/private'),
     '-c',layout_c,'-o',validation/'arm-layout.o'],'arm-layout-build.log')
run([gccroot/'arm-none-eabi-objcopy.exe','-O','binary','--only-section=.layout',validation/'arm-layout.o',
     validation/'arm-layout.bin'],'arm-layout-extract.log')
sizes = struct.unpack('<6I',(validation/'arm-layout.bin').read_bytes())
assert sizes == (28,108,24,616,48,75), sizes
symbols = run([gccroot/'arm-none-eabi-nm.exe','-S',build/'Patrol_Vehicle_Chassis_App.elf'],'symbols.log')
ebss = int(re.search(r'^([0-9a-f]+) [AB] _ebss$',symbols,re.M)[1],16)
assert ebss <= 0x2000bc40
changed = subprocess.check_output(['git','diff','--name-only'],cwd=root,text=True).splitlines()
changed += ['tests/collision_control_cases.c','tests/test_collision_control.py']
sources = {}
for name in sorted(set(changed)):
    source = root/name
    if not source.is_file() or name.startswith(('docs/operations/evidence/','out/')): continue
    target = stage/'source'/name; target.parent.mkdir(parents=True,exist_ok=True)
    shutil.copy2(source,target); sources[name] = sha(source)
shutil.copy2(__file__,validation/'package_0107.py')

def artifact(name,address):
    p = stage/name
    return dict(name=name,load_address=address,bytes=p.stat().st_size,sha256=sha(p),
                crc32=f'{zlib.crc32(p.read_bytes()) & 0xffffffff:08X}')
manifest = dict(product='patrol_vehicle_chassis',version=version,package_number='0107',candidate=True,
    generated_at=datetime.now(timezone(timedelta(hours=8))).isoformat(),flashed=False,field_verified=False,
    artifacts=[artifact('Patrol_Vehicle_Chassis_Full.bin','0x08000000'),artifact('BootState_A.bin','0x0803E800'),
               artifact('BootState_B.bin','0x0803F000')],app=artifact('artifacts/Patrol_Vehicle_Chassis_App.bin','0x08008000'),
    boot_sha256=sha(boot_path),active_car=0,startup_motion_permit=False,
    preserve_ranges=['0x0803E000..0x0803E7FF','0x0803F800..0x0803FFFF'],source_sha256=sources,
    validation=dict(arm_build=True,bench_stack=True,can2_stack=True,frozen_boot=True,fixed_layout=True,
        boot_state_real_parser=True,arm_layout=list(sizes),bss_end=hex(ebss),product_test_methods=59,
        baseline_test_methods=58,baseline_failure_records=len(before),remaining_preexisting_failures=after,
        new_failures=[],formal_dist_updated=False),
    git_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),git_dirty=True)
writejson(stage/'flash.manifest.json',manifest)
(stage/'README.md').write_text('''# 0107 — 前后防撞与保持使能停车候选

版本 `patrol-chassis-0.2.107`。前防撞 B6/PC1，后防撞 B7/PC0，高有效。尚未烧录或实车验收。

每次新挤压触发一次双轮零速停车并保持已有使能；先屏蔽操作 1000 ms，再由新鲜 T12 转向、行走摇杆在 ±10 原始量死区连续超过 1000 ms 确认恢复。提前释放防撞不能跳过回中，持续挤压不重复触发。停车还须三对新鲜双轮反馈均不超过 20 rpm。

恢复后仅前受压只允许后退，仅后受压只允许前进，两路受压保持行走零速，两路释放允许前后。方向过滤覆盖共享 CAN2/MQTT 目标；这些目标不能代替实体手柄回中。碰撞不锁存故障、不撤使能；停止、下电、失联及真实故障保护保留。旧转向定位序列被新保持位置替代，已发送触发先清位，不自动回中。正常 T12 目标映射也使用相同中位死区。

## 配套烧录文件

| 文件 | 烧录地址 |
|---|---|
| `Patrol_Vehicle_Chassis_Full.bin` | `0x08000000` |
| `BootState_A.bin` | `0x0803E800` |
| `BootState_B.bin` | `0x0803F000` |

三文件配套写入并校验，禁止整片擦除。保留恢复页 `0x0803E000..0x0803E7FF` 和 Config V5/故障页 `0x0803F800..0x0803FFFF`。Boot State 是数据，关闭下载后自动运行，全部校验完再正常复位。单独 App 位于 `artifacts/`，地址 `0x08008000`；不要重复写 Full 和 App。

烧录前保持车辆停止、T12 A 关闭并备份本车配置。先核对未受压低、受压高，以及车体真实前后方向符合软件正向约定；此前遥控方向反向尚不能视为已解决。按照当前防撞 runbook 在架空、急停可用条件下验收，不用 ACK 或零速目标代替机械停车证据。

## 验证范围

真实控制核心、T12 服务、行走零速保持、转向旧事务替代及运行层回归通过；ARM、栈、固定分区、冻结 Boot、Boot State C 解析和结构/RAM 边界检查通过。产品回归 59 个测试方法，仍有 9 条既有失败（静态断言 1、历史链接 8），无新增失败；同时修复基线遥控源码多余字符导致的编译失败。因此仅交付候选，正式 `dist/` 不变。

哈希、源码快照和验证日志见 `flash.manifest.json`、`index.json`、`source/` 和 `validation/`。不代表已烧录或实车制动验收。
''',encoding='utf-8')
writejson(stage/'index.json',dict(product='patrol_vehicle_chassis',package_number='0107',manifest='flash.manifest.json',
    artifacts=[dict(path=p.relative_to(stage).as_posix(),bytes=p.stat().st_size,sha256=sha(p))
               for p in sorted(stage.rglob('*')) if p.is_file()]))
for entry in json.loads((stage/'index.json').read_text())['artifacts']:
    assert sha(stage/entry['path']) == entry['sha256']
assert dest.parent.resolve() == (root/'docs/operations/evidence').resolve() and not dest.exists()
os.replace(stage,dest)
print(json.dumps(dict(directory=str(dest),artifacts=manifest['artifacts'],app=manifest['app'],bss_end=hex(ebss)),indent=2))
