"""Validate the candidate and archive a new immutable numeric flash package."""
import hashlib, json, os, re, shutil, struct, subprocess, sys, zlib
from pathlib import Path
from datetime import datetime, timezone, timedelta

root=Path(__file__).resolve().parents[3]
logs=root/'out/logs/startup-calibration-0106'
build=root/'app/build/BenchSteering'
destination=root/'docs/operations/evidence/0106'
stage=root/'out/staging/flash-0106'
version='patrol-chassis-0.2.106'
if destination.exists() or stage.exists():raise RuntimeError('Refusing to overwrite an existing evidence package or stage')
stage.mkdir(parents=True)
validation=stage/'validation';validation.mkdir()
artifacts=stage/'artifacts';artifacts.mkdir()
gccroot=Path('E:/Tools/arm-gcc-14.2/bin')

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def writejson(path,obj):path.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def run(args,name):
    result=subprocess.run([str(a) for a in args],cwd=root,capture_output=True,encoding='utf-8',errors='replace')
    (validation/name).write_text(result.stdout+result.stderr,encoding='utf-8')
    if result.returncode:raise RuntimeError(name+' failed: '+(result.stdout+result.stderr)[-3500:])
    return result.stdout+result.stderr

baseline=(logs/'baseline-tests.log').read_text(encoding='utf-8-sig')
after=(logs/'full-tests-final.log').read_text(encoding='utf-8-sig')
before_fail=re.findall(r'^FAIL: (.+)$',baseline,re.M)
after_fail=re.findall(r'^FAIL: (.+)$',after,re.M)
assert len(before_fail)==9 and before_fail==after_fail
assert 'Ran 58 tests' in after and 'FAILED (failures=9)' in after and '\nERROR:' not in after
for name in ['baseline-tests.log','full-tests-final.log','arm-build-package.log','can2-stack-final.log','startup-tests-2.log','can-tests-final.log']:
    shutil.copy2(logs/name,validation/name)
run([sys.executable,'-X','utf8','tools/verify_bench_stack.py',build],'bench-stack.log')
run([sys.executable,'-X','utf8','tools/verify_can2_stack.py',build],'can2-stack.log')
run(['pwsh','-NoProfile','-File','platform/tools/validate_flash_layout.ps1','-BootLinker','platform/targets/stm32f105_abox_boot/STM32F105xx_FLASH.ld','-AppLinker','app/STM32F105xx_FLASH.ld'],'flash-layout.log')
run([sys.executable,'platform/targets/stm32f105_abox_boot/tools/verify_boot_artifact.py','platform/targets/stm32f105_abox_boot/dist/ABox_Boot.bin'],'frozen-boot.log')
run([sys.executable,'tools/artifact_store.py','--root',root,'--stage',root/'out/candidates/bench-drive','--destination','out/candidates/bench-drive','--validate-only'],'candidate-store-validation.log')

candidate=json.loads((root/'out/candidates/bench-drive/candidate.manifest.json').read_text())
app=(build/'Patrol_Vehicle_Chassis_App.bin').read_bytes()
assert app==(root/'out/candidates/bench-drive/Patrol_Vehicle_Chassis_App.bin').read_bytes()
assert hashlib.sha256(app).hexdigest()==candidate['sha256'].lower()
assert candidate['version']==version and candidate['active_car']==0 and candidate['startup_permit'] is False
assert candidate['steering_executor_compiled'] and candidate['drive_executor_compiled'] and candidate['actuation_enabled']
cache=(build/'CMakeCache.txt').read_text()
assert 'PATROL_CHASSIS_CAN2_GATEWAY_ENABLED:BOOL=OFF' in cache
boot_path=root/'platform/targets/stm32f105_abox_boot/dist/ABox_Boot.bin'
boot=boot_path.read_bytes()
assert len(boot)==0x8000 and sha(boot_path)=='981409ef107d5f5c56a1a80fce107c0292e2c1165668c0279ba6158f24a61c63'
assert len(app)<=0x36000 and ('PATROL_VEHICLE_CHASSIS_FW_VERSION='+version).encode() in app
sp,reset=struct.unpack_from('<II',app)
assert 0x20000000<=sp<=0x20010000 and sp%8==0 and reset&1 and 0x08008000<=(reset&~1)<0x08008000+len(app)
(stage/'Patrol_Vehicle_Chassis_Full.bin').write_bytes(boot+app)
(artifacts/'Patrol_Vehicle_Chassis_App.bin').write_bytes(app)
for name in ['Patrol_Vehicle_Chassis_App.elf','Patrol_Vehicle_Chassis_App.map']:
    shutil.copy2(build/name,artifacts/name)
shutil.copy2(root/'out/candidates/bench-drive/candidate.manifest.json',artifacts/'candidate.manifest.json')
run([sys.executable,'tools/make_bootstate_image.py','--app',artifacts/'Patrol_Vehicle_Chassis_App.bin','--version',version,'--state-a',stage/'BootState_A.bin','--state-b',stage/'BootState_B.bin'],'bootstate-create.log')
state_a=(stage/'BootState_A.bin').read_bytes();state_b=(stage/'BootState_B.bin').read_bytes()
fields=struct.unpack('<IHHIIBBBBII32sII32sIBB2sI',state_a[:112])
assert fields[:5]==(0x42535632,3,112,1,4)
assert fields[9]==len(app) and fields[10]==zlib.crc32(app)&0xffffffff
assert fields[11].split(b'\0')[0].decode()==version
assert fields[-1]==zlib.crc32(state_a[:108])&0xffffffff
assert len(state_a)==2048 and state_b==b'\xff'*2048
template=root/'docs/operations/evidence/2026-10-27-target-commit-flash-20261027-112403-819758/verify-state-0.2.102.c'
verifier=template.read_text().replace('patrol-chassis-0.2.102',version)
verifier=re.sub(r'assert\(app_size == \d+\);',f'assert(app_size == {len(app)});',verifier)
check=validation/'verify-state.c';check.write_text(verifier,encoding='utf-8')
executable=validation/'verify-state.exe'
run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-I'+str(root/'platform/components/boot_v2/include'),'-I'+str(root/'platform/components/core/include'),check,root/'platform/components/boot_v2/src/abox_boot_v2_state.c',root/'platform/components/boot_v2/src/abox_boot_v2_boot.c','-o',executable],'bootstate-parser-build.log')
run([executable,stage/'BootState_A.bin',stage/'BootState_B.bin',artifacts/'Patrol_Vehicle_Chassis_App.bin'],'bootstate-parser.log')

# Compile ABI measurements with the actual ARM build flags, not host guesses.
commands=json.loads((build/'compile_commands.json').read_text())
entry=next(e for e in commands if e['file'].endswith('/patrol_runtime.c'))
parts=entry['command'].split();flags=[];i=1
while i<len(parts):
    arg=parts[i]
    if arg=='-o':i+=2;continue
    if arg=='-c' or arg.replace('\\','/')==entry['file']:i+=1;continue
    if not arg.startswith('-DPATROL_APP_FW_VERSION='):flags.append(arg.replace('\\','/') if arg.startswith('-I') else arg)
    i+=1
layout_source=validation/'arm-layout.c'
layout_source.write_text('#include <stdint.h>\n#include <stddef.h>\n#include "motion_internal.h"\nconst uint32_t layout[] __attribute__((used,section(".layout")))={sizeof(ChassisFeedback),sizeof(ChassisControl),sizeof(SteeringCoordinate),sizeof(PatrolMotion),offsetof(ChassisFeedback,steering_angle_unavailable),offsetof(ChassisFeedback,motion_inhibited),offsetof(PatrolMotion,coordinate_preparing),offsetof(PatrolMotion,coordinate_calibration_center),offsetof(PatrolMotion,coordinate_prepare_ms)};\n')
run([gccroot/'arm-none-eabi-gcc.exe',*flags,'-I'+str(root/'app/Core/User/motion/private'),'-c',layout_source,'-o',validation/'arm-layout.o'],'arm-layout-build.log')
run([gccroot/'arm-none-eabi-objcopy.exe','-O','binary','--only-section=.layout',validation/'arm-layout.o',validation/'arm-layout.bin'],'arm-layout-extract.log')
layout=struct.unpack('<9I',(validation/'arm-layout.bin').read_bytes())
assert layout[:4]==(28,108,24,616),layout
assert layout[4:6]==(14,15) and layout[7]==layout[8]
nm=run([gccroot/'arm-none-eabi-nm.exe','-S',build/'Patrol_Vehicle_Chassis_App.elf'],'arm-symbols.log')
gm=re.search(r'^([0-9a-f]+)\s+([0-9a-f]+) B g_motion$',nm,re.M)
assert gm and int(gm[2],16)==616
ebss=re.search(r'^([0-9a-f]+) [AB] _ebss$',nm,re.M)
assert ebss and int(ebss[1],16)<=0x2000bc40
assert (stage/'Patrol_Vehicle_Chassis_Full.bin').read_bytes()==boot+app

sources=[
 'VERSION','app/Core/User/motion/private/motion_internal.h','app/Core/User/motion/include/chassis_control.h',
 'app/Core/User/motion/include/steering_angle.h','app/Core/User/motion/include/patrol_runtime.h',
 'app/Core/User/motion/src/chassis_control.c','app/Core/User/motion/src/steering_angle.c',
 'app/Core/User/motion/src/patrol_runtime.c','app/Core/User/motion/src/patrol_can_remote.c',
 'app/Core/User/motion/src/patrol_phy_remote.c','app/Core/User/motion/src/center_calibration.c',
 'app/Core/User/cloud/include/remote_service.h','app/Core/User/cloud/src/remote_service.c',
 'can2_center_calibration/can2_center_calibration.py','can2_center_calibration/run_center_calibration.ps1',
 'can2_center_calibration/README.md','tests/startup_calibration_runtime_cases.c','tests/test_startup_calibration_runtime.py',
 'tests/can_remote_test.c','tests/test_can2_center_calibration.py','tests/center_runtime_stubs.h','tools/verify_can2_stack.py']
source_hashes={}
for name in sources:
    source_hashes[name]=sha(root/name)
    target=stage/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/name,target)
shutil.copy2(__file__,validation/'package_0106.py')

def artifact(name,address):
    p=stage/name
    return {'name':name,'load_address':address,'bytes':p.stat().st_size,'crc32':f'{zlib.crc32(p.read_bytes())&0xffffffff:08X}','sha256':sha(p)}
flash_artifacts=[artifact('Patrol_Vehicle_Chassis_Full.bin','0x08000000'),artifact('BootState_A.bin','0x0803E800'),artifact('BootState_B.bin','0x0803F000')]
report={'product':'patrol_vehicle_chassis','version':version,'package_number':'0106','candidate':True,
 'generated_at':datetime.now(timezone(timedelta(hours=8))).isoformat(),'flashed':False,'field_verified':False,
 'artifacts':flash_artifacts,'app':artifact('artifacts/Patrol_Vehicle_Chassis_App.bin','0x08008000'),
 'configuration':'Release','active_car':0,'steering_executor_compiled':True,'drive_executor_compiled':True,'actuation_enabled':True,
 'startup_motion_permit':False,'can2_gateway_enabled':False,'boot_state_format':3,'frozen_boot_sha256':sha(boot_path),
 'preserve_ranges':['0x0803E000..0x0803E7FF','0x0803F800..0x0803FFFF'],
 'validation':{'arm_build':True,'bench_stack':True,'can2_stack':True,'boot_state_real_parser':True,'fixed_flash_layout':True,
 'arm_structure_sizes':list(layout[:4]),'bss_end':hex(int(ebss[1],16)),
 'product_test_methods':58,'baseline_test_methods':56,'unchanged_failure_records':after_fail,'new_failures':[],
 'formal_dist_updated':False,'formal_dist_reason':'Nine pre-existing regression failure records remain; repository validation-failure exception applies.'},
 'source_sha256':source_hashes,'git_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),'git_dirty':True}
writejson(stage/'flash.manifest.json',report)
readme='''# 0106 — 上电坐标与离线中位标定修复烧录包

版本 `patrol-chassis-0.2.106`，Release 候选，编号 `0106`。尚未烧录或实车验收。

## 推荐烧录方式

保持车辆停止、T12 A 关闭并释放其他控制会话。先备份本车配置与启动状态。

| 文件 | 烧录地址 |
|---|---|
| `Patrol_Vehicle_Chassis_Full.bin` | `0x08000000` |
| `BootState_A.bin` | `0x0803E800` |
| `BootState_B.bin` | `0x0803F000` |

三文件必须使用本包配套版本，逐个写入并校验。禁止整片擦除，保留 `0x0803E000..0x0803E7FF` 恢复页及 `0x0803F800..0x0803FFFF` Config V5/故障页。Boot State 是数据页，关闭下载后的自动运行；三文件校验完成后在正常 Flash 启动配置下整体复位，不能跳转到 State A/B 地址执行。

`artifacts/Patrol_Vehicle_Chassis_App.bin` 是验证留存的单独 App（地址 `0x08008000`）；推荐上述 Full+State A/B 方式，不重复烧录 Full 与 App。

## 修复行为

- 上电建坐标前电机角度标记为不可用，禁止运动；旧中位换算值不再触发电机硬范围误锁存。独立编码器原始范围和真实角度保护保留。
- 静止三组样本且稳定至少 300 ms 后建立 RAM 坐标，保留真实偏角。普通启动最长等待 7 秒，超时关闭输出命令。
- 运行中坐标失效后禁止带电重建；只有下电或显式受控维护重新建立坐标。
- PREPARE 到标定结束统一维护独占；普通接管受阻，STOP/OFF 有效。T12 结束后需重新释放 A 再开启。
- 主机工具 1.2.0 补齐交互 PREPARE 和等待输入时的保活；START/COMMIT 不确定响应不盲目重发。

## 标定使用

关闭 T12 A、等待至少 3 秒，确认车轮机械摆正、架空且急停可用后，使用项目内更新后的 PowerShell 包装工具执行 `status`，再执行 `current`。旧故障需要先查明原因并显式清锁；工具支持 `current -ResetFault`，不得反复清锁绕过真实异常。看到 COMPLETE、calibrated=true 和中位读回一致才表示本次提交成功。随后完整断电，T12 A 保持关闭，重查持久标定。

## 验证边界

针对现场 `saved_center=32632 / driver_raw=-83815 / encoder_raw=3` 的真实控制核心回归、维护独占、真实越限、运行坐标丢失、7 秒超时与计数回绕验证通过。ARM 构建、CAN2/Bench 栈、固定 Flash 分区、冻结 Boot 和真实 Boot State V3 解析校验通过。结构复用原有 padding，BSS 不越过 `0x2000BC40` 故障邮箱。

产品回归执行 58 个测试方法，仍有与修改前相同的 9 条失败记录（静态身份 1 条、历史链接 8 条），无新增失败。因此仅交付候选，根目录 dist 正式版保持不变。主机和构建结果不能替代烧录后的机械中位、真实运动、电源或断电保持验收。

文件大小、SHA256、CRC32、源码快照与验证日志见 `flash.manifest.json`、`index.json`、`source/` 和 `validation/`。
'''
(stage/'README.md').write_text(readme,encoding='utf-8')
writejson(stage/'index.json',{'product':'patrol_vehicle_chassis','package_number':'0106','manifest':'flash.manifest.json',
 'artifacts':[{'path':str(p.relative_to(stage)).replace('\\','/'),'bytes':p.stat().st_size,'sha256':sha(p)} for p in sorted(stage.rglob('*')) if p.is_file()]})
for a in json.loads((stage/'index.json').read_text())['artifacts']:
    assert sha(stage/a['path'])==a['sha256']
# Candidate publication already used artifact_store. This is a new immutable
# evidence archive: refuse replacement of any existing historical directory.
assert destination.parent.resolve()==(root/'docs/operations/evidence').resolve() and not destination.exists()
os.replace(stage,destination)
print(json.dumps({'directory':str(destination),'version':version,'artifacts':flash_artifacts,'app_bytes':len(app),'bss_end':report['validation']['bss_end'],'all_package_hashes_verified':True},ensure_ascii=False,indent=2))
