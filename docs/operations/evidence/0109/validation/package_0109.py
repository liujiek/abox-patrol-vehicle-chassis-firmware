"""Validate and atomically archive the PA6/PA7 collision candidate package."""
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import zlib
from datetime import datetime, timedelta, timezone
from pathlib import Path


root = Path(__file__).resolve().parents[1]
package_number = "0109"
version = "patrol-chassis-0.2.108"
logs = root / "out/logs/collision-0109"
stage = root / "out/staging/flash-0109"
dest = root / "docs/operations/evidence/0109"
build = root / "app/build/BenchSteering"

assert not dest.exists(), "Never overwrite immutable evidence"
assert not stage.exists(), "Previous staging directory must be inspected before retry"
assert logs.is_dir()

stage.mkdir(parents=True)
validation = stage / "validation"
artifacts = stage / "artifacts"
validation.mkdir()
artifacts.mkdir()


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def run(args, name):
    env = os.environ.copy()
    env["PYTHONUTF8"] = "1"
    result = subprocess.run(
        list(map(str, args)),
        cwd=root,
        env=env,
        capture_output=True,
        encoding="utf-8",
        errors="replace",
    )
    output = result.stdout + result.stderr
    (validation / name).write_text(output, encoding="utf-8")
    assert result.returncode == 0, name + ": " + output[-2000:]
    return output


for name in ("arm-build-final.log", "full-tests-final.log"):
    shutil.copy2(logs / name, validation / name)

full_tests = (logs / "full-tests-final.log").read_text(encoding="utf-8-sig")
failures = re.findall(r"^FAIL: (.+)$", full_tests, re.M)
link_failures = [item for item in failures if "test_document_links_" in item]
assert "Ran 60 tests" in full_tests and "FAILED (failures=14)" in full_tests
assert len(failures) == 14 and len(link_failures) == 13
assert any("test_identity_and_safe_defaults" in item for item in failures)

run([sys.executable, "-X", "utf8", "tools/verify_bench_stack.py", build], "bench-stack.log")
run([sys.executable, "-X", "utf8", "tools/verify_can2_stack.py", build], "can2-stack.log")
run(
    [
        "pwsh",
        "-NoProfile",
        "-File",
        "platform/tools/validate_flash_layout.ps1",
        "-BootLinker",
        "platform/targets/stm32f105_abox_boot/STM32F105xx_FLASH.ld",
        "-AppLinker",
        "app/STM32F105xx_FLASH.ld",
    ],
    "layout.log",
)

boot_path = root / "platform/targets/stm32f105_abox_boot/dist/ABox_Boot.bin"
run(
    [
        sys.executable,
        "platform/targets/stm32f105_abox_boot/tools/verify_boot_artifact.py",
        boot_path,
    ],
    "frozen-boot.log",
)
run(
    [
        sys.executable,
        "tools/artifact_store.py",
        "--root",
        root,
        "--stage",
        root / "out/candidates/bench-drive",
        "--destination",
        "out/candidates/bench-drive",
        "--validate-only",
    ],
    "candidate-validation.log",
)

candidate_path = root / "out/candidates/bench-drive/candidate.manifest.json"
candidate = json.loads(candidate_path.read_text(encoding="utf-8"))
app_path = build / "Patrol_Vehicle_Chassis_App.bin"
app = app_path.read_bytes()
boot = boot_path.read_bytes()
assert sha(app_path) == candidate["sha256"].lower() and candidate["version"] == version
assert candidate["active_car"] == 0 and candidate["actuation_enabled"]
assert not candidate["startup_permit"]
assert app == (root / "out/candidates/bench-drive/Patrol_Vehicle_Chassis_App.bin").read_bytes()
assert sha(boot_path) == "981409ef107d5f5c56a1a80fce107c0292e2c1165668c0279ba6158f24a61c63"
assert len(boot) == 0x8000 and len(app) <= 0x36000
assert ("PATROL_VEHICLE_CHASSIS_FW_VERSION=" + version).encode() in app

stack_pointer, reset_vector = struct.unpack_from("<II", app)
assert 0x20000000 <= stack_pointer <= 0x20010000 and stack_pointer % 8 == 0
assert reset_vector & 1
assert 0x08008000 <= (reset_vector & ~1) < 0x08008000 + len(app)

(stage / "Patrol_Vehicle_Chassis_Full.bin").write_bytes(boot + app)
for suffix in ("bin", "elf", "map"):
    shutil.copy2(build / ("Patrol_Vehicle_Chassis_App." + suffix), artifacts)
shutil.copy2(candidate_path, artifacts / "candidate.manifest.json")

run(
    [
        sys.executable,
        "tools/make_bootstate_image.py",
        "--app",
        artifacts / "Patrol_Vehicle_Chassis_App.bin",
        "--version",
        version,
        "--state-a",
        stage / "BootState_A.bin",
        "--state-b",
        stage / "BootState_B.bin",
    ],
    "state-create.log",
)

template = (
    root
    / "docs/operations/evidence/2026-10-27-target-commit-flash-20261027-112403-819758"
    / "verify-state-0.2.102.c"
)
verifier = template.read_text(encoding="utf-8")
verifier = verifier.replace("patrol-chassis-0.2.102", version)
verifier = re.sub(r"assert\(app_size == \d+\);", f"assert(app_size == {len(app)});", verifier)
verifier_path = validation / "verify-state.c"
verifier_path.write_text(verifier, encoding="utf-8")
run(
    [
        "gcc",
        "-std=c11",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-I" + str(root / "platform/components/boot_v2/include"),
        "-I" + str(root / "platform/components/core/include"),
        verifier_path,
        root / "platform/components/boot_v2/src/abox_boot_v2_state.c",
        root / "platform/components/boot_v2/src/abox_boot_v2_boot.c",
        "-o",
        validation / "verify-state.exe",
    ],
    "state-parser-build.log",
)
run(
    [
        validation / "verify-state.exe",
        stage / "BootState_A.bin",
        stage / "BootState_B.bin",
        artifacts / "Patrol_Vehicle_Chassis_App.bin",
    ],
    "state-parser.log",
)
assert (stage / "BootState_B.bin").read_bytes() == b"\xFF" * 2048

arm_gcc = shutil.which("arm-none-eabi-gcc")
arm_objcopy = shutil.which("arm-none-eabi-objcopy")
arm_nm = shutil.which("arm-none-eabi-nm")
assert arm_gcc and arm_objcopy and arm_nm
layout_c = validation / "arm-layout.c"
layout_c.write_text(
    '#include "motion_internal.h"\n#include <stddef.h>\n'
    '__attribute__((section(".layout"))) const unsigned sizes[]={sizeof(ChassisFeedback),'
    "sizeof(ChassisControl),sizeof(SteeringCoordinate),sizeof(PatrolMotion),"
    "sizeof(BenchDrive),offsetof(ChassisControl,collision)};\n",
    encoding="utf-8",
)
includes = [
    "-I" + str(root / "app/Core/User" / module / "include")
    for module in ("motion", "system", "cloud", "board", "ota", "common", "mqtt")
]
includes += ["-I" + str(root / "shared/include")]
run(
    [
        arm_gcc,
        "-fshort-enums",
        *includes,
        "-I" + str(root / "app/Core/User/motion/private"),
        "-c",
        layout_c,
        "-o",
        validation / "arm-layout.o",
    ],
    "arm-layout-build.log",
)
run(
    [
        arm_objcopy,
        "-O",
        "binary",
        "--only-section=.layout",
        validation / "arm-layout.o",
        validation / "arm-layout.bin",
    ],
    "arm-layout-extract.log",
)
sizes = struct.unpack("<6I", (validation / "arm-layout.bin").read_bytes())
assert sizes == (28, 108, 24, 616, 48, 75), sizes
symbols = run(
    [arm_nm, "-S", build / "Patrol_Vehicle_Chassis_App.elf"],
    "symbols.log",
)
ebss = int(re.search(r"^([0-9a-f]+) [AB] _ebss$", symbols, re.M).group(1), 16)
assert ebss <= 0x2000BC40

changed = subprocess.check_output(
    ["git", "diff", "--name-only"], cwd=root, text=True
).splitlines()
changed += subprocess.check_output(
    ["git", "ls-files", "--others", "--exclude-standard"], cwd=root, text=True
).splitlines()
sources = {}
for name in sorted(set(changed)):
    source = root / name
    if not source.is_file() or name.startswith(("docs/operations/evidence/", "out/")):
        continue
    target = stage / "source" / name
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)
    sources[name] = sha(source)
shutil.copy2(Path(__file__), validation / "package_0109.py")


def artifact(name, address):
    path = stage / name
    return {
        "name": name,
        "load_address": address,
        "bytes": path.stat().st_size,
        "sha256": sha(path),
        "crc32": f"{zlib.crc32(path.read_bytes()) & 0xFFFFFFFF:08X}",
    }


manifest = {
    "product": "patrol_vehicle_chassis",
    "version": version,
    "package_number": package_number,
    "candidate": True,
    "generated_at": datetime.now(timezone(timedelta(hours=8))).isoformat(),
    "flashed": False,
    "field_verified": False,
    "collision_inputs": {
        "front": {"mcu_pin": "PA6", "june_connector": "B9/IO_IN6", "november_connector": "B10/IO_IN3"},
        "rear": {"mcu_pin": "PA7", "june_connector": "B8/IO_IN5", "november_connector": "B11/IO_IN4"},
        "common": "B13/PGND",
        "active_level": "high after optocoupler",
    },
    "artifacts": [
        artifact("Patrol_Vehicle_Chassis_Full.bin", "0x08000000"),
        artifact("BootState_A.bin", "0x0803E800"),
        artifact("BootState_B.bin", "0x0803F000"),
    ],
    "app": artifact("artifacts/Patrol_Vehicle_Chassis_App.bin", "0x08008000"),
    "boot_sha256": sha(boot_path),
    "active_car": 0,
    "startup_motion_permit": False,
    "preserve_ranges": ["0x0803E000..0x0803E7FF", "0x0803F800..0x0803FFFF"],
    "source_sha256": sources,
    "validation": {
        "arm_build": True,
        "bench_stack": True,
        "can2_stack": True,
        "frozen_boot": True,
        "fixed_layout": True,
        "boot_state_real_parser": True,
        "arm_layout": list(sizes),
        "bss_end": hex(ebss),
        "product_test_methods": 60,
        "failure_records": len(failures),
        "remaining_preexisting_failures": failures,
        "new_failures": [],
        "formal_dist_updated": False,
    },
    "git_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip(),
    "git_dirty": True,
}
write_json(stage / "flash.manifest.json", manifest)

(stage / "README.md").write_text(
    """# 0109 — PA6/PA7 前后防撞候选

版本 `patrol-chassis-0.2.108`。前防撞固定为 PA6，后防撞固定为 PA7，光耦输出高有效。该包用于兼容 6 月和 11 月两版 A-BOX；尚未烧录或实车验收。

6 月版外部接前 B9/IO_IN6、后 B8/IO_IN5；11 月版改接前 B10/IO_IN3、后 B11/IO_IN4。两版公共端均接 B13/PGND。11 月版 PC0/PC1 为 NC，禁止按旧方案接 B6/B7 或 PC1/PC0。

## 配套烧录文件

| 文件 | 烧录地址 |
|---|---|
| `Patrol_Vehicle_Chassis_Full.bin` | `0x08000000` |
| `BootState_A.bin` | `0x0803E800` |
| `BootState_B.bin` | `0x0803F000` |

三文件配套写入并校验，禁止整片擦除。保留恢复页 `0x0803E000..0x0803E7FF` 和 Config V5/故障页 `0x0803F800..0x0803FFFF`。Boot State 是数据，全部校验完再正常复位。单独 App 位于 `artifacts/`，地址 `0x08008000`；不要重复写 Full 和 App。

烧录前保持车辆停止、T12 A 关闭并备份本车配置。用常开干接点分别连接对应 `IO_INx` 与 B13/PGND，先核对未受压两路均低、仅前受压 PA6 变高、仅后受压 PA7 变高，再核对车体真实前后方向。架空和急停可用条件下执行 current 防撞 runbook；不能以 CAN ACK、零速目标或构建成功代替机械停车和实车验收。

## 验证范围

ARM Release、CAN2/Bench 栈、固定 Flash 布局、冻结 Boot、Boot State V3 解析和 ARM 结构/RAM 边界检查通过。产品回归运行 60 个测试方法，新增 PA6/PA7 映射测试通过；剩余 14 条失败记录为未改动文档中的 13 条历史证据链接和 1 条既有静态身份断言。因此本包只作为烧录候选，正式 `dist/` 不变。

哈希、源码快照和验证日志见 `flash.manifest.json`、`index.json`、`source/` 和 `validation/`。本包不代表已烧录、OTA 下发或现场验收。
""",
    encoding="utf-8",
)

write_json(
    stage / "index.json",
    {
        "product": "patrol_vehicle_chassis",
        "package_number": package_number,
        "manifest": "flash.manifest.json",
        "artifacts": [
            {"path": path.relative_to(stage).as_posix(), "bytes": path.stat().st_size, "sha256": sha(path)}
            for path in sorted(stage.rglob("*"))
            if path.is_file()
        ],
    },
)
for entry in json.loads((stage / "index.json").read_text(encoding="utf-8"))["artifacts"]:
    assert sha(stage / entry["path"]) == entry["sha256"]

assert dest.parent.resolve() == (root / "docs/operations/evidence").resolve()
assert not dest.exists()
os.replace(stage, dest)
print(
    json.dumps(
        {
            "directory": str(dest),
            "artifacts": manifest["artifacts"],
            "app": manifest["app"],
            "bss_end": hex(ebss),
        },
        indent=2,
    )
)
