"""Verify the actual product bindings against the selected platform checkout."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
USER = ROOT / "app/Core/User"
PLATFORM = Path(os.environ.get("PLATFORM_DIR") or ROOT / "platform")
COMPONENTS = PLATFORM / "components"


class PatrolEndpointsTests(unittest.TestCase):
    def test_enrollment_ota_and_default_info(self):
        spec = importlib.util.spec_from_file_location("config_v5", ROOT / "tools/make_device_config.py")
        config = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(config)
        legacy = config.build_config_page(
            vid="V" * 31, host="h" * 63, port=65535, username="u" * 31, password="fixture",
            ota_origin="https://ota.zxwl.ntiov.com:20443")
        includes = [ROOT / "tests/host_stubs", ROOT / "shared/include", USER / "cloud/private",
                    PLATFORM / "hardware/api/include", PLATFORM / "targets/stm32f105_ec800_v1/include",
                    COMPONENTS / "cjson", *USER.glob("*/include"), *COMPONENTS.glob("*/include")]
        sources = [ROOT / "tests/patrol_endpoints_test.c", USER / "cloud/src/cloud_messages.c",
                   USER / "ota/src/ota_service.c", USER / "system/src/patrol_config.c",
                   USER / "system/src/app_version.c", COMPONENTS / "cjson/cJSON.c"]
        sources.extend(COMPONENTS / module / "src" / ("abox_" + name + ".c")
                       for module, names in {
                           "enrollment": ("enrollment", "enrollment_service", "enrollment_identity",
                                          "enrollment_ec800_http"),
                           "ec800": ("ec800_at", "ec800_cert_clock", "ec800_iccid", "tls_secret_record"),
                           "cloud": ("cloud_response", "cloud_service"),
                           "core": ("clock",),
                       }.items() for name in names)
        with tempfile.TemporaryDirectory() as temp:
            page = Path(temp) / "legacy.bin"
            page.write_bytes(legacy)
            exe = Path(temp) / "endpoints.exe"
            for board, hardware in (("v1", "gd32f105_ec800_v1"), ("v2", "stm32f105_ec800_v1"),
                                    ("v3", "gd32f105_ec800_v3")):
                with self.subTest(board=board):
                    version = (ROOT / "VERSION").read_text().strip() + "-" + board
                    cmd = ["gcc", "-std=c11", "-O1", "-flto", "-fwhole-program", "-Wall", "-Wextra",
                           "-DABOX_MQTT_DEVICE_CA_SUPPORTED=1", f'-DPATROL_APP_FW_VERSION="{version}"',
                           *(["-DABOX_MCU_GD32F105=1"] if board in ("v1", "v3") else []),
                           *(["-DABOX_BOARD_V3=1"] if board == "v3" else []),
                           *["-I" + str(p) for p in includes], *map(str, sources), "-o", str(exe)]
                    built = subprocess.run(cmd, capture_output=True, text=True)
                    self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
                    run = subprocess.run([str(exe), str(page)], capture_output=True, text=True)
                    self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
                    lines = run.stdout.splitlines()
                    first, repeat, info = map(json.loads, lines)
                    for request in (first, repeat):
                        self.assertEqual(request["mqttCaProfile"], "broker-rsa-v1")
                        self.assertEqual(request["mqttDeviceCaHost"], "mqtt.abox.ntiov.com")
                        self.assertEqual(request["appVersion"], version)
                        self.assertEqual(request["hardwareContract"], f"patrol_vehicle_chassis_{hardware}")
                    self.assertTrue(first["vid"].startswith("PATROL-"))
                    self.assertEqual(repeat["vid"], "V" * 31)
                    self.assertEqual(info["timestamp"], 2**64 - 1)
                    self.assertEqual(info["data"]["requestId"], '"' * 63)
                    result = info["data"]["result"]
                    self.assertEqual(result["otaScheme"], "boot_v2_nor" if board == "v3" else "boot_v2_ufs")
                    self.assertEqual(result["bootFeatures"], 0x1D if board == "v3" else 0x0F)
                    self.assertEqual(result["otaCaProfile"], "device-ota-rsa-v1")
                    self.assertEqual(result["mqttDeviceCaHost"], "mqtt.abox.ntiov.com")
                    self.assertEqual(result["mqttHost"], "h" * 63)
                    self.assertEqual(result["diagnostics"]["canRx"], 2**32 - 1)
                    self.assertEqual(page.read_bytes(), legacy)
                    print(board, "get_info with escaped request ID:", len(lines[-1].encode()), "bytes")
