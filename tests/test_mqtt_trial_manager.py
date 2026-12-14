from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
USER = ROOT / "app/Core/User"
PLATFORM = ROOT / "platform"


class MqttTrialManagerTests(unittest.TestCase):
    def test_real_phase_and_restore(self):
        with tempfile.TemporaryDirectory() as directory:
            exe = Path(directory) / "mqtt_trial_manager_test.exe"
            command = [shutil.which("gcc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                       "-DABOX_MQTT_DEVICE_CA_SUPPORTED=1",
                       *["-I" + str(path) for path in sorted(USER.glob("*/include"))],
                       "-I" + str(USER / "cloud/private"),
                       "-I" + str(ROOT / "shared/include"),
                       "-I" + str(PLATFORM / "components/cjson"),
                       *["-I" + str(PLATFORM / "components" / name / "include")
                         for name in ("ec800", "core", "cloud", "mqtt", "boot_v2", "ota")],
                       str(ROOT / "tests/mqtt_trial_manager_test.c"),
                       str(USER / "cloud/src/cloud_protocol.c"),
                       str(USER / "mqtt/src/mqtt_trial_manager.c"),
                       str(PLATFORM / "components/ec800/src/abox_tls_secret_record.c"),
                       str(PLATFORM / "components/mqtt/src/abox_mqtt_trial.c"),
                       str(PLATFORM / "components/mqtt/src/abox_mqtt_trial_executor.c"),
                       str(PLATFORM / "components/mqtt/src/abox_mqtt_v4.c"),
                       str(PLATFORM / "components/core/src/abox_config_store.c"),
                       str(PLATFORM / "components/cloud/src/abox_maintenance_service.c"),
                       str(PLATFORM / "components/cloud/src/abox_cloud_internal_v2.c"),
                       str(PLATFORM / "components/cloud/src/abox_cloud_dispatch.c"),
                       str(PLATFORM / "components/cjson/cJSON.c"),
                       "-o", str(exe)]
            built = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
