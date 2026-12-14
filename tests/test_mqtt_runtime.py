from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class MqttRuntimeTests(unittest.TestCase):
    def test_runtime_security_chain(self):
        with tempfile.TemporaryDirectory() as directory:
            exe = Path(directory) / "mqtt_runtime_test.exe"
            sources = [
                ROOT / "tests/mqtt_runtime_test.c",
                ROOT / "platform/components/ec800/src/abox_tls_secret_record.c",
                ROOT / "app/Core/User/mqtt/src/mqtt_runtime.c",
                ROOT / "platform/components/mqtt/src/abox_mqtt_runtime.c",
                ROOT / "platform/components/mqtt/src/abox_mqtt_runtime_core_port.c",
                ROOT / "platform/components/ec800/src/abox_ec800_at.c",
                ROOT / "platform/components/ec800/src/abox_ec800_diagnostics.c",
                ROOT / "platform/components/ec800/src/abox_ec800_command_port.c",
                ROOT / "platform/components/ec800/src/abox_ec800_ufs.c",
                ROOT / "platform/components/ec800/src/abox_ec800_tls.c",
                ROOT / "platform/components/mqtt/src/abox_mqtt_tls.c",
            ]
            feature = []
            if (ROOT / "platform/components/ec800/include/abox_mqtt_device_ca.h").is_file():
                feature = ["-DABOX_MQTT_DEVICE_CA_SUPPORTED=1"]
                sources.extend([
                    ROOT / "platform/components/ec800/src/abox_ec800_cert_clock.c",
                    ROOT / "platform/components/core/src/abox_clock.c",
                ])
            command = [shutil.which("gcc"), *feature, "-std=c11", "-Wall", "-Wextra", "-Werror",
                       "-I" + str(ROOT / "tests/mqtt_runtime_stubs"),
                       "-I" + str(ROOT / "app/Core/User/mqtt/include"),
                       "-I" + str(ROOT / "app/Core/User/cloud/include"),
                       "-I" + str(ROOT / "platform/components/ec800/include"),
                       "-I" + str(ROOT / "platform/components/mqtt/include"),
                       "-I" + str(ROOT / "platform/components/core/include"),
                       *map(str, sources), "-o", str(exe)]
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
