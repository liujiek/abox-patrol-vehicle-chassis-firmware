"""Fault-stop regression through real control service, runtime and both motor executors."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from product_layout import include_args

ROOT = Path(__file__).resolve().parents[1]


class FaultStopRuntimeTests(unittest.TestCase):
    def run_runtime_case(self, fixture, real_diagnostics=False, follow=False):
        sources = ['patrol_runtime.c', 'patrol_fault_stop.c', 'center_calibration.c',
                   'chassis_control.c', 'bench_steering.c', 'bench_drive.c',
                   'steering_angle.c', 'patrol_canopen.c', 'patrol_auto_center.c']
        if real_diagnostics:
            sources.extend(['patrol_diagnostics.c', 'patrol_phy_remote.c'])
        if follow:
            sources.append('patrol_follow.c')
        with tempfile.TemporaryDirectory(prefix='patrol-fault-stop-') as directory:
            binary = Path(directory) / 'fault_stop.exe'
            command = [shutil.which('gcc') or 'gcc', '-std=c11', '-Wall', '-Wextra',
                       '-Werror', '-Wno-format', '-ffunction-sections', '-fdata-sections',
                       '-Wl,--gc-sections', '-DPATROL_CHASSIS_ACTUATION_ENABLED=1',
                       '-DPATROL_STEERING_EXECUTOR_ENABLED=1', '-DPATROL_DRIVE_EXECUTOR_ENABLED=1',
                       *include_args(private=('motion',)), '-I'+str(ROOT/'tests/bench_stubs'),
                       '-I'+str(ROOT/'shared/include'), '-I'+str(ROOT/'platform/components/cjson'),
                       *['-I'+str(p) for p in (ROOT/'platform/components').glob('*/include')],
                       str(ROOT/'tests'/fixture),
                       *[str(ROOT/'app/Core/User/motion/src'/name) for name in sources],
                       str(ROOT/'app/Core/User/cloud/src/remote_service.c'),
                       str(ROOT/'app/Core/User/cloud/src/cloud_protocol.c'),
                       str(ROOT/'app/Core/User/cloud/src/chassis_cloud_protocol.c'),
                       str(ROOT/'app/Core/User/common/src/fixed_point.c'),
                       str(ROOT/'platform/components/cloud/src/abox_cloud_internal_v2.c'),
                       str(ROOT/'platform/components/mqtt/src/abox_mqtt_request.c'),
                       str(ROOT/'platform/components/mqtt/src/abox_mqtt_digest.c'),
                       str(ROOT/'platform/components/mqtt/src/abox_mqtt_number.c'),
                       str(ROOT/'platform/components/mqtt/src/abox_sha256.c'),
                       str(ROOT/'platform/components/mqtt/src/abox_mqtt_v4.c'),
                       str(ROOT/'platform/components/ec800/src/abox_tls_secret_record.c'),
                       str(ROOT/'platform/components/cjson/cJSON.c'),
                       '-o', str(binary)]
            if follow:
                command.extend(['-DABOX_BOARD_V3=1', '-DPATROL_T12_FOLLOW_ENABLED=1'])
                if sys.platform != 'win32':
                    command.append('-lm')
            built = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout+built.stderr)
            result = subprocess.run([str(binary)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            print(result.stdout, end='')

    def test_real_fault_stop_before_latch(self):
        self.run_runtime_case('fault_stop_runtime_cases.c')

    def test_lost_write_ack_read_only_verification(self):
        self.run_runtime_case('write_verify_runtime_cases.c', real_diagnostics=True)

    def test_t12_follow_motor_targets(self):
        self.run_runtime_case('write_verify_runtime_cases.c', real_diagnostics=True, follow=True)
