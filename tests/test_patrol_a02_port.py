"""Exercise the V3 A02 receiver against simulated UART interrupts and a virtual clock."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
USER = ROOT / "app/Core/User"
PLATFORM = Path(os.environ.get("PLATFORM_DIR") or ROOT / "platform")


class PatrolA02PortTests(unittest.TestCase):
    def test_a02_port(self):
        includes = (USER / "board/include", USER / "motion/include",
                    PLATFORM / "hardware/api/include", PLATFORM / "components/core/include")
        sources = (USER / "board/src/patrol_a02_port.c", USER / "motion/src/patrol_a02.c",
                   ROOT / "tests/patrol_a02_port_test.c")
        with tempfile.TemporaryDirectory(prefix="patrol-a02-port-") as directory:
            binary = Path(directory) / "a02-port.exe"
            command = [shutil.which("gcc") or "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                       "-DABOX_MCU_GD32F105=1", "-DABOX_BOARD_V3=1", "-DABOX_UART_ENABLED_MASK=0x19U",
                       *("-I" + str(path) for path in includes), *map(str, sources), "-o", str(binary)]
            subprocess.run(command, check=True)
            # Each process starts with the real port's static FIFO and monitor zeroed.
            for case in ("dma", "overflow", "error", "retry", "backlog"):
                with self.subTest(case=case):
                    result = subprocess.run([str(binary), case], capture_output=True, text=True, timeout=10)
                    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
