"""Decode A02 byte streams in memory without opening a serial port."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
MOTION = ROOT / "app/Core/User/motion"


class PatrolA02Tests(unittest.TestCase):
    def test_decoder(self):
        with tempfile.TemporaryDirectory(prefix="patrol-a02-") as directory:
            binary = Path(directory) / "a02.exe"
            command = [shutil.which("gcc") or "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                       "-I" + str(MOTION / "include"), str(MOTION / "src/patrol_a02.c"),
                       str(ROOT / "tests/patrol_a02_test.c"), "-o", str(binary)]
            if sys.platform != "win32":
                command.append("-lm")
            subprocess.run(command, check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
