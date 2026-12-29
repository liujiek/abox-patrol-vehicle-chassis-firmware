"""Host-only verification of patrol vehicle following targets."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
MOTION = ROOT / "app/Core/User/motion"


class PatrolFollowTests(unittest.TestCase):
    def test_follow_targets(self):
        with tempfile.TemporaryDirectory(prefix="patrol-follow-") as directory:
            binary = Path(directory) / "follow.exe"
            command = [shutil.which("gcc") or "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                       "-I" + str(MOTION / "include"), str(MOTION / "src/patrol_follow.c"),
                       str(ROOT / "tests/patrol_follow_test.c"), "-o", str(binary)]
            if sys.platform != "win32":
                command.append("-lm")
            subprocess.run(command, check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
