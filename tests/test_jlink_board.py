"""Exercise J-Link preflight only. Never resolve or launch a programmer."""
import hashlib
import json
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
PS = shutil.which("pwsh") or shutil.which("powershell")
GD_BOOT = ROOT / "platform/targets/gd32f105_abox_boot/dist/ABox_GD_V3_NOR_Boot.bin"
BOOT = "ABox_Boot.bin"
FULL = "Patrol_Vehicle_Chassis_Full.bin"
MANIFEST = "release.manifest.json"
VERSION = "patrol-chassis-1.2.3-v3"
PREFIX = "PATROL_VEHICLE_CHASSIS_FW_VERSION="


def artifact(address, data):
    return dict(load_address=address, length=len(data), sha256=hashlib.sha256(data).hexdigest())


@unittest.skipUnless(PS, "PowerShell required for J-Link preflight tests")
class JLinkBoardTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.temp = Path(tmp.name)

    def preview(self, script, *args, expected, fails=False):
        result = subprocess.run([
            PS, "-NoProfile", "-NonInteractive", "-ExecutionPolicy", "Bypass",
            "-File", ROOT / "tools" / script, "-WhatIf",
            "-JLinkExe", self.temp / "missing" / "JLink.exe", *args,
        ], capture_output=True, encoding="utf-8", errors="replace", timeout=30)
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode != 0, fails, output)
        self.assertIn(expected, output)

    def flash(self, image, board, error=None):
        mode = "Boot" if image.name == BOOT or image == GD_BOOT else "Full"
        args = ["-Board", board] if board else []
        device = "STM32F105RC" if board in (None, "v2") else "GD32F105RCT6"
        self.preview("flash_jlink.ps1", "-Binary", image, "-Mode", mode, *args,
                     expected=error or f"{board or 'v2'} ({device})", fails=bool(error))

    def make_candidate(self, folder, marker="ABOX_BOARD=v3", version=VERSION, **changes):
        """Use the actual frozen V3 Boot and synthetic App markers, never a firmware build."""
        folder.mkdir(exist_ok=True)
        boot = GD_BOOT.read_bytes()
        app = struct.pack("<II", 0x20010000, 0x08008009)
        app += f"ABOX_MCU=GD32F105RCT6\0{marker}\0{PREFIX}{version}\0".encode("ascii")
        full = boot + app
        manifest = dict(
            product="patrol_vehicle_chassis", board="v3", hardware="gd32f105_ec800_v3",
            version=version, version_marker=PREFIX + version,
            ota_scheme="boot_v2_nor", boot_version="abox-boot-2.3.0-gd-v3-nor",
            artifacts=[artifact("0x08000000", boot), artifact("0x08008000", app),
                       artifact("0x08000000", full)],
        )
        manifest.update(changes)
        (folder / BOOT).write_bytes(boot)
        (folder / FULL).write_bytes(full)
        (folder / MANIFEST).write_text(json.dumps(manifest), encoding="utf-8")

    def test_named_full_uses_its_board_manifest(self):
        base = "patrol-chassis-1.2.3"
        package = self.temp / base
        package.mkdir()
        board = package / (base + "-V3")
        self.make_candidate(board)
        image = package / (board.name + ".bin")
        image.write_bytes((board / FULL).read_bytes())
        self.flash(image, "v3")
        self.flash(image, "v1", "Frozen Boot mismatch")
        wrong = package / (base + "-V1.bin")
        wrong.write_bytes(image.read_bytes())
        self.flash(wrong, "v3", "Named Full image")
        image.write_bytes(image.read_bytes() + b"\0")
        self.flash(image, "v3", "Image hash or size mismatch")

    def test_existing_releases_and_default_v2(self):
        for board in ("v1", "v2"):
            for name in (BOOT, FULL):
                with self.subTest(board=board, name=name):
                    self.flash(ROOT / "dist" / board / name, "v1" if board == "v1" else None)

    def test_standalone_v2_and_online_debug(self):
        package = ROOT / "dist/v2"
        image = self.temp / FULL
        data = (package / FULL).read_bytes()
        image.write_bytes(data)
        self.flash(image, None)
        release = json.loads((package / MANIFEST).read_text(encoding="utf-8-sig"))
        debug = dict(kind="online-debug", app_version=release["version"],
                     boot_version=release["boot_version"], full_length=len(data),
                     full_sha256=hashlib.sha256(data).hexdigest())
        (self.temp / "debug.manifest.json").write_text(json.dumps(debug), encoding="utf-8")
        self.flash(image, None)
        image.write_bytes(data + b"\0")
        self.flash(image, None, "Debug manifest")

    def test_v3_candidate_and_standalone_frozen_boot(self):
        self.make_candidate(self.temp)
        self.flash(self.temp / BOOT, "v3")
        self.flash(self.temp / FULL, "v3")
        self.flash(GD_BOOT, "v3")
        self.flash(self.temp / FULL, None, "Frozen Boot mismatch")

    def test_same_mcu_does_not_allow_swapping_boards(self):
        self.make_candidate(self.temp)
        for name in (BOOT, FULL):
            with self.subTest(name=name):
                self.flash(ROOT / "dist/v1" / name, "v3", "Frozen Boot mismatch")
                self.flash(self.temp / name, "v1", "Frozen Boot mismatch")

    def test_v3_checks_app_even_when_package_hashes_match(self):
        for changes, error in [
            ({"marker": ""}, "App board marker"),
            ({"marker": "ABOX_BOARD=v1"}, "App board marker"),
            ({"version": "patrol-chassis-1.2.3-v1"}, "App version"),
        ]:
            with self.subTest(changes=changes):
                self.make_candidate(self.temp, **changes)
                self.flash(self.temp / FULL, "v3", error)

    def test_v3_checks_manifest_and_hashes(self):
        for changes in ({"board": "v1"}, {"ota_scheme": "boot_v2_ufs"},
                        {"boot_version": "abox-boot-2.3.0-gd"}):
            with self.subTest(changes=changes):
                self.make_candidate(self.temp, **changes)
                self.flash(self.temp / BOOT, "v3", "Package manifest")
        self.make_candidate(self.temp)
        image = self.temp / FULL
        image.write_bytes(image.read_bytes() + b"\0")
        self.flash(image, "v3", "Image hash or size mismatch")
        (self.temp / MANIFEST).unlink()
        self.flash(image, "v3", "V3 Full requires")

    def test_full_cannot_reach_recovery_page(self):
        image = self.temp / FULL
        image.write_bytes((ROOT / "dist/v2" / FULL).read_bytes().ljust(0x3E001, b"\xff"))
        self.flash(image, "v2", "Invalid Full size")

    def test_reset_and_read_are_board_aware_and_dry_run_is_read_only(self):
        output = self.temp / "missing-output" / "config.bin"
        for board, device in ((None, "STM32F105RC"), ("v1", "GD32F105RCT6"), ("v3", "GD32F105RCT6")):
            with self.subTest(board=board):
                args = ["-Board", board] if board else []
                expected = f"{board or 'v2'} ({device})"
                self.preview("jlink_reset.ps1", *args, expected=expected)
                self.preview("read_jlink_config.ps1", "-Output", output, *args, expected=expected)
                self.assertFalse(output.parent.exists())


if __name__ == "__main__":
    unittest.main()
