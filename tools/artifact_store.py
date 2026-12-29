"""Validate and publish firmware sets, rolling back failed directory swaps."""
from __future__ import annotations

import argparse
from contextlib import ExitStack, contextmanager
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import stat
import struct
import tempfile
import uuid
import zlib

if __package__:
    from .make_bootstate_image import make_pages
else:
    from make_bootstate_image import make_pages

DESTINATIONS = {
    "dist": "release_pair",
    "out/candidates/v1": "images_v1",
    "out/candidates/v2": "images_v2",
    "out/candidates/v3": "images_v3",
    "out/candidates/bench-steering": "candidate",
    "out/candidates/bench-drive": "candidate",
    "out/debug/online": "debug",
    "platform/targets/gd32f105_abox_boot/dist": "gd_frozen_boot",
}
APP = "Patrol_Vehicle_Chassis_App.bin"
BOOT = "ABox_Boot.bin"
FULL = "Patrol_Vehicle_Chassis_Full.bin"
RELEASE_FILES = {APP, BOOT, FULL, "release.manifest.json"}
STATE_FILES = ("astate.bin", "bstate.bin")


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def checked_path(root: Path, path: Path) -> Path:
    """Reject the root itself, escapes, and any existing reparse-point ancestor."""
    root = Path(os.path.abspath(root))
    path = Path(os.path.abspath(path))
    if path == root or not path.is_relative_to(root):
        raise ValueError(f"Path outside managed root: {path}")
    for part in [path, *path.parents]:
        try:
            info = part.lstat()
        except FileNotFoundError:
            continue
        if stat.S_ISLNK(info.st_mode) or getattr(info, "st_file_attributes", 0) & 0x400:
            raise ValueError(f"Reparse point is not a managed path: {part}")
    return path


def checked_tree(root: Path, path: Path) -> list[Path]:
    path = checked_path(root, path)
    found = []
    if path.is_dir():
        for child in path.iterdir():
            found.append(checked_path(root, child))
            if child.is_dir():
                found.extend(checked_tree(root, child))
    return found


def remove_tree(root: Path, path: Path) -> None:
    checked_tree(root, path)
    if path.is_dir():
        shutil.rmtree(path)
    elif path.exists():
        path.unlink()


def validate(directory: Path, kind: str) -> None:
    if kind == "release_pair":
        validate_release_pair(directory)
        return
    if kind == "gd_frozen_boot":
        v1_files = {BOOT, "manifest.json"}
        v3_image = "ABox_GD_V3_NOR_Boot.bin"
        v3_manifest = "manifest-v3-nor.json"
        files = {p.name for p in directory.iterdir()}
        if files not in (v1_files, v1_files | {v3_image, v3_manifest}):
            raise ValueError("Unexpected GD frozen Boot artifact set")
        manifest = json.loads((directory / "manifest.json").read_text(encoding="utf-8-sig"))
        verifier = (Path(__file__).resolve().parents[1] /
                    "platform/targets/gd32f105_abox_boot/tools/verify_boot_artifact.py")
        spec = importlib.util.spec_from_file_location("gd_boot_verifier", verifier)
        if spec is None or spec.loader is None:
            raise ValueError("Cannot load GD Boot verifier")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        actual = module.verify(directory / BOOT)
        required = {"manifest_version": 1, "target": "gd32f105_abox_boot",
                    "mcu": "GD32F105RCT6", "hardware_contract": "abox_gd32f105_ec800_v1",
                    "boot_version": "abox-boot-2.3.0-gd", "load_address": "0x08000000",
                    "app_address": "0x08008000", "boot_state_pages": ["0x0803E800", "0x0803F000"],
                    "config_page": "0x0803F800"}
        if any(manifest.get(key) != value for key, value in required.items()):
            raise ValueError("GD frozen Boot manifest identity or layout mismatch")
        if any(str(manifest.get(key, "")).lower() != str(actual[key]).lower()
               for key in ("size", "sha256", "crc32", "boot_version")):
            raise ValueError("GD frozen Boot manifest does not match image")
        if v3_image in files:
            manifest_v3 = json.loads((directory / v3_manifest).read_text(encoding="utf-8-sig"))
            actual_v3 = module.verify(directory / v3_image, nor=True)
            if any(str(manifest_v3.get(key, "")).lower() != str(value).lower()
                   for key, value in actual_v3.items()):
                raise ValueError("GD V3 NOR frozen Boot manifest does not match image")
        return
    if kind.startswith("images_"):
        board = kind.removeprefix("images_")
        validate_variant(directory, board, candidate=True)
        return
    manifest_name = {"release": "release.manifest.json", "v3_candidate": "release.manifest.json",
                     "candidate": "candidate.manifest.json",
                     "debug": "debug.manifest.json"}[kind]
    expected = {APP, manifest_name} if kind == "candidate" else {APP, BOOT, FULL, manifest_name}
    if {p.name for p in directory.iterdir()} != expected:
        raise ValueError(f"Unexpected artifact set: {directory}")
    m = json.loads((directory / manifest_name).read_text(encoding="utf-8-sig"))
    app = (directory / APP).read_bytes()
    if not 8 <= len(app) <= 0x36000:
        raise ValueError("App exceeds 0x08008000..0x0803DFFF")
    sp, reset = struct.unpack_from("<II", app)
    if not (0x20000000 <= sp <= 0x20010000 and sp % 8 == 0 and
            reset & 1 and 0x08008000 <= (reset & ~1) < 0x08008000 + len(app)):
        raise ValueError("Invalid App vectors")
    version = m["app_version"] if kind == "debug" else m["version"]
    if ("PATROL_VEHICLE_CHASSIS_FW_VERSION=" + version).encode("ascii") not in app:
        raise ValueError("App version marker mismatch")
    if kind == "candidate":
        if m["product"] != "patrol_vehicle_chassis" or not m["candidate"] or m["startup_permit"]:
            raise ValueError("Invalid candidate identity or startup permit")
        if m.get("board") == "v3" or b"ABOX_BOARD=v3\0" in app or version.endswith("-v3"):
            validate_v3_app(m, app)
        if len(app) != m["size"] or digest(directory / APP) != m["sha256"].lower():
            raise ValueError("Candidate hash/length mismatch")
        return
    boot = (directory / BOOT).read_bytes()
    full = (directory / FULL).read_bytes()
    if not 8 <= len(boot) <= 0x8000 or len(full) != 0x8000 + len(app):
        raise ValueError("Boot/Full length mismatch")
    boot_sp, boot_reset = struct.unpack_from("<II", boot)
    if not (0x20000000 <= boot_sp <= 0x20010000 and boot_sp % 8 == 0 and
            boot_reset & 1 and 0x08000000 <= (boot_reset & ~1) < 0x08000000 + len(boot)):
        raise ValueError("Invalid Boot vectors")
    if full[:len(boot)] != boot or full[0x8000:] != app:
        raise ValueError("Full image does not contain the exact Boot and App")
    if kind == "debug":
        if m["kind"] != "online-debug" or m["full_length"] != len(full) or m["full_sha256"].lower() != digest(directory / FULL):
            raise ValueError("Debug manifest mismatch")
        return
    if (m["product"] != "patrol_vehicle_chassis" or m["configuration"] != "Release" or
            (m["product_dirty"] and kind != "v3_candidate") or m["platform_dirty"] or
            m.get("startup_motion_permit") is not False):
        raise ValueError("Invalid formal release identity/build state")
    if (m["app_range"] != "0x08008000..0x0803DFFF" or
            m.get("config_recovery_page") != "0x0803E000" or
            m["boot_state_pages"] != ["0x0803E800", "0x0803F000"] or m["config_page"] != "0x0803F800"):
        raise ValueError("Flash layout mismatch")
    artifacts = m["artifacts"]
    if len(artifacts) != 3 or {a["name"] for a in artifacts} != {APP, BOOT, FULL}:
        raise ValueError("Incomplete release manifest")
    for entry in artifacts:
        p = directory / entry["name"]
        address = "0x08008000" if p.name == APP else "0x08000000"
        if (entry["length"] != p.stat().st_size or entry["sha256"].lower() != digest(p) or
                entry["crc32"].lower() != f"{zlib.crc32(p.read_bytes()):08x}" or
                entry["load_address"] != address or entry["includes_device_config"] or entry["includes_boot_state"]):
            raise ValueError(f"Release manifest mismatch: {p.name}")


def validate_v3_app(manifest: dict, app: bytes) -> None:
    if (manifest.get("board") != "v3" or manifest.get("hardware") != "gd32f105_ec800_v3" or
            not re.fullmatch(r"patrol-chassis-\d+\.\d+\.\d+-v3", manifest["version"]) or
            re.findall(rb"ABOX_BOARD=([^\0]+)\0", app) != [b"v3"] or
            re.findall(rb"ABOX_MCU=([^\0]+)\0", app) != [b"GD32F105RCT6"] or
            not isinstance(manifest.get("actuation_enabled"), bool) or
            manifest.get("actuation_enabled") is not manifest.get("power_output_enabled")):
        raise ValueError("V3 App identity or power gate mismatch")


def validate_variant(variant: Path, board: str, *, candidate: bool = False) -> dict:
    validate(variant, "v3_candidate" if candidate and board == "v3" else "release")
    contract_file = {"v1": "release_contract_v1.json", "v2": "release_contract.json",
                     "v3": "release_contract_v3.json"}[board]
    root = Path(__file__).resolve().parents[1]
    verifier = root / "platform/tools/publish_release.py"
    spec = importlib.util.spec_from_file_location("abox_release_verifier", verifier)
    if spec is None or spec.loader is None:
        raise ValueError("Cannot load shared release verifier")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    contract = json.loads((root / "tools" / contract_file).read_text(encoding="utf-8"))
    module.validate(variant, contract)
    manifest = json.loads((variant / "release.manifest.json").read_text(encoding="utf-8-sig"))
    if manifest.get("candidate", False) is not candidate:
        raise ValueError("Candidate and formal release destinations are separate")
    app = (variant / APP).read_bytes()
    if board == "v3":
        validate_v3_app(manifest, app)
    else:
        mcu = b"GD32F105RCT6" if board == "v1" else b"STM32F105RCT6"
        if re.findall(rb"ABOX_MCU=([^\0]+)\0", app) != [mcu] or b"ABOX_BOARD=v3\0" in app:
            raise ValueError("Release MCU marker mismatch")
        if candidate and (not manifest["version"].endswith("-" + board) or
                          manifest.get("ota_scheme") != "boot_v2_ufs"):
            raise ValueError("Candidate version or OTA scheme mismatch")
    return manifest


def validate_release_pair(directory: Path) -> None:
    """Bind each board's App to the matching frozen Boot and the same source."""
    checked_tree(directory.parent, directory)
    if {p.name for p in directory.iterdir()} != {"v1", "v2"} or any(
            not p.is_dir() or p.is_symlink() for p in directory.iterdir()):
        raise ValueError("Release root must contain exactly the v1 and v2 directories")
    v1, v2 = (validate_variant(directory / board, board) for board in ("v1", "v2"))
    check_pair(v1, v2)


def check_pair(v1: dict, v2: dict) -> None:
    v2_version = v2["version"]
    paired_suffixes = {"-v2": "-v1", "-st": "-gd"}
    v2_suffix = v2_version[-3:]
    if v2_suffix in paired_suffixes:
        expected_v1 = v2_version[:-3] + paired_suffixes[v2_suffix]
    elif re.fullmatch(r"patrol-chassis-[0-9]+\.[0-9]+\.[0-9]+", v2_version):
        expected_v1 = v2_version + "-gd"
    else:
        raise ValueError("Invalid V2 release version")
    if v1["version"] != expected_v1:
        raise ValueError("Release board versions do not match")
    for field in ("product", "configuration", "product_commit", "product_dirty", "platform_commit",
                  "platform_dirty", "startup_motion_permit", "steering_executor_compiled",
                  "drive_executor_compiled", "actuation_enabled", "power_output_enabled", "active_car",
                  "app_range", "config_recovery_page", "boot_state_pages", "config_page"):
        if field not in v2 or v1.get(field) != v2[field]:
            raise ValueError(f"Release variants disagree on {field}")


def check_version(version: str) -> None:
    if not re.fullmatch(r"patrol-chassis-[0-9]+\.[0-9]+\.[0-9]+", version) or len(version) > 28:
        raise ValueError("Expected base firmware version patrol-chassis-x.y.z")


def validate_flash_variant(leaf: Path, board: str) -> dict:
    """Verify both standalone state pages without changing the release contract."""
    if {p.name for p in leaf.iterdir()} != RELEASE_FILES.union(STATE_FILES) or any(
            not p.is_file() for p in leaf.iterdir()):
        raise ValueError(f"Incomplete or unexpected flash package files for {board}")
    # The shared platform verifier requires exactly the four release files.
    with tempfile.TemporaryDirectory() as tmp:
        for name in RELEASE_FILES:
            shutil.copyfile(leaf / name, Path(tmp) / name)
        manifest = validate_variant(Path(tmp), board, candidate=board == "v3")
    for name, expected in zip(STATE_FILES, make_pages(leaf / APP, manifest["version"])):
        if (leaf / name).read_bytes() != expected:
            raise ValueError(f"BootState mismatch for {board}/{name}")
    return manifest


def validate_bundle(directory: Path, version: str, *, staged: bool = False) -> None:
    """The folder uses -Vn, while the embedded version and OTA use -vn."""
    check_version(version)
    checked_tree(directory.parent, directory)
    boards = ("v1", "v2", "v3")
    names = {b: b if staged else f"{version}-{b.upper()}" for b in boards}
    if not staged and directory.name != version:
        raise ValueError("Firmware folder must match the base version")
    expected_entries = set(names.values())
    if not staged:
        expected_entries.update(name + ".bin" for name in names.values())
    if {p.name for p in directory.iterdir()} != expected_entries or any(
            not (directory / name).is_dir() for name in names.values()):
        raise ValueError("Incomplete or unexpected firmware bundle contents")
    manifests = {}
    for board, name in names.items():
        if staged:
            m = validate_variant(directory / name, board, candidate=board == "v3")
        else:
            m = validate_flash_variant(directory / name, board)
            image = directory / (name + ".bin")
            if not image.is_file() or digest(image) != digest(directory / name / FULL):
                raise ValueError(f"Named image differs from the verified Full image for {board}")
        expected = f"{version}-{board}"
        scheme = "boot_v2_nor" if board == "v3" else "boot_v2_ufs"
        if (m["version"] != expected or m.get("ota_scheme") != scheme or
                m.get("version_marker") != "PATROL_VEHICLE_CHASSIS_FW_VERSION=" + expected or
                m["product_dirty"] is not False or m["platform_dirty"] is not False):
            raise ValueError(f"Wrong version, OTA scheme or build state for {board}")
        for field in ("product_commit", "platform_commit"):
            if not m.get(field) or (manifests and m[field] != manifests["v1"][field]):
                raise ValueError(f"Firmware variants disagree on {field}")
        manifests[board] = m
    check_pair(manifests["v1"], manifests["v2"])
    for field in ("steering_executor_compiled", "drive_executor_compiled",
                  "actuation_enabled", "power_output_enabled"):
        expected = manifests["v1"].get(field)
        if not isinstance(expected, bool) or any(m.get(field) is not expected for m in manifests.values()):
            raise ValueError(f"Firmware variants must share a boolean value for {field}")


@contextmanager
def publication_lock(target: Path):
    lock = target.with_name(f".{target.name}-publish.lock")
    handle = lock.open("x")
    try:
        yield
    finally:
        handle.close()
        lock.unlink()


def install(root: Path, *outputs: tuple[Path, Path]) -> None:
    """Install validated directories together. Keep backups until every rename succeeds."""
    backups = []
    with ExitStack() as rollback:
        for incoming, target in outputs:
            if target.exists():
                backup = target.with_name(f".{target.name}-backup-{uuid.uuid4().hex}")
                os.replace(target, backup)
                rollback.callback(os.replace, backup, target)
                backups.append(backup)
            os.replace(incoming, target)
            rollback.callback(os.replace, target, incoming)
        rollback.pop_all()
    for backup in backups:
        remove_tree(root, backup)


def publish_bundle(root: Path, stage: Path, version: str) -> None:
    """Publish only this version and the platform's two formal dist variants."""
    check_version(version)
    root, stage = root.absolute(), stage.absolute()
    target = checked_path(root, root / "OUT" / version)
    dist = checked_path(root, root / "dist")
    for output in (dist, target):
        if stage == output or stage.is_relative_to(output) or output.is_relative_to(stage):
            raise ValueError("Stage and output overlap")
    validate_bundle(stage, version, staged=True)
    with publication_lock(dist), tempfile.TemporaryDirectory(dir=root, prefix=".firmware-incoming-") as tmp:
        checked_tree(root, dist)
        package, pair = Path(tmp) / version, Path(tmp) / "dist"
        for board in ("v1", "v2", "v3"):
            leaf = package / f"{version}-{board.upper()}"
            shutil.copytree(stage / board, leaf)
            shutil.copyfile(leaf / FULL, package / (leaf.name + ".bin"))
            if board != "v3":
                shutil.copytree(leaf, pair / board)
            for name, page in zip(STATE_FILES, make_pages(leaf / APP, f"{version}-{board}")):
                (leaf / name).write_bytes(page)
        validate_bundle(package, version)
        validate_release_pair(pair)
        # Rebuild missing files, but never discard a user's additional files.
        if target.exists():
            if not target.is_dir():
                raise ValueError(f"Expected a firmware directory: {target}")
            for old in checked_tree(root, target):
                new = package / old.relative_to(target)
                if not new.exists() or old.is_dir() != new.is_dir():
                    raise ValueError(f"Unmanaged entry in firmware package: {old}")
        for board in ("v1", "v2"):
            leaf = package / f"{version}-{board.upper()}"
            for name in RELEASE_FILES:
                if digest(leaf / name) != digest(pair / board / name):
                    raise ValueError(f"Versioned and formal copies differ for {board}/{name}")
        target.parent.mkdir(parents=True, exist_ok=True)
        install(root, (package, target), (pair, dist))


def publish(root: Path, stage: Path, destination: str) -> None:
    if destination not in DESTINATIONS:
        raise ValueError("Unsupported output directory")
    root = root.absolute()
    target = checked_path(root, root / destination)
    stage = stage.absolute()
    checked_tree(stage.parent, stage)
    if stage == target or stage.is_relative_to(target) or target.is_relative_to(stage):
        raise ValueError("Stage and output overlap")
    checked_tree(root, target)
    validate(stage, DESTINATIONS[destination])
    target.parent.mkdir(parents=True, exist_ok=True)
    token = uuid.uuid4().hex
    incoming = target.with_name(f".{target.name}-incoming-{token}")
    with publication_lock(target):
        if DESTINATIONS[destination] == "gd_frozen_boot" and target.exists():
            validate(target, "gd_frozen_boot")
            if any((target / name).read_bytes() != (stage / name).read_bytes()
                   for name in (BOOT, "manifest.json")):
                raise ValueError("Refusing to replace an existing frozen GD Boot")
            return
        try:
            shutil.copytree(stage, incoming)
            validate(incoming, DESTINATIONS[destination])
            install(root, (incoming, target))
        finally:
            if incoming.exists():
                remove_tree(root, incoming)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--stage", type=Path, required=True)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--destination", choices=DESTINATIONS)
    mode.add_argument("--bundle-version", help="Build the versioned three-board folder and the formal pair")
    parser.add_argument("--validate-only", action="store_true")
    args = parser.parse_args()
    if args.bundle_version is not None:
        if args.validate_only:
            validate_bundle(args.stage, args.bundle_version)
        else:
            publish_bundle(args.root, args.stage, args.bundle_version)
    elif args.validate_only:
        validate(args.stage, DESTINATIONS[args.destination])
    else:
        publish(args.root, args.stage, args.destination)


if __name__ == "__main__":
    main()
