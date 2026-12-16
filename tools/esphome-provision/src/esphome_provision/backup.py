"""Backup directories and manifests."""

import hashlib
import json
import os
import subprocess
from dataclasses import dataclass
from datetime import UTC, date, datetime
from pathlib import Path

from esphome_provision.common import ProvisionError
from esphome_provision.firmware import Chip, chip_by_esptool_id
from esphome_provision.flasher import LONG_TIMEOUT, Preflight, esptool

TOOL = "esphome_provision 1"


def repo_root() -> Path:
    try:
        result = subprocess.run(
            ["git", "rev-parse", "--show-toplevel"],
            capture_output=True,
            text=True,
            check=True,
            timeout=30,
        )
    except (OSError, subprocess.SubprocessError) as error:
        raise ProvisionError(
            "Run this from inside the esphome-projects repository"
        ) from error
    return Path(result.stdout.strip())


def run_git(parent: Path, *args: str) -> subprocess.CompletedProcess[str]:
    try:
        return subprocess.run(
            ["git", "-C", str(parent), *args],
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )
    except (OSError, subprocess.SubprocessError) as error:
        raise ProvisionError(
            "Cannot run git to check where the backup directory is"
        ) from error


def check_git_placement(path: Path) -> None:
    """Allow a path in a git work tree only if it is ignored or not in our own repository."""
    parent = path
    while not parent.exists():
        parent = parent.parent
    result = run_git(parent, "rev-parse", "--show-toplevel")
    if result.returncode != 0:
        if "not a git repository" in result.stderr:
            return
        raise ProvisionError(
            "git could not tell whether the backup directory is in a work tree"
        )
    top = Path(result.stdout.strip()).resolve()
    ignored = run_git(parent, "check-ignore", "-q", str(path))
    if ignored.returncode == 0:
        return
    if ignored.returncode != 1:
        raise ProvisionError(
            "git could not tell whether the backup directory is ignored"
        )
    if top == repo_root().resolve():
        raise ProvisionError(
            f"The backup directory is inside the git work tree {top} and is not ignored. "
            + "Backups contain device keys, so add the directory to .gitignore"
        )
    print(
        f"The backup is inside the git work tree {top} and contains device keys. "
        + "Commit it only to a private repository."
    )


def default_backup_dir(name: str, today: date | None = None) -> Path:
    """Return backups/<name>-<date>, numbered if it is taken."""
    base = Path("backups") / f"{name}-{(today or date.today()).isoformat()}"
    path = base
    number = 2
    while path.exists() and (not path.is_dir() or any(path.iterdir())):
        path = base.with_name(f"{base.name}-{number}")
        number += 1
    return path


def check_backup_dir(path: Path) -> Path:
    path = path.expanduser().absolute()
    if path.exists():
        if not path.is_dir() or any(path.iterdir()):
            raise ProvisionError(
                f"The backup directory {path} must be empty or not exist"
            )
    check_git_placement(path.resolve())
    return path


def write_private(path: Path, data: bytes) -> None:
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "wb") as handle:
        _ = handle.write(data)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while chunk := handle.read(1 << 20):
            digest.update(chunk)
    return digest.hexdigest()


def make_manifest(pre: Preflight, digest: str) -> dict[str, object]:
    return {
        "mac": pre.chip.mac,
        "chip": pre.chip.chip.esptool_id,
        "flash_size": pre.chip.flash_size,
        "efuses": pre.extra_efuses,
        "sha256": digest,
        "created_at": datetime.now(UTC).isoformat(timespec="seconds"),
        "tool": TOOL,
    }


def write_manifest(directory: Path, manifest: dict[str, object]) -> None:
    write_private(
        directory / "manifest.json", (json.dumps(manifest, indent=2) + "\n").encode()
    )


def make_backup(port: str, directory: Path, pre: Preflight) -> Path:
    chip = pre.chip.chip.esptool_id
    size = pre.chip.flash_size
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    directory.chmod(0o700)
    if any(directory.iterdir()):
        raise ProvisionError(f"The backup directory {directory} is not empty")
    write_private(directory / "efuses.txt", pre.efuse_text.encode())
    part = directory / "flash.bin.part"
    print("Reading the full flash")
    _ = esptool(
        port,
        "read-flash",
        "0",
        hex(size),
        str(part),
        chip=chip,
        what="Reading the flash",
        timeout=LONG_TIMEOUT,
        show=True,
    )
    part.chmod(0o600)
    if part.stat().st_size != size:
        raise ProvisionError("The flash dump has the wrong size")
    print("Verifying the dump against the chip")
    output = esptool(
        port,
        "verify-flash",
        "0",
        str(part),
        chip=chip,
        what="Verifying the backup",
        timeout=LONG_TIMEOUT,
        show=True,
    )
    if "digest matched" not in output:
        raise ProvisionError("The backup was not verified by the chip")
    image = directory / "flash.bin"
    _ = part.replace(image)
    digest = sha256_file(image)
    write_private(directory / "flash.bin.sha256", f"{digest}  flash.bin\n".encode())
    write_manifest(directory, make_manifest(pre, digest))
    print(f"Backup saved in {directory}")
    return image


@dataclass(frozen=True)
class Backup:
    image: Path
    mac: str
    chip: Chip
    flash_size: int
    efuses: dict[str, str]


def load_backup(directory: Path) -> Backup:
    try:
        manifest = json.loads((directory / "manifest.json").read_text())
    except (OSError, json.JSONDecodeError) as error:
        raise ProvisionError(f"Cannot read {directory}/manifest.json") from error
    image = directory / "flash.bin"
    if not isinstance(manifest, dict) or not image.is_file():
        raise ProvisionError("The backup directory is incomplete")
    chip = chip_by_esptool_id(manifest.get("chip"))
    size = manifest.get("flash_size")
    if chip is None or not isinstance(size, int) or size <= 0:
        raise ProvisionError("The backup manifest has no valid chip and flash size")
    if image.stat().st_size != size:
        raise ProvisionError("flash.bin does not have the flash size of the manifest")
    if sha256_file(image) != manifest.get("sha256"):
        raise ProvisionError("flash.bin does not match the sha256 in the manifest")
    mac = manifest.get("mac")
    if not isinstance(mac, str):
        raise ProvisionError("The backup manifest has no MAC address")
    efuses = manifest.get("efuses")
    board_id = manifest.get("board_id")
    if isinstance(efuses, dict):
        extra = {str(k): str(v) for k, v in efuses.items()}
    elif isinstance(board_id, int):
        # Manifests of the first tool version only kept the first byte of the user data block.
        extra = {"BLOCK_USR_DATA": f"{board_id:02x}"}
    else:
        raise ProvisionError("The backup manifest has no eFuse record")
    return Backup(image, mac, chip, size, extra)
