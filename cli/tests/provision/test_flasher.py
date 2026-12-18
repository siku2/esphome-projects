import json
import shutil
import subprocess
from datetime import date
from pathlib import Path

import pytest

from bean.provision.backup import (
    check_backup_dir,
    default_backup_dir,
    load_backup,
    make_manifest,
    sha256_file,
    write_manifest,
)
from bean.provision.common import ProvisionError
from bean.provision.firmware import CHIPS, Chip
from bean.provision.flasher import (
    ChipInfo,
    Preflight,
    parse_flash_id,
    parse_flash_size,
)
from tests.provision.factory_image import MIB, chip


def flash_id(chip: str, size: str, extra: str = "") -> str:
    return (
        "esptool v5\n"
        + f"Chip type:          {chip}{extra}\n"
        + "Features:           Wi-Fi\n"
        + "MAC:                aa:bb:cc:dd:ee:ff\n"
        + f"Detected flash size: {size}\n"
    )


@pytest.mark.parametrize(
    ("name", "target"),
    [(c.label, c) for c in CHIPS] + [("ESP32-D0WD-V3", chip("ESP32"))],
    ids=lambda value: value if isinstance(value, str) else "",
)
def test_flash_id_for_each_chip(name: str, target: Chip) -> None:
    info = parse_flash_id(flash_id(name, "4MB", " (revision v1.0)"))
    assert info.chip == target
    assert info.flash_size == 4 * MIB
    assert info.mac == "aa:bb:cc:dd:ee:ff"


def test_flash_id_with_an_eui64() -> None:
    output = flash_id("ESP32-C6", "8MB").replace(
        "MAC:                aa:bb:cc:dd:ee:ff\n",
        "MAC:                aa:bb:cc:ff:fe:dd:ee:ff\n"
        + "BASE MAC:           aa:bb:cc:dd:ee:ff\n"
        + "MAC_EXT:            ff:fe\n",
    )
    assert parse_flash_id(output).mac == "aa:bb:cc:dd:ee:ff"


@pytest.mark.parametrize(
    ("output", "message"),
    [
        (flash_id("ESP32-S3 (Secure Download Mode)", "16MB"), "download mode"),
        (flash_id("ESP8266", "4MB"), "not supported"),
        (flash_id("ESP32-S3", "huge"), "flash size"),
        ("Chip type: ESP32-S3\nDetected flash size: 4MB\n", "MAC address"),
    ],
)
def test_flash_id_refusals(output: str, message: str) -> None:
    with pytest.raises(ProvisionError, match=message):
        _ = parse_flash_id(output)


def test_flash_sizes() -> None:
    assert parse_flash_size("16MB") == 16 * MIB
    assert parse_flash_size("512KB") == 512 * 1024
    with pytest.raises(ProvisionError):
        _ = parse_flash_size("16 MB")


def make_backup_dir(path: Path, size: int = 4096) -> Preflight:
    pre = Preflight(
        ChipInfo(chip("ESP32-S3"), "aa:bb:cc:dd:ee:ff", size),
        "text",
        {"BLOCK_USR_DATA": "01 00"},
    )
    path.mkdir()
    _ = (path / "flash.bin").write_bytes(b"\x01" * size)
    write_manifest(path, make_manifest(pre, sha256_file(path / "flash.bin")))
    return pre


def test_manifest_round_trip(tmp_path: Path) -> None:
    pre = make_backup_dir(tmp_path / "backup")
    backup = load_backup(tmp_path / "backup")
    assert backup.mac == pre.chip.mac
    assert backup.chip == pre.chip.chip
    assert backup.flash_size == 4096
    assert backup.efuses == {"BLOCK_USR_DATA": "01 00"}


def test_manifest_detects_changes(tmp_path: Path) -> None:
    _ = make_backup_dir(tmp_path / "backup")
    image = tmp_path / "backup/flash.bin"
    _ = image.write_bytes(b"\x02" * 4096)
    with pytest.raises(ProvisionError, match="sha256"):
        _ = load_backup(tmp_path / "backup")
    _ = image.write_bytes(b"\x01" * 100)
    with pytest.raises(ProvisionError, match="flash size"):
        _ = load_backup(tmp_path / "backup")


def test_manifest_errors(tmp_path: Path) -> None:
    with pytest.raises(ProvisionError, match="Cannot read"):
        _ = load_backup(tmp_path)
    _ = make_backup_dir(tmp_path / "backup")
    manifest = tmp_path / "backup/manifest.json"
    data = json.loads(manifest.read_text())
    data["chip"] = "esp8266"
    _ = manifest.write_text(json.dumps(data))
    with pytest.raises(ProvisionError, match="chip"):
        _ = load_backup(tmp_path / "backup")


def test_backup_dir_must_be_empty(tmp_path: Path) -> None:
    assert check_backup_dir(tmp_path / "new") == tmp_path / "new"
    (tmp_path / "full").mkdir()
    _ = (tmp_path / "full/file").write_bytes(b"")
    with pytest.raises(ProvisionError, match="empty"):
        _ = check_backup_dir(tmp_path / "full")


def git_repo(path: Path, ignore: str = "") -> Path:
    git = shutil.which("git")
    if git is None:
        pytest.skip("git is not available")
    _ = subprocess.run(
        [git, "-c", "init.defaultBranch=main", "init", "-q", str(path)], check=True
    )
    _ = (path / ".gitignore").write_text(ignore)
    return path


@pytest.fixture(autouse=True)
def no_global_git_config(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("GIT_CONFIG_GLOBAL", "/dev/null")
    monkeypatch.setenv("GIT_CONFIG_SYSTEM", "/dev/null")


def test_default_backup_dir(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)
    day = date(2026, 10, 24)
    first = default_backup_dir("kopi", day)
    assert first == Path("backups/kopi-2026-10-24")
    first.mkdir(parents=True)
    assert default_backup_dir("kopi", day) == first
    _ = (first / "file").write_bytes(b"")
    second = default_backup_dir("kopi", day)
    assert second == Path("backups/kopi-2026-10-24-2")
    second.mkdir()
    _ = (second / "file").write_bytes(b"")
    assert default_backup_dir("kopi", day) == Path("backups/kopi-2026-10-24-3")


@pytest.mark.parametrize(
    ("target", "refused"), [("backups/x", False), ("other/x", True)]
)
def test_backup_dir_in_own_repo_must_be_ignored(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, target: str, refused: bool
) -> None:
    repo = git_repo(tmp_path / "repo", "/backups/\n")
    monkeypatch.chdir(repo)
    if refused:
        with pytest.raises(ProvisionError, match="not ignored"):
            _ = check_backup_dir(repo / target)
    else:
        assert check_backup_dir(repo / target) == repo / target


def test_backup_dir_in_other_repo_is_allowed_with_a_note(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    own = git_repo(tmp_path / "own")
    other = git_repo(tmp_path / "other")
    monkeypatch.chdir(own)
    _ = check_backup_dir(other / "backups/x")
    output = capsys.readouterr().out
    assert f"git work tree {other.resolve()}" in output
    assert "private repository" in output


def test_backup_dir_outside_any_repo_is_allowed(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    own = git_repo(tmp_path / "own")
    monkeypatch.chdir(own)
    _ = check_backup_dir(tmp_path / "plain/x")
    assert capsys.readouterr().out == ""
