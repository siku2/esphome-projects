from pathlib import Path

import pytest

from bean.provision.common import ProvisionError
from bean.provision.firmware import (
    CHIPS,
    Chip,
    app_name,
    check_project,
    check_target,
    read_firmware,
)
from tests.provision.factory_image import MIB, build_image, chip

S3 = chip("ESP32-S3")


def write(tmp_path: Path, data: bytes) -> Path:
    path = tmp_path / "firmware.bin"
    _ = path.write_bytes(data)
    return path


@pytest.mark.parametrize("target", CHIPS, ids=lambda c: c.label)
def test_every_chip_id_matches_only_its_chip(tmp_path: Path, target: Chip) -> None:
    image = build_image(
        chip_id=target.image_id, bootloader_offset=target.bootloader_offset
    )
    firmware = read_firmware(write(tmp_path, image))
    check_target(firmware, target, 16 * MIB)
    other = next(c for c in CHIPS if c is not target)
    with pytest.raises(ProvisionError, match="chip id"):
        check_target(firmware, other, 16 * MIB)


def test_bootloader_must_be_at_the_offset_of_its_chip(tmp_path: Path) -> None:
    esp32 = chip("ESP32")
    with pytest.raises(ProvisionError, match="chip id"):
        _ = read_firmware(write(tmp_path, build_image(chip_id=esp32.image_id)))
    with pytest.raises(ProvisionError, match="chip id"):
        _ = read_firmware(write(tmp_path, build_image(bootloader_offset=0x1000)))
    both = bytearray(build_image(chip_id=esp32.image_id, bootloader_offset=0x1000))
    both[0] = 0xE9
    with pytest.raises(ProvisionError, match="chip id"):
        _ = read_firmware(write(tmp_path, bytes(both)))


def test_declared_flash_must_fit_the_device(tmp_path: Path) -> None:
    firmware = read_firmware(write(tmp_path, build_image(size_code=4)))
    check_target(firmware, S3, 16 * MIB)
    with pytest.raises(ProvisionError, match="16 MiB"):
        check_target(firmware, S3, 4 * MIB)
    small = read_firmware(write(tmp_path, build_image(size_code=2)))
    check_target(small, S3, 16 * MIB)


def test_app_name_is_read_from_the_app_description(tmp_path: Path) -> None:
    firmware = read_firmware(write(tmp_path, build_image(name="bean-kopi")))
    assert app_name(firmware) == "bean-kopi"


def test_project_name_must_be_in_the_image(tmp_path: Path) -> None:
    firmware = read_firmware(write(tmp_path, build_image(extra=b"siku2.zeromouse")))
    check_project(firmware, b"siku2.zeromouse")
    with pytest.raises(ProvisionError):
        check_project(firmware, b"other.project")


GOOD = build_image()


@pytest.mark.parametrize(
    "data",
    [
        b"\x00" + GOOD[1:],
        GOOD[:12] + b"\x63\x00" + GOOD[14:],
        GOOD[:3] + b"\xf0" + GOOD[4:],
        GOOD[:0x8000] + b"\xff" * 0x1000 + GOOD[0x9000:],
        GOOD[:0x8000],
    ],
    ids=["magic", "chip", "size", "table", "short"],
)
def test_rejects_images_that_are_not_factory_images(
    tmp_path: Path, data: bytes
) -> None:
    with pytest.raises(ProvisionError):
        _ = read_firmware(write(tmp_path, data))


def test_rejects_a_missing_file(tmp_path: Path) -> None:
    with pytest.raises(ProvisionError):
        _ = read_firmware(tmp_path / "missing.bin")
