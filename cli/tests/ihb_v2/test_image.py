import hashlib
import struct
from pathlib import Path

import pytest

from bean import cli
from bean.ihb_v2 import cli as ihb_v2_cli
from bean.ihb_v2 import image


def make_boot() -> bytes:
    data = bytearray(b"\xff" * 0x3000)
    ivt = struct.pack(
        "<8I",
        image.IVT_HEADER,
        image.FLASH + 0x2000,
        0,
        0,
        image.FLASH + 0x1020,
        image.FLASH + 0x1000,
        0,
        0,
    )
    data[0x1000:0x1020] = ivt
    data[0x1020:0x102C] = struct.pack("<3I", image.FLASH, len(data), 0)
    vectors = [image.RAM[0] + 0x1000, image.FLASH + 0x2101] + [
        image.FLASH + 0x2201
    ] * 14
    data[0x2000:0x2040] = struct.pack("<16I", *vectors)
    return bytes(data)


def make_app(body: bytes = b"\x00" * 0x100) -> bytes:
    hdr_size = 0x400
    header = struct.pack("<IIHHII", image.IMG_MAGIC, 0, hdr_size, 0, len(body), 0)
    header += b"\x00" * (hdr_size - len(header))
    vectors = struct.pack("<2I", image.RAM[0] + 0x1000, image.FLASH + 0x20000 + 0x4C1)
    body = vectors + body[8:]
    signed = header + body
    digest = hashlib.sha256(signed).digest()
    tlv = struct.pack("<BBH", image.TLV_SHA256, 0, len(digest)) + digest
    return signed + struct.pack("<HH", image.TLV_INFO_MAGIC, len(tlv) + 4) + tlv


def check_boot(boot: bytes) -> image.Report:
    report = image.Report()
    image.check_boot(boot, report)
    return report


def check_app(app: bytes) -> image.Report:
    report = image.Report()
    image.check_app(app, report)
    return report


def test_build_pads_the_boot_image_up_to_the_app_offset() -> None:
    flash = image.build_image(b"boot", b"app", 8)
    assert flash == b"boot" + b"\xff" * 4 + b"app"


def test_build_rejects_a_boot_image_that_is_too_large() -> None:
    with pytest.raises(image.ImageError):
        image.build_image(b"x" * 9, b"app", 8)


def test_valid_boot_image_passes() -> None:
    assert check_boot(make_boot()).problems == []


def test_boot_image_with_a_wrong_length_fails() -> None:
    report = check_boot(make_boot() + b"\x00")
    assert any("boot data length" in p for p in report.problems)


def test_boot_image_with_a_bad_reset_vector_fails() -> None:
    boot = bytearray(make_boot())
    boot[0x2004:0x2008] = struct.pack("<I", 0x10000001)
    assert any("reset vector" in p for p in check_boot(bytes(boot)).problems)


def test_valid_app_passes() -> None:
    assert check_app(make_app()).problems == []


def test_app_with_a_changed_body_fails_the_hash() -> None:
    app = bytearray(make_app())
    app[0x450] ^= 1
    assert any("SHA256" in p for p in check_app(bytes(app)).problems)


def test_app_with_a_bad_magic_fails() -> None:
    app = b"\x00" * 4 + make_app()[4:]
    assert check_app(app).problems == ["app image magic"]


def test_truncated_app_fails_without_raising() -> None:
    assert check_app(make_app()[:0x410]).problems


def test_embedded_check_counts_the_boot_image() -> None:
    boot = make_boot()
    report = image.Report()
    image.check_embedded(image.build_image(boot, make_app()), boot, report)
    assert report.problems == []
    image.check_embedded(b"nothing", boot, report)
    assert len(report.problems) == 1


def test_flash_image_command(tmp_path: Path) -> None:
    boot = tmp_path / "boot.bin"
    app = tmp_path / "app.bin"
    out = tmp_path / "flash.bin"
    boot.write_bytes(make_boot())
    app.write_bytes(make_app())
    args = cli.build_parser().parse_args(
        [ihb_v2_cli.GROUP, "flash-image", str(boot), str(app), str(out)]
    )
    assert args.run(args) == 0
    assert out.read_bytes() == image.build_image(boot.read_bytes(), app.read_bytes())
