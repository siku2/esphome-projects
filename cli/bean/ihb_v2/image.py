"""Build and check the first-flash image: MCUboot followed by the signed app."""

import hashlib
import struct
from dataclasses import dataclass, field

FLASH = 0x60000000
RAM = (0x20000000, 0x20240000)
IMG_MAGIC = 0x96F3B83D
TLV_INFO_MAGIC = 0x6907
TLV_SHA256 = 0x10
SECTOR = 0x1000
IVT_OFFSET = 0x1000
IVT_HEADER = 0x412000D1
BOOT_PART_SIZE = 0x20000
APP_OFFSET = 0x20000
SLOT_SIZE = 0x1E8000


class ImageError(Exception):
    pass


@dataclass
class Report:
    problems: list[str] = field(default_factory=list[str])
    notes: list[str] = field(default_factory=list[str])

    def fail(self, message: str) -> None:
        self.problems.append(message)

    def ok(self, message: str) -> None:
        self.notes.append(message)


def build_image(boot: bytes, app: bytes, app_offset: int = APP_OFFSET) -> bytes:
    if len(boot) > app_offset:
        raise ImageError("The MCUboot image does not fit before the app slot")
    return boot + b"\xff" * (app_offset - len(boot)) + app


def check_boot(image: bytes, report: Report, part_size: int = BOOT_PART_SIZE) -> None:
    hdr, entry, r1, dcd, boot_data, self_, csf, r2 = struct.unpack_from(
        "<8I", image, IVT_OFFSET
    )
    start, length, plugin = struct.unpack_from("<3I", image, IVT_OFFSET + 0x20)
    if hdr != IVT_HEADER:
        report.fail(f"IVT header 0x{hdr:08x}")
    if self_ != FLASH + IVT_OFFSET:
        report.fail("IVT self pointer")
    if boot_data != FLASH + IVT_OFFSET + 0x20:
        report.fail("IVT boot data pointer")
    if dcd != 0 or csf != 0 or r1 != 0 or r2 != 0:
        report.fail("IVT dcd, csf or reserved words not zero")
    if start != FLASH:
        report.fail("boot data start")
    if length != len(image):
        report.fail(
            f"boot data length {length} differs from the image size {len(image)}"
        )
    if length > part_size:
        report.fail("image does not fit the mcuboot partition")
    if plugin != 0:
        report.fail("plugin flag set")
    check_vectors(image, entry, part_size, report)


def check_vectors(image: bytes, entry: int, part_size: int, report: Report) -> None:
    off = entry - FLASH
    if not 0 <= off <= len(image) - 64:
        report.fail("vector table outside the image")
        return
    sp, reset = struct.unpack_from("<2I", image, off)
    if entry & 0x3FF:
        report.fail("vector table is not 1 KB aligned")
    if not RAM[0] <= sp <= RAM[1]:
        report.fail("initial SP outside RAM")
    if not reset & 1 or not entry <= reset < FLASH + part_size:
        report.fail("reset vector outside the mcuboot partition")
    for i in range(2, 16):
        (v,) = struct.unpack_from("<I", image, off + 4 * i)
        if v and (not v & 1 or not FLASH <= v < FLASH + part_size):
            report.fail(f"exception vector {i} = 0x{v:08x}")
    report.ok("MCUboot vector table")


def check_app(
    app: bytes,
    report: Report,
    slot: int = APP_OFFSET,
    slot_size: int = SLOT_SIZE,
    boot_part: int = BOOT_PART_SIZE,
) -> None:
    magic, load, hdr_size, prot, img_size, flags = struct.unpack_from("<IIHHII", app, 0)
    if magic != IMG_MAGIC:
        report.fail("app image magic")
        return
    if flags != 0 or load != 0:
        report.fail("app flags or load address not zero")
    if hdr_size & 0x3FF:
        report.fail(f"app header size 0x{hdr_size:x} leaves the vector table unaligned")
    body = hdr_size + img_size
    if body + prot + 4 > len(app):
        report.fail("app image is shorter than its header says")
        return
    tlv_magic, tlv_len = struct.unpack_from("<HH", app, body + prot)
    if tlv_magic != TLV_INFO_MAGIC:
        report.fail(f"TLV info magic 0x{tlv_magic:x}")
    pos = body + prot + 4
    end = body + prot + tlv_len
    found: dict[int, bytes] = {}
    while pos + 4 <= min(end, len(app)):
        kind, _, length = struct.unpack_from("<BBH", app, pos)
        found[kind] = app[pos + 4 : pos + 4 + length]
        pos += 4 + length
    if set(found) != {TLV_SHA256}:
        report.fail(f"unexpected TLV types {sorted(hex(t) for t in found)}")
    if found.get(TLV_SHA256) != hashlib.sha256(app[: body + prot]).digest():
        report.fail("SHA256 TLV does not match the image")
    else:
        report.ok("app SHA256 TLV matches")
    if len(app) != end:
        report.fail("trailing bytes after the TLV area")
    if len(app) > slot_size - 2 * SECTOR:
        report.fail("app larger than the slot minus the trailer and the swap sector")
    if slot < boot_part:
        report.fail("slot overlaps the mcuboot partition")
    if hdr_size + 8 > len(app):
        report.fail("app has no vector table")
        return
    sp, reset = struct.unpack_from("<2I", app, hdr_size)
    base = FLASH + slot + hdr_size
    if not RAM[0] <= sp <= RAM[1]:
        report.fail("app SP outside RAM")
    if not reset & 1 or not base <= reset < FLASH + slot + slot_size:
        report.fail("app reset vector outside the slot")


def check_embedded(flash: bytes, boot: bytes, report: Report) -> None:
    count = flash.count(boot)
    if count != 1:
        report.fail(f"the flash image contains MCUboot {count} times")
    else:
        report.ok("the flash image contains MCUboot once")
