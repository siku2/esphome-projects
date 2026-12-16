#!/usr/bin/env python3
"""Static checks for the MCUboot image and the app image."""

import argparse
import hashlib
import struct
import sys

FLASH = 0x60000000
RAM = (0x20000000, 0x20240000)
IMG_MAGIC = 0x96F3B83D
TLV_INFO_MAGIC = 0x6907
TLV_SHA256 = 0x10
SECTOR = 0x1000

errors = []


def fail(msg):
    errors.append(msg)
    print("FAIL", msg)


def ok(msg):
    print("ok  ", msg)


def check_ivt(image, part_size):
    hdr, entry, r1, dcd, boot_data, self_, csf, r2 = struct.unpack_from(
        "<8I", image, 0x1000
    )
    start, length, plugin = struct.unpack_from("<3I", image, 0x1020)
    print(
        "IVT hdr 0x%08x entry 0x%08x dcd 0x%08x boot_data 0x%08x self 0x%08x csf 0x%08x"
        % (hdr, entry, dcd, boot_data, self_, csf)
    )
    print("boot data start 0x%08x length %d plugin %d" % (start, length, plugin))
    if hdr != 0x412000D1:
        fail("IVT header 0x%08x" % hdr)
    if self_ != FLASH + 0x1000:
        fail("IVT self pointer")
    if boot_data != FLASH + 0x1020:
        fail("IVT boot data pointer")
    if dcd != 0 or csf != 0 or r1 != 0 or r2 != 0:
        fail("IVT dcd, csf or reserved words not zero")
    if start != FLASH:
        fail("boot data start")
    if length != len(image):
        fail(
            "boot data length %d differs from the image size %d" % (length, len(image))
        )
    if length > part_size:
        fail("image does not fit the mcuboot partition")
    if plugin != 0:
        fail("plugin flag set")
    return entry


def check_vectors(image, entry, part_size):
    off = entry - FLASH
    sp, reset = struct.unpack_from("<2I", image, off)
    print("vector table at 0x%08x, SP 0x%08x, reset 0x%08x" % (entry, sp, reset))
    if entry & 0x3FF:
        fail("vector table is not 1 KB aligned")
    if not RAM[0] <= sp <= RAM[1]:
        fail("initial SP outside RAM")
    if not (reset & 1) or not entry <= reset < FLASH + part_size:
        fail("reset vector outside the mcuboot partition")
    for i in range(2, 16):
        v = struct.unpack_from("<I", image, off + 4 * i)[0]
        if v and (not (v & 1) or not FLASH <= v < FLASH + part_size):
            fail("exception vector %d = 0x%08x" % (i, v))
    ok("MCUboot vector table")


def check_app(app, slot, slot_size, boot_part):
    magic, load, hdr_size, prot, img_size, flags = struct.unpack_from("<IIHHII", app, 0)
    ver = struct.unpack_from("<BBHI", app, 20)
    print(
        "app header magic 0x%08x load 0x%x hdr %d protected tlv %d image %d flags 0x%x version %s"
        % (magic, load, hdr_size, prot, img_size, flags, ver)
    )
    if magic != IMG_MAGIC:
        fail("app image magic")
        return
    if flags != 0 or load != 0:
        fail("app flags or load address not zero")
    if hdr_size & 0x3FF:
        fail("app header size 0x%x leaves the vector table unaligned" % hdr_size)
    body = hdr_size + img_size
    tlv_magic, tlv_len = struct.unpack_from("<HH", app, body + prot)
    if tlv_magic != TLV_INFO_MAGIC:
        fail("TLV info magic 0x%x" % tlv_magic)
    pos = body + prot + 4
    end = body + prot + tlv_len
    found = {}
    while pos < end:
        t, _, ln = struct.unpack_from("<BBH", app, pos)
        found[t] = app[pos + 4 : pos + 4 + ln]
        pos += 4 + ln
    if set(found) != {TLV_SHA256}:
        fail("unexpected TLV types %s" % sorted(hex(t) for t in found))
    digest = hashlib.sha256(app[: body + prot]).digest()
    if found.get(TLV_SHA256) != digest:
        fail("SHA256 TLV does not match the image")
    else:
        ok("app SHA256 TLV matches")
    if len(app) != end:
        fail("trailing bytes after the TLV area")
    if len(app) > slot_size - 2 * SECTOR:
        fail("app larger than the slot minus the trailer and the swap offset sector")
    sp, reset = struct.unpack_from("<2I", app, hdr_size)
    base = FLASH + slot + hdr_size
    print("app vector table at 0x%08x, SP 0x%08x, reset 0x%08x" % (base, sp, reset))
    if not RAM[0] <= sp <= RAM[1]:
        fail("app SP outside RAM")
    if not (reset & 1) or not base <= reset < FLASH + slot + slot_size:
        fail("app reset vector outside the slot")
    if slot < boot_part:
        fail("slot overlaps the mcuboot partition")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mcuboot")
    ap.add_argument("--part-size", type=lambda x: int(x, 0), default=0x20000)
    ap.add_argument("--app")
    ap.add_argument(
        "--embedded-in",
        help="an image that must contain the MCUboot image exactly once",
    )
    ap.add_argument("--slot", type=lambda x: int(x, 0), default=0x20000)
    ap.add_argument("--slot-size", type=lambda x: int(x, 0), default=0x1E8000)
    a = ap.parse_args()
    image = open(a.mcuboot, "rb").read()
    entry = check_ivt(image, a.part_size)
    check_vectors(image, entry, a.part_size)
    if a.app:
        check_app(open(a.app, "rb").read(), a.slot, a.slot_size, a.part_size)
    if a.embedded_in:
        count = open(a.embedded_in, "rb").read().count(image)
        if count != 1:
            fail("%s contains the MCUboot image %d times" % (a.embedded_in, count))
        else:
            ok("%s contains the MCUboot image once" % a.embedded_in)
    print("%d problem(s)" % len(errors))
    sys.exit(1 if errors else 0)


main()
