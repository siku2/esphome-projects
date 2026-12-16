"""Parse ESP-IDF partition tables."""

import hashlib
import struct
from dataclasses import dataclass

from esphome_provision.common import ProvisionError

ENTRY_SIZE = 32


@dataclass(frozen=True)
class Partition:
    name: str
    type: int
    subtype: int
    offset: int
    size: int


def parse_partition_table(image: bytes, offset: int) -> list[Partition]:
    """Parse the partition table at offset. Raise ProvisionError if it is not valid."""
    table = image[offset : offset + 0x1000]
    if len(table) < 0x1000:
        raise ProvisionError(
            f"The image ends before the partition table at {offset:#x}"
        )
    partitions: list[Partition] = []
    for position in range(0, len(table), ENTRY_SIZE):
        entry = table[position : position + ENTRY_SIZE]
        if entry == b"\xff" * ENTRY_SIZE:
            break
        if entry[:2] == b"\xeb\xeb":
            if entry[16:] != hashlib.md5(table[:position]).digest():
                raise ProvisionError(
                    f"The partition table checksum at {offset:#x} is wrong"
                )
            return partitions
        if entry[:2] != b"\xaa\x50":
            raise ProvisionError(f"No partition table at {offset:#x}")
        ptype, subtype, start, size, raw_name, _ = struct.unpack("<BBII16sI", entry[2:])
        name = raw_name.split(b"\x00", 1)[0].decode("ascii", errors="replace")
        partitions.append(Partition(name, ptype, subtype, start, size))
    raise ProvisionError(f"The partition table at {offset:#x} has no checksum entry")
