"""Receive RGB pixel frames sent with the Distributed Display Protocol (DDP)."""

import struct
from dataclasses import dataclass

HEADER = struct.Struct(">BBBBIH")
FLAG_VERSION_MASK = 0xC0
FLAG_VERSION_1 = 0x40
FLAG_TIMECODE = 0x10
FLAG_PUSH = 0x01
TIMECODE_SIZE = 4


@dataclass
class Packet:
    offset: int
    data: bytes
    push: bool


def parse(datagram: bytes) -> Packet | None:
    """Return the packet, or None if it is not a DDP version 1 data packet."""
    if len(datagram) < HEADER.size:
        return None
    flags, _sequence, _type, _id, offset, length = HEADER.unpack_from(datagram)
    if flags & FLAG_VERSION_MASK != FLAG_VERSION_1:
        return None
    start = HEADER.size + (TIMECODE_SIZE if flags & FLAG_TIMECODE else 0)
    data = datagram[start : start + length]
    if len(data) != length:
        return None
    return Packet(offset, data, bool(flags & FLAG_PUSH))


class FrameBuffer:
    """Collects packets into one RGB buffer that grows to the highest offset seen."""

    def __init__(self) -> None:
        self.buffer = bytearray()

    def add(self, packet: Packet) -> bytes | None:
        """Store the packet. Returns a copy of the frame when the packet pushes it."""
        end = packet.offset + len(packet.data)
        if end > len(self.buffer):
            self.buffer.extend(bytes(end - len(self.buffer)))
        self.buffer[packet.offset : end] = packet.data
        return bytes(self.buffer) if packet.push else None
