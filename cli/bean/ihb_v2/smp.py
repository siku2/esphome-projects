"""SMP version 1 over a serial line, for MCUboot serial recovery.

MCUboot recovery does not answer SMP version 2 requests, which smpmgr sends.
"""

import base64
import hashlib
import struct
import time
from pathlib import Path
from typing import Any, Protocol

import cbor2

LINE = 127
CHUNK = 512
FIRST_PREFIX = b"\x06\x09"
NEXT_PREFIX = b"\x04\x14"

OP_READ = 0
OP_WRITE = 2
GROUP_OS = 0
GROUP_IMAGE = 1
CMD_ECHO = 0
CMD_RESET = 5
CMD_IMAGE_STATE = 0
CMD_IMAGE_UPLOAD = 1


class SmpError(Exception):
    pass


class Port(Protocol):
    def write(self, data: bytes, /) -> Any: ...
    def read(self, size: int, /) -> bytes: ...


def crc16(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = (
                ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
            )
    return crc


def encode_packet(op: int, group: int, seq: int, cmd: int, body: Any) -> bytes:
    payload = cbor2.dumps(body)
    return struct.pack(">BBHHBB", op, 0, len(payload), group, seq, cmd) + payload


def encode_lines(packet: bytes) -> list[bytes]:
    """Wrap a packet in the length and CRC framing and split it into serial lines."""
    frame = base64.b64encode(
        struct.pack(">H", len(packet) + 2) + packet + struct.pack(">H", crc16(packet))
    )
    lines: list[bytes] = []
    prefix = FIRST_PREFIX
    while frame:
        room = LINE - len(prefix) - 1
        lines.append(prefix + frame[:room] + b"\n")
        frame = frame[room:]
        prefix = NEXT_PREFIX
    return lines


def decode_frame(data: bytes) -> Any | None:
    """Return the CBOR body once data holds a complete frame, otherwise None."""
    raw = base64.b64decode(data + b"=" * (-len(data) % 4))
    if len(raw) < 2 or len(raw) < struct.unpack(">H", raw[:2])[0] + 2:
        return None
    packet = raw[2:-2]
    if crc16(packet) != struct.unpack(">H", raw[-2:])[0]:
        raise SmpError("Bad CRC in the response")
    return cbor2.loads(packet[8:])


class Smp:
    def __init__(self, port: Port) -> None:
        self.port = port
        self.seq = 0

    def request(
        self, op: int, group: int, cmd: int, body: Any, timeout: float = 5.0
    ) -> dict[str, Any]:
        for line in encode_lines(encode_packet(op, group, self.seq, cmd, body)):
            self.port.write(line)
        self.seq = (self.seq + 1) & 0xFF
        return self._response(timeout)

    def _response(self, timeout: float) -> dict[str, Any]:
        end = time.monotonic() + timeout
        data = b""
        buf = b""
        while time.monotonic() < end:
            buf += self.port.read(512)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                start = max(line.rfind(FIRST_PREFIX), line.rfind(NEXT_PREFIX))
                if start < 0:
                    continue
                data += line[start + 2 :]
                body = decode_frame(data)
                if body is not None:
                    return dict(body)
        raise SmpError("No response from the bootloader")

    def echo(self, text: str) -> dict[str, Any]:
        return self.request(OP_WRITE, GROUP_OS, CMD_ECHO, {"d": text})

    def list_images(self) -> dict[str, Any]:
        return self.request(OP_READ, GROUP_IMAGE, CMD_IMAGE_STATE, {})

    def reset(self) -> dict[str, Any]:
        return self.request(OP_WRITE, GROUP_OS, CMD_RESET, {})

    def upload(self, path: Path) -> None:
        image = path.read_bytes()
        sha = hashlib.sha256(image).digest()
        off = 0
        while off < len(image):
            body: dict[str, Any] = {"off": off, "data": image[off : off + CHUNK]}
            if off == 0:
                body.update({"len": len(image), "sha": sha, "image": 0})
            rsp = self.request(
                OP_WRITE, GROUP_IMAGE, CMD_IMAGE_UPLOAD, body, timeout=20.0
            )
            if rsp.get("rc", 0) != 0:
                raise SmpError(f"Upload failed at {off}: {rsp}")
            off = rsp["off"]
            print(f"\r{off}/{len(image)}", end="", flush=True)
        print()
