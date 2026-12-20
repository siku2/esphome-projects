"""SMP version 1 over a serial line, for MCUboot serial recovery.

MCUboot recovery does not answer SMP version 2 requests, which smpmgr sends.
"""

import base64
import binascii
import hashlib
import struct
import time
from pathlib import Path
from typing import Any, Protocol, cast

import cbor2

LINE = 127
HEADER = 8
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


def decode_frame(data: bytes) -> tuple[int, dict[str, Any]] | None:
    """Return the sequence number and CBOR body once data holds a full frame."""
    try:
        raw = base64.b64decode(data + b"=" * (-len(data) % 4), validate=True)
    except binascii.Error as error:
        raise SmpError(f"The response is not valid base64: {error}") from error
    if len(raw) < 2:
        return None
    total = struct.unpack(">H", raw[:2])[0] + 2
    if len(raw) < total:
        return None
    packet = raw[2 : total - 2]
    if len(packet) < HEADER:
        raise SmpError("The response is shorter than an SMP header")
    if crc16(packet) != struct.unpack(">H", raw[total - 2 : total])[0]:
        raise SmpError("Bad CRC in the response")
    seq = packet[6]
    try:
        body = cbor2.loads(packet[HEADER:])
    except (cbor2.CBORDecodeError, ValueError) as error:
        raise SmpError(f"The response body is not valid CBOR: {error}") from error
    if not isinstance(body, dict):
        raise SmpError("The response body is not a map")
    return seq, cast(dict[str, Any], body)


class Smp:
    def __init__(self, port: Port) -> None:
        self.port = port
        self.seq = 0

    def request(
        self, op: int, group: int, cmd: int, body: Any, timeout: float = 5.0
    ) -> dict[str, Any]:
        seq = self.seq
        self.seq = (seq + 1) & 0xFF
        for line in encode_lines(encode_packet(op, group, seq, cmd, body)):
            self.port.write(line)
        rsp = self._response(seq, timeout)
        rc = rsp.get("rc", 0)
        if rc != 0:
            raise SmpError(f"The bootloader returned error {rc}: {rsp}")
        return rsp

    def _response(self, seq: int, timeout: float) -> dict[str, Any]:
        end = time.monotonic() + timeout
        data = b""
        buf = b""
        while time.monotonic() < end:
            buf += self.port.read(512)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.rstrip(b"\r")
                if line.startswith(FIRST_PREFIX):
                    data = line[2:]
                elif line.startswith(NEXT_PREFIX) and data:
                    data += line[2:]
                else:
                    continue
                frame = decode_frame(data)
                if frame is not None:
                    if frame[0] != seq:
                        raise SmpError(
                            f"The response has sequence number {frame[0]}, expected {seq}"
                        )
                    return frame[1]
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
            new_off = rsp.get("off")
            if not isinstance(new_off, int):
                raise SmpError(f"The upload response at {off} has no offset: {rsp}")
            if new_off <= off:
                raise SmpError(f"The upload did not advance past {off}")
            off = new_off
            print(f"\r{off}/{len(image)}", end="", flush=True)
        print()
