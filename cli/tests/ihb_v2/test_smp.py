import base64
import struct
from typing import Any

import cbor2
import pytest

from bean import cli
from bean.ihb_v2 import smp


def test_crc16_check_value() -> None:
    assert smp.crc16(b"123456789") == 0x31C3


def test_packet_header() -> None:
    packet = smp.encode_packet(smp.OP_WRITE, smp.GROUP_OS, 7, smp.CMD_ECHO, {"d": "hi"})
    op, flags, length, group, seq, cmd = struct.unpack(">BBHHBB", packet[:8])
    assert (op, flags, group, seq, cmd) == (2, 0, 0, 7, 0)
    assert cbor2.loads(packet[8:]) == {"d": "hi"}
    assert length == len(packet) - 8


def test_lines_are_short_and_prefixed() -> None:
    packet = smp.encode_packet(2, 1, 0, 1, {"data": b"x" * 400})
    lines = smp.encode_lines(packet)
    assert len(lines) > 1
    assert lines[0].startswith(smp.FIRST_PREFIX)
    assert all(line.startswith(smp.NEXT_PREFIX) for line in lines[1:])
    assert all(len(line) <= smp.LINE + 1 and line.endswith(b"\n") for line in lines)


def test_frame_round_trip() -> None:
    packet = smp.encode_packet(3, 0, 0, 0, {"r": "ok"})
    data = b"".join(line[2:-1] for line in smp.encode_lines(packet))
    assert smp.decode_frame(data) == {"r": "ok"}


def test_partial_frame_is_not_decoded() -> None:
    data = b"".join(
        line[2:-1]
        for line in smp.encode_lines(smp.encode_packet(3, 0, 0, 0, {"r": "ok"}))
    )
    assert smp.decode_frame(data[:8]) is None


def test_bad_crc_is_rejected() -> None:
    packet = smp.encode_packet(3, 0, 0, 0, {})
    raw = struct.pack(">H", len(packet) + 2) + packet + b"\x00\x00"
    with pytest.raises(smp.SmpError):
        smp.decode_frame(base64.b64encode(raw))


class FakePort:
    def __init__(self, reply: dict[str, Any]) -> None:
        self.written: list[bytes] = []
        self.pending = b"".join(smp.encode_lines(smp.encode_packet(3, 0, 0, 0, reply)))

    def write(self, data: bytes, /) -> None:
        self.written.append(data)

    def read(self, size: int, /) -> bytes:
        data, self.pending = self.pending, b""
        return data


def test_echo_sends_a_frame_and_returns_the_reply() -> None:
    port = FakePort({"r": "ping"})
    assert smp.Smp(port).echo("ping") == {"r": "ping"}
    assert port.written[0].startswith(smp.FIRST_PREFIX)


def test_recover_options() -> None:
    args = cli.build_parser().parse_args(
        ["ihb-v2", "recover", "echo", "hi", "--port", "p"]
    )
    assert (args.action, args.argument, args.port) == ("echo", "hi", "p")
