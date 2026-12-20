import base64
import struct
from pathlib import Path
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


def frame(packet: bytes) -> bytes:
    return b"".join(smp.encode_lines(packet))


def packet_for(
    body: Any, seq: int = 0, op: int = 3, group: int = 0, cmd: int = 0
) -> bytes:
    return smp.encode_packet(op, group, seq, cmd, body)


def test_frame_round_trip() -> None:
    data = b"".join(line[2:-1] for line in smp.encode_lines(packet_for({"r": "ok"}, 5)))
    assert smp.decode_frame(data) == (5, {"r": "ok"})


def test_partial_frame_is_not_decoded() -> None:
    data = b"".join(line[2:-1] for line in smp.encode_lines(packet_for({"r": "ok"})))
    assert smp.decode_frame(data[:8]) is None


def test_bad_crc_is_rejected() -> None:
    packet = packet_for({})
    raw = struct.pack(">H", len(packet) + 2) + packet + b"\x00\x00"
    with pytest.raises(smp.SmpError, match="CRC"):
        smp.decode_frame(base64.b64encode(raw))


def test_invalid_base64_is_rejected() -> None:
    with pytest.raises(smp.SmpError, match="base64"):
        smp.decode_frame(b"!!!!")


def test_malformed_cbor_is_rejected() -> None:
    packet = struct.pack(">BBHHBB", 3, 0, 2, 0, 0, 0) + b"\xa1\x61"
    raw = (
        struct.pack(">H", len(packet) + 2)
        + packet
        + struct.pack(">H", smp.crc16(packet))
    )
    with pytest.raises(smp.SmpError, match="CBOR"):
        smp.decode_frame(base64.b64encode(raw))


def test_non_map_body_is_rejected() -> None:
    with pytest.raises(smp.SmpError, match="map"):
        smp.decode_frame(base64.b64encode(framed_raw(packet_for([1, 2]))))


def test_short_packet_is_rejected() -> None:
    with pytest.raises(smp.SmpError, match="header"):
        smp.decode_frame(base64.b64encode(framed_raw(b"abc")))


def framed_raw(packet: bytes) -> bytes:
    return (
        struct.pack(">H", len(packet) + 2)
        + packet
        + struct.pack(">H", smp.crc16(packet))
    )


class FakePort:
    """Returns one scripted chunk per read and records every write."""

    def __init__(self, *replies: bytes) -> None:
        self.written: list[bytes] = []
        self.replies = list(replies)

    def write(self, data: bytes, /) -> None:
        self.written.append(data)

    def read(self, size: int, /) -> bytes:
        return self.replies.pop(0) if self.replies else b""

    def requests(self) -> list[tuple[bytes, Any]]:
        """Return the header and CBOR body of every request that was written."""
        out: list[tuple[bytes, Any]] = []
        current = b""
        for line in self.written:
            if line.startswith(smp.FIRST_PREFIX) and current:
                out.append(unframe(current))
                current = b""
            current += line[2:-1]
        if current:
            out.append(unframe(current))
        return out


def unframe(data: bytes) -> tuple[bytes, Any]:
    packet = base64.b64decode(data)[2:-2]
    return packet[:8], cbor2.loads(packet[8:])


def reply(body: Any, seq: int = 0) -> bytes:
    return frame(packet_for(body, seq))


def test_echo_sends_a_frame_and_returns_the_reply() -> None:
    port = FakePort(reply({"r": "ping"}))
    assert smp.Smp(port).echo("ping") == {"r": "ping"}
    assert port.written[0].startswith(smp.FIRST_PREFIX)


def test_reply_split_over_several_reads() -> None:
    data = reply({"r": "x" * 300})
    first, second = data[:100], data[100:]
    assert smp.Smp(FakePort(first, second)).echo("x") == {"r": "x" * 300}


def test_log_noise_is_ignored() -> None:
    noise = b"boot \x06\x09 noise\r\n\x04\x14 more\n"
    port = FakePort(noise + reply({"r": "ok"}))
    assert smp.Smp(port).echo("x") == {"r": "ok"}


def test_noise_before_the_frame_on_the_same_chunk_is_skipped() -> None:
    port = FakePort(b"log line\n" + reply({"r": "ok"}))
    assert smp.Smp(port).echo("x") == {"r": "ok"}


def test_wrong_sequence_number_is_rejected() -> None:
    with pytest.raises(smp.SmpError, match="sequence"):
        smp.Smp(FakePort(reply({"r": "ok"}, seq=9))).echo("x")


def test_sequence_number_advances_per_request() -> None:
    port = FakePort(reply({}, 0), reply({}, 1))
    client = smp.Smp(port)
    client.echo("a")
    client.echo("b")
    assert [header[6] for header, _ in port.requests()] == [0, 1]


def test_no_response_times_out() -> None:
    with pytest.raises(smp.SmpError, match="No response"):
        smp.Smp(FakePort()).request(0, 0, 0, {}, timeout=0.01)


def test_error_rc_is_raised_for_any_request() -> None:
    with pytest.raises(smp.SmpError, match="error 8"):
        smp.Smp(FakePort(reply({"rc": 8}))).reset()


def test_reset_sends_a_write_to_the_os_group() -> None:
    port = FakePort(reply({}))
    assert smp.Smp(port).reset() == {}
    header, body = port.requests()[0]
    assert (header[0], header[5], header[7], body) == (
        smp.OP_WRITE,
        smp.GROUP_OS,
        smp.CMD_RESET,
        {},
    )


def test_list_images_sends_a_read_to_the_image_group() -> None:
    images = {"images": [{"slot": 0}]}
    port = FakePort(reply(images))
    assert smp.Smp(port).list_images() == images
    header, _ = port.requests()[0]
    assert (header[0], header[5], header[7]) == (
        smp.OP_READ,
        smp.GROUP_IMAGE,
        smp.CMD_IMAGE_STATE,
    )


def make_image(tmp_path: Path, size: int) -> Path:
    path = tmp_path / "app.bin"
    path.write_bytes(bytes(i % 251 for i in range(size)))
    return path


def test_upload_sends_every_chunk_and_follows_the_offset(tmp_path: Path) -> None:
    path = make_image(tmp_path, 1200)
    port = FakePort(
        reply({"off": 512}, 0), reply({"off": 1024}, 1), reply({"off": 1200}, 2)
    )
    smp.Smp(port).upload(path)
    bodies = [body for _, body in port.requests()]
    assert [b["off"] for b in bodies] == [0, 512, 1024]
    assert [len(b["data"]) for b in bodies] == [512, 512, 176]
    assert bodies[0]["len"] == 1200
    assert len(bodies[0]["sha"]) == 32
    assert "len" not in bodies[1]
    assert b"".join(b["data"] for b in bodies) == path.read_bytes()


def test_upload_resumes_at_the_offset_the_device_asks_for(tmp_path: Path) -> None:
    port = FakePort(reply({"off": 600}, 0), reply({"off": 700}, 1))
    smp.Smp(port).upload(make_image(tmp_path, 700))
    assert [body["off"] for _, body in port.requests()] == [0, 600]


def test_upload_stops_on_an_error_rc(tmp_path: Path) -> None:
    port = FakePort(reply({"rc": 3}))
    with pytest.raises(smp.SmpError, match="error 3"):
        smp.Smp(port).upload(make_image(tmp_path, 100))


def test_upload_without_an_offset_fails_clearly(tmp_path: Path) -> None:
    with pytest.raises(smp.SmpError, match="no offset"):
        smp.Smp(FakePort(reply({}))).upload(make_image(tmp_path, 100))


def test_upload_that_does_not_advance_fails(tmp_path: Path) -> None:
    with pytest.raises(smp.SmpError, match="advance"):
        smp.Smp(FakePort(reply({"off": 0}))).upload(make_image(tmp_path, 100))


def test_upload_of_an_empty_file_sends_nothing(tmp_path: Path) -> None:
    port = FakePort()
    smp.Smp(port).upload(make_image(tmp_path, 0))
    assert port.written == []


def test_recover_options() -> None:
    args = cli.build_parser().parse_args(
        ["ihb-v2", "recover", "echo", "hi", "--port", "p"]
    )
    assert (args.action, args.argument, args.port) == ("echo", "hi", "p")
