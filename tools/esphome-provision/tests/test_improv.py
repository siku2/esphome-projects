import pytest

from esphome_provision.common import ProvisionError
from esphome_provision.improv import (
    HEADER,
    Command,
    ImprovClient,
    PacketParser,
    PacketType,
    State,
    decode_rpc_result,
    encode_packet,
    encode_rpc,
)


def test_round_trip_with_log_noise() -> None:
    packet = encode_packet(PacketType.CURRENT_STATE, bytes([State.AUTHORIZED]))
    parser = PacketParser()
    stream = b"[I][wifi:1]: log IMPRO\r\n" + packet[:5]
    assert parser.feed(stream) == []
    found = parser.feed(packet[5:] + b"more log\r\n")
    assert [(p.type, p.data) for p in found] == [
        (PacketType.CURRENT_STATE, bytes([State.AUTHORIZED]))
    ]


def test_bad_checksum_is_dropped_and_parser_resyncs() -> None:
    good = encode_packet(PacketType.CURRENT_STATE, b"\x04")
    bad = good[:-1] + bytes([(good[-1] + 1) & 0xFF])
    found = PacketParser().feed(bad + good)
    assert len(found) == 1


def test_wifi_rpc_layout() -> None:
    packet = encode_rpc(Command.WIFI_SETTINGS, ["ab", "xyz"])
    assert packet.startswith(
        HEADER
        + bytes([1, PacketType.RPC_COMMAND, 9, 1, 7, 2])
        + b"ab"
        + bytes([3])
        + b"xyz"
    )


def test_rpc_result_decoding() -> None:
    command, strings = decode_rpc_result(bytes([1, 7, 4]) + b"http" + bytes([1]) + b"x")
    assert command == 1
    assert strings == ["http", "x"]


def test_rpc_result_truncated() -> None:
    with pytest.raises(ProvisionError):
        decode_rpc_result(bytes([1, 9, 3]) + b"ab")


class FakePort:
    def __init__(self, replies: list[bytes]) -> None:
        self.replies = replies
        self.written: list[bytes] = []

    def write(self, data: bytes, /) -> int:
        self.written.append(data)
        return len(data)

    def read(self, size: int = 1, /) -> bytes:
        del size
        return self.replies.pop(0) if self.replies else b""


def state(value: State) -> bytes:
    return encode_packet(PacketType.CURRENT_STATE, bytes([value]))


URL = b"http://192.168.1.50:80"
URL_RESULT = encode_packet(
    PacketType.RPC_RESULT, bytes([1, len(URL) + 1, len(URL)]) + URL
)
EMPTY_RESULT = encode_packet(PacketType.RPC_RESULT, bytes([1, 0]))
LOG_IP = b"\x1b[0;32m[I][wifi:1]:   IP Address: 10.0.0.7\x1b[0m\r\n"


@pytest.mark.parametrize(
    ("replies", "host"),
    [
        (
            [
                state(State.AUTHORIZED),
                state(State.PROVISIONING),
                state(State.PROVISIONED) + URL_RESULT,
            ],
            "192.168.1.50",
        ),
        (
            [
                state(State.AUTHORIZED),
                LOG_IP,
                state(State.PROVISIONED) + EMPTY_RESULT,
            ],
            "10.0.0.7",
        ),
    ],
    ids=["ip_in_url", "ip_in_log"],
)
def test_client_finds_the_ip(replies: list[bytes], host: str) -> None:
    client = ImprovClient(FakePort(replies))
    client.wait_authorized(5)
    assert client.send_wifi("net", "password1", 5).host() == host


def test_client_reports_error_state() -> None:
    port = FakePort(
        [
            encode_packet(PacketType.CURRENT_STATE, bytes([State.AUTHORIZED])),
            encode_packet(PacketType.ERROR_STATE, b"\x03"),
        ]
    )
    client = ImprovClient(port)
    client.wait_authorized(5)
    with pytest.raises(ProvisionError, match="unable to connect"):
        client.send_wifi("net", "password1", 5)
