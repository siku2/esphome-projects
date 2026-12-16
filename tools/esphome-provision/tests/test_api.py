import asyncio

import pytest
from aioesphomeapi import InvalidEncryptionKeyAPIError
from aioesphomeapi.core import APIConnectionError

from esphome_provision import api
from esphome_provision.common import ProvisionError


@pytest.mark.parametrize(
    ("key", "expected"),
    [
        (api.ZERO_PSK, ["Home Assistant", "--api-key", "install"]),
        ("abc", ["rejects the API key"]),
    ],
)
def test_invalid_key_message(key: str, expected: list[str]) -> None:
    message = api.invalid_key_message("10.0.0.1", key)
    for text in expected:
        assert text in message


class RejectingClient:
    def __init__(self, *args: object, **kwargs: object) -> None:
        del args, kwargs

    async def connect(self, **kwargs: object) -> None:
        del kwargs
        raise InvalidEncryptionKeyAPIError("bad key")


@pytest.fixture(autouse=True)
def no_sleep(monkeypatch: pytest.MonkeyPatch) -> None:
    async def sleep(delay: float) -> None:
        del delay

    monkeypatch.setattr(asyncio, "sleep", sleep)


def test_invalid_key_becomes_a_provision_error(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(api, "APIClient", RejectingClient)
    session = api.Session("10.0.0.1", api.ZERO_PSK)
    with pytest.raises(ProvisionError, match="Home Assistant"):
        asyncio.run(session.connect(5))


def test_retry_reconnects_once_after_a_drop() -> None:
    calls: list[int] = []

    async def operation() -> str:
        calls.append(1)
        if len(calls) == 1:
            raise APIConnectionError("Connection closed")
        return "ok"

    assert asyncio.run(api.retry_dropped(operation)) == "ok"
    assert len(calls) == 2


def test_retry_reports_the_key_error_of_the_reconnect() -> None:
    calls: list[int] = []

    async def operation() -> None:
        calls.append(1)
        if len(calls) == 1:
            raise api.ConnectionDropped("dropped")
        raise ProvisionError(api.invalid_key_message("10.0.0.1", api.ZERO_PSK))

    with pytest.raises(ProvisionError, match="Home Assistant"):
        asyncio.run(api.retry_dropped(operation))


def test_retry_gives_up_after_two_drops() -> None:

    async def operation() -> None:
        raise api.ConnectionDropped("dropped")

    with pytest.raises(ProvisionError, match="twice"):
        asyncio.run(api.retry_dropped(operation))


def test_format_mac() -> None:
    assert api.format_mac("F0F5BD44B1F8") == "f0:f5:bd:44:b1:f8"
    assert api.format_mac("f0:f5:bd:44:b1:f8") == "f0:f5:bd:44:b1:f8"
