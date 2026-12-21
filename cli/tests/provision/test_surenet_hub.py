import argparse
import asyncio
from pathlib import Path
from types import SimpleNamespace
from typing import Any, cast

import pytest
from aioesphomeapi import BinarySensorInfo, BinarySensorState

from bean.provision import api, ha
from bean.provision.common import ProvisionError
from bean.provision.surenet_hub import commands
from bean.provision.surenet_hub.values import (
    provision_values,
    read_key_mask,
)

HUB = "0011223344556677"
FLAP = "8899AABBCCDDEEFF"
MASK = bytes(range(16))


def mask_file(tmp_path: Path, content: bytes) -> Path:
    path = tmp_path / "mask"
    path.write_bytes(content)
    return path


def values(tmp_path: Path, **changes: Any) -> dict[str, Any]:
    given: dict[str, Any] = {
        "hub_eui": HUB,
        "pan_id": "0x1234",
        "key_mask_file": mask_file(tmp_path, MASK),
        "flap_eui": FLAP,
        "hub_counter": 7,
    }
    return dict(provision_values(**{**given, **changes}))


def test_values_sent_to_the_action(tmp_path: Path) -> None:
    assert values(tmp_path) == {
        "hub_eui": HUB,
        "pan_id": 0x1234,
        "key_mask": MASK.hex(),
        "flap_eui": FLAP.lower(),
        "hub_counter": 7,
    }


@pytest.mark.parametrize("pan_id", ["0", "0xfffe", "65534"])
def test_pan_id_range_accepted(tmp_path: Path, pan_id: str) -> None:
    assert values(tmp_path, pan_id=pan_id)["pan_id"] in (0, 0xFFFE)


@pytest.mark.parametrize("pan_id", ["0xffff", "-1", "abc", ""])
def test_pan_id_refused(tmp_path: Path, pan_id: str) -> None:
    with pytest.raises(ProvisionError, match="--pan-id"):
        values(tmp_path, pan_id=pan_id)


@pytest.mark.parametrize("eui", ["", "0011", HUB + "00", "00112233445566zz"])
def test_eui_refused(tmp_path: Path, eui: str) -> None:
    with pytest.raises(ProvisionError, match="--hub-eui"):
        values(tmp_path, hub_eui=eui)
    with pytest.raises(ProvisionError, match="--flap-eui"):
        values(tmp_path, flap_eui=eui)


@pytest.mark.parametrize("counter", [-1, 2**16])
def test_counter_refused(tmp_path: Path, counter: int) -> None:
    with pytest.raises(ProvisionError, match="--hub-counter"):
        values(tmp_path, hub_counter=counter)


def test_key_mask_as_hex_text(tmp_path: Path) -> None:
    path = mask_file(tmp_path, MASK.hex().upper().encode() + b"\n")
    assert read_key_mask(path) == MASK.hex()


@pytest.mark.parametrize(
    "content",
    [
        b"",
        MASK[:15],
        MASK + b"\x00",
        b"zz" * 16,
        b"secretmask!",
        b"0123456789abcdef" * 3,
    ],
)
def test_key_mask_refused_without_leaking_it(tmp_path: Path, content: bytes) -> None:
    with pytest.raises(ProvisionError) as error:
        read_key_mask(mask_file(tmp_path, content))
    message = str(error.value)
    assert repr(content) not in message
    if content:
        assert content.hex() not in message.lower()
        assert content.decode(errors="ignore") not in message


def test_key_mask_file_missing(tmp_path: Path) -> None:
    with pytest.raises(ProvisionError, match="Cannot read"):
        read_key_mask(tmp_path / "none")


def make_state(value: bool) -> BinarySensorState:
    state: Any = BinarySensorState
    return cast(BinarySensorState, state(key=1, state=value))


class FakeSession:
    def __init__(self, entities: list[Any], state: bool) -> None:
        self.entity_list = entities
        self.states: dict[int, Any] = {}
        self.state = state

    async def entities(self) -> tuple[list[Any], list[Any]]:
        return self.entity_list, []

    def subscribe(self, *, dump_config: bool) -> None:
        del dump_config
        self.states[1] = make_state(self.state)

    async def wait_until(self, condition: Any, timeout: float, what: str) -> None:
        del timeout, what
        assert condition()

    async def close(self) -> None:
        pass


def sensor(name: str, object_id: str, key: int = 1) -> BinarySensorInfo:
    info: Any = BinarySensorInfo
    return cast(BinarySensorInfo, info(key=key, name=name, object_id=object_id))


@pytest.mark.parametrize("state", [True, False])
def test_read_provisioned(state: bool) -> None:
    session = FakeSession([sensor("Provisioned", "provisioned")], state)

    async def factory(timeout: float | None = None) -> Any:
        del timeout
        return session

    assert asyncio.run(commands.read_provisioned(factory)) is state


def test_sensor_found_by_object_id_and_missing_sensor() -> None:
    assert commands.find_sensor([sensor("Eingerichtet", "provisioned")]).key == 1
    with pytest.raises(ProvisionError, match="found 0"):
        commands.find_sensor([sensor("Other", "other")])


def fake_device(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    provisioned: bool,
) -> tuple[argparse.Namespace, list[tuple[str, dict[str, Any]]]]:
    calls: list[tuple[str, dict[str, Any]]] = []

    async def run_action(
        factory: Any, action: str, values: Any, *, log_tag: str | None = None
    ) -> None:
        del factory, log_tag
        calls.append((action, dict(values)))

    async def read(factory: Any) -> bool:
        del factory
        return provisioned

    monkeypatch.setattr(api, "run_action", run_action)
    monkeypatch.setattr(commands, "read_provisioned", read)
    monkeypatch.setattr(
        ha,
        "resolve_credentials",
        lambda *a, **k: SimpleNamespace(source="test", key="key", host="10.0.0.9"),
    )
    args = argparse.Namespace(
        device="hub",
        host=None,
        api_key=None,
        ha_url=None,
        hub_eui=HUB,
        pan_id="4660",
        key_mask_file=mask_file(tmp_path, MASK),
        flap_eui=FLAP,
        hub_counter=3,
    )
    return args, calls


def run_provision(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    provisioned: bool,
) -> list[tuple[str, dict[str, Any]]]:
    args, calls = fake_device(monkeypatch, tmp_path, provisioned)
    commands.cmd_provision(args)
    assert MASK.hex() not in capsys.readouterr().out
    return calls


def run_clear(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    provisioned: bool,
) -> list[tuple[str, dict[str, Any]]]:
    args, calls = fake_device(monkeypatch, tmp_path, provisioned)
    commands.cmd_clear(args)
    capsys.readouterr()
    return calls


def test_provision_command_sends_the_values(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    calls = run_provision(monkeypatch, tmp_path, capsys, True)
    assert calls == [
        (
            "provision",
            {
                "hub_eui": HUB,
                "pan_id": 4660,
                "key_mask": MASK.hex(),
                "flap_eui": FLAP.lower(),
                "hub_counter": 3,
            },
        )
    ]


def test_provision_command_fails_when_not_provisioned(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    with pytest.raises(ProvisionError, match="not provisioned"):
        run_provision(monkeypatch, tmp_path, capsys, False)


def test_clear_command_fails_when_still_provisioned(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    with pytest.raises(ProvisionError, match="still reports"):
        run_clear(monkeypatch, tmp_path, capsys, True)


def test_clear_command_succeeds_when_cleared(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    assert run_clear(monkeypatch, tmp_path, capsys, False) == [
        ("clear_provisioning", {})
    ]
