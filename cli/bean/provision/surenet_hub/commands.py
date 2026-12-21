"""The SureNet hub subcommands that talk to a device over the API."""

import argparse
import asyncio
from pathlib import Path

import yaml
from aioesphomeapi import BinarySensorInfo, BinarySensorState, EntityInfo
from aioesphomeapi.client import ExecuteServiceDataType

from bean.provision import api, ha
from bean.provision.api import Session, SessionFactory
from bean.provision.backup import repo_root
from bean.provision.common import KEY_ENV, ProvisionError
from bean.provision.surenet_hub.values import provision_values

PROJECT_NAME = "siku2.surenet-hub"
LOG_TAG = "surenet_hub"
SENSOR_ID = "provisioned"


def sensor_names() -> set[str]:
    names: set[str] = set()
    try:
        root = repo_root()
    except ProvisionError:
        return names
    for language in ("de", "en"):
        path = root / f"projects/surenet-hub/translations/{language}.yaml"
        try:
            data = yaml.safe_load(path.read_text())
        except OSError:
            continue
        if isinstance(data, dict) and isinstance(data.get(SENSOR_ID), str):
            names.add(data[SENSOR_ID])
    return names


def find_sensor(session_entities: list[EntityInfo]) -> BinarySensorInfo:
    names = {name.lower() for name in sensor_names()}
    found = [
        e
        for e in session_entities
        if isinstance(e, BinarySensorInfo)
        and (
            e.name.lower() in names
            or SENSOR_ID in e.name.lower()
            or SENSOR_ID in e.object_id.lower()
        )
    ]
    if len(found) != 1:
        raise ProvisionError(
            f"Expected one binary sensor for {SENSOR_ID}, found {len(found)}"
        )
    return found[0]


async def read_provisioned(factory: SessionFactory) -> bool:
    async def check(session: Session) -> bool:
        entities, _ = await session.entities()
        key = find_sensor(entities).key
        session.subscribe(dump_config=False)
        await session.wait_until(
            lambda: isinstance(session.states.get(key), BinarySensorState),
            30,
            "the provisioned state",
        )
        state = session.states[key]
        assert isinstance(state, BinarySensorState)
        return state.state is True

    return await api.with_session(factory, check, 150)


def resolve(args: argparse.Namespace) -> tuple[str, str]:
    credentials = ha.resolve_credentials(
        args.api_key, ha.ha_url(args.ha_url), host=args.host, name=args.device
    )
    if not credentials:
        raise ProvisionError(
            f"No API key, pass --api-key, set {KEY_ENV} or give --ha-url"
        )
    print(f"API key from {credentials.source}")
    host = args.host or credentials.host
    if not host:
        raise ProvisionError("No address for the device, pass --host")
    return host, credentials.key


async def run(host: str, key: str, action: str, values: ExecuteServiceDataType) -> bool:
    api.quiet_api_logging()
    factory = api.session_factory(
        host, key, mac=None, project_name=PROJECT_NAME, default_timeout=30
    )
    await api.run_action(factory, action, values, log_tag=LOG_TAG)
    print("The device restarted.")
    return await read_provisioned(factory)


def report(provisioned: bool) -> None:
    print(f"Provisioned: {'yes' if provisioned else 'no'}")


def cmd_provision(args: argparse.Namespace) -> None:
    values = provision_values(
        args.hub_eui, args.pan_id, args.key_mask_file, args.flap_eui, args.hub_counter
    )
    host, key = resolve(args)
    provisioned = asyncio.run(run(host, key, "provision", values))
    report(provisioned)
    if not provisioned:
        raise ProvisionError("The device reports that it is not provisioned")


def cmd_clear(args: argparse.Namespace) -> None:
    host, key = resolve(args)
    provisioned = asyncio.run(run(host, key, "clear_provisioning", {}))
    report(provisioned)
    if provisioned:
        raise ProvisionError("The device still reports that it is provisioned")


def add_command(
    subparsers: "argparse._SubParsersAction[argparse.ArgumentParser]",
) -> None:
    group = subparsers.add_parser(
        "surenet-hub",
        help="SureNet hub commands that use the API of an installed device",
        description="The API key comes from --api-key, from ESPHOME_API_KEY or from Home Assistant (--ha-url or BEAN_HA_URL). Home Assistant also gives the address of the device.",
    )
    commands = group.add_subparsers(dest="surenet_hub_command", required=True)

    def add(name: str, help_text: str) -> argparse.ArgumentParser:
        sub = commands.add_parser(name, help=help_text)
        _ = sub.add_argument("device", help="Device name in Home Assistant")
        _ = sub.add_argument("--host", help="Address of the device")
        _ = sub.add_argument("--api-key", help=f"Defaults to {KEY_ENV}")
        ha.add_argument(sub)
        return sub

    provision = add("provision", "Store the hub and flap identity on the device")
    _ = provision.add_argument(
        "--hub-eui", required=True, help="16 hex digits, most significant byte first"
    )
    _ = provision.add_argument(
        "--pan-id", required=True, help="0 to 0xfffe, decimal or 0x hex"
    )
    _ = provision.add_argument(
        "--key-mask-file",
        required=True,
        type=Path,
        help="File with 16 raw bytes or 32 hex digits",
    )
    _ = provision.add_argument(
        "--flap-eui", required=True, help="16 hex digits, most significant byte first"
    )
    _ = provision.add_argument("--hub-counter", required=True, type=int)
    provision.set_defaults(handler=cmd_provision)
    clear = add("clear", "Erase the stored identity from the device")
    clear.set_defaults(handler=cmd_clear)
