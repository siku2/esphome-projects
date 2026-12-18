"""The API steps that provision a ZeroMOUSE device."""

import argparse
import asyncio
import re
from dataclasses import dataclass

from aioesphomeapi import (
    BinarySensorInfo,
    BinarySensorState,
    SwitchInfo,
    TextInfo,
)
from aioesphomeapi.client import ExecuteServiceDataType

from esphome_provision import api
from esphome_provision.api import Session, SessionFactory
from esphome_provision.common import ProvisionError
from esphome_provision.profiles.zeromouse.names import entity_names
from esphome_provision.profiles.zeromouse.nvs import StockIdentity
from esphome_provision.profiles.zeromouse.settings import (
    StockSetting,
    apply_stock_settings,
)

PROJECT_NAME = "siku2.zeromouse"
LOG_TAG = "zeromouse_provisioning"
CLOUD_CONNECTED_LINE = re.compile(r"\[aws_iot[^\]]*\]:\s*Connected\b")
# Time for the shadow delta to arrive after the cloud connects.
OBSERVE_SETTLE_S = 15
OBSERVE_SWITCHES = (
    ("accept_cloud_settings", "accepting cloud settings"),
    ("block_enabled", "blocking"),
)


@dataclass(frozen=True)
class Context:
    identity: StockIdentity
    s3: ExecuteServiceDataType | None
    settings: list[StockSetting]


def cloud_values(
    identity: StockIdentity, *, keep_counters: bool = False
) -> ExecuteServiceDataType:
    return {
        "thing_name": identity.thing_name,
        "certificate": identity.certificate,
        "private_key": identity.private_key,
        "owner_id": identity.owner_id,
        "identity_id": identity.identity_id,
        "event_count": -1 if keep_counters else identity.event_count,
        "boot_count": -1 if keep_counters else identity.boot_count,
    }


def s3_values(secrets: dict[str, str], device: str) -> ExecuteServiceDataType | None:
    key_id, secret = f"{device}_s3_access_key_id", f"{device}_s3_secret_access_key"
    if key_id in secrets and secret in secrets:
        return {"access_key_id": secrets[key_id], "secret_access_key": secrets[secret]}
    return None


def dump_value(session: Session, label: str) -> str | None:
    pattern = re.compile(re.escape(label) + r":\s*(YES|NO)\b")
    for line in reversed(session.lines):
        match = pattern.search(line)
        if match:
            return match.group(1)
    return None


def cloud_connected_logged(session: Session) -> bool:
    return any(CLOUD_CONNECTED_LINE.search(line) for line in session.lines)


async def wait_dump_flags(session: Session, labels: tuple[str, ...]) -> None:
    session.subscribe(dump_config=True)
    for label in labels:
        await session.wait_until(
            lambda label=label: dump_value(session, label) is not None, 30, label
        )
        if dump_value(session, label) != "YES":
            raise ProvisionError(f"The device reports {label}: NO after provisioning")


async def wait_cloud_connected(
    session: Session, sensor_key: int, timeout: float
) -> None:
    def is_connected() -> bool:
        state = session.states.get(sensor_key)
        return cloud_connected_logged(session) or (
            isinstance(state, BinarySensorState) and state.state is True
        )

    await session.wait_until(is_connected, timeout, "the AWS IoT connection")


async def wait_ready(
    factory: SessionFactory, *, s3: bool, timeout: float = 150
) -> None:
    """Reconnect after a restart and check the provisioning state from dump_config."""
    labels = ("Cloud credentials", "S3 credentials") if s3 else ("Cloud credentials",)

    async def check(session: Session) -> None:
        entities, _ = await session.entities()
        sensor_key = api.find_entity(
            entities,
            BinarySensorInfo,
            entity_names("cloud_connected"),
            "binary sensor",
        ).key
        await wait_dump_flags(session, labels)
        await wait_cloud_connected(session, sensor_key, timeout)

    await api.with_session(factory, check, timeout)


async def run_action_and_wait(
    factory: SessionFactory, action: str, values: ExecuteServiceDataType, *, s3: bool
) -> None:
    await api.run_action(factory, action, values, log_tag=LOG_TAG)
    print("  device restarting")
    await wait_ready(factory, s3=s3)


async def turn_observe_switches_off(factory: SessionFactory) -> None:
    # The cloud shadow would turn blocking back on unless its settings are ignored.
    for key, label in OBSERVE_SWITCHES:
        names = entity_names(key)
        print(f"Turning {label} off")
        await api.set_entity(factory, SwitchInfo, names, False)
        if await api.read_entity(factory, SwitchInfo, names):
            raise ProvisionError(f"The {key} switch is still on")
        print(f"  {label} is off")


async def check_observe_switches_stay_off(factory: SessionFactory) -> None:
    await asyncio.sleep(OBSERVE_SETTLE_S)
    for key, _ in OBSERVE_SWITCHES:
        if await api.read_entity(factory, SwitchInfo, entity_names(key)):
            raise ProvisionError(
                f"The {key} switch turned on again after the cloud connected"
            )
    print(
        "Blocking and accepting cloud settings are still off after the cloud connected"
    )


async def provision(
    factory: SessionFactory, context: Context, args: argparse.Namespace
) -> None:
    if args.observe_only:
        await turn_observe_switches_off(factory)
    print("Carrying over the stock settings")
    await apply_stock_settings(factory, context.settings)
    print("Provisioning the cloud credentials")
    await run_action_and_wait(
        factory, "provision_cloud", cloud_values(context.identity), s3=False
    )
    print("  cloud credentials stored and AWS IoT connected")
    if context.s3 is not None:
        print("Provisioning the S3 credentials")
        await run_action_and_wait(factory, "provision_s3", context.s3, s3=True)
        print("  S3 credentials stored")
    else:
        print(
            "No S3 keys in the secrets file for this device, skipping S3 provisioning"
        )
    if args.s3_endpoint:
        for key, value in (
            ("s3_endpoint", args.s3_endpoint),
            ("s3_bucket", args.s3_bucket),
        ):
            names = entity_names(key)
            await api.set_entity(factory, TextInfo, names, value)
            if await api.read_entity(factory, TextInfo, names) != value:
                raise ProvisionError(f"The {key} setting was not stored")
            print(f"  {key} set")
    if args.observe_only:
        await check_observe_switches_stay_off(factory)
