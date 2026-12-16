"""Find the API key of an ESPHome device in Home Assistant."""

import argparse
import asyncio
import os
from collections.abc import AsyncIterator, Callable
from contextlib import asynccontextmanager
from dataclasses import dataclass
from typing import Any

import aiohttp

from esphome_provision import api, ha_auth, ha_socket
from esphome_provision.common import KEY_ENV, ProvisionError

URL_ENV = "ESPHOME_PROVISION_HA_URL"
FROM_HA = "Home Assistant"


@dataclass(frozen=True)
class Credentials:
    key: str
    source: str
    host: str | None = None


def ha_url(option: str | None) -> str | None:
    return option or os.environ.get(URL_ENV)


def has_mac(device: dict[str, Any], mac: str) -> bool:
    return any(
        len(pair) == 2 and pair[0] == "mac" and str(pair[1]).lower() == mac
        for pair in device.get("connections") or []
    )


def pick_entry(
    entries: list[dict[str, Any]], devices: list[dict[str, Any]], mac: str
) -> str:
    """Return the id of the one ESPHome config entry whose device has this MAC."""
    wanted = mac.lower()
    esphome = {str(e["entry_id"]) for e in entries}
    found = {
        str(entry_id)
        for device in devices
        if has_mac(device, wanted)
        for entry_id in device.get("config_entries") or []
        if str(entry_id) in esphome
    }
    if not found:
        raise ProvisionError(f"Home Assistant has no ESPHome device with MAC {mac}")
    if len(found) > 1:
        raise ProvisionError(
            f"Home Assistant has {len(found)} ESPHome entries for MAC {mac}"
        )
    return found.pop()


def pick_by_name(
    candidates: list[tuple[str, dict[str, Any]]], name: str
) -> tuple[str, str]:
    """Return the entry id and host of the one entry with this device name."""
    wanted = name.lower()
    found = [
        (entry_id, data)
        for entry_id, data in candidates
        if str(data.get("device_name") or "").lower() == wanted
    ]
    if not found:
        raise ProvisionError(f"Home Assistant has no ESPHome device named {name}")
    if len(found) > 1:
        raise ProvisionError(
            f"Home Assistant has {len(found)} ESPHome devices named {name}"
        )
    entry_id, data = found[0]
    host = data.get("host")
    if not host:
        raise ProvisionError(f"Home Assistant gives no host for {name}, pass --host")
    return entry_id, str(host)


@asynccontextmanager
async def open_connection(
    url: str,
) -> AsyncIterator[tuple[aiohttp.ClientSession, str, ha_socket.Connection]]:
    async with aiohttp.ClientSession() as http:
        token = await ha_auth.access_token(http, url)
        socket = await ha_socket.connect(http, url, token)
        try:
            yield http, token, ha_socket.Connection(socket)
        finally:
            _ = await socket.close()


async def key_by_mac(url: str, mac: str) -> tuple[str, None]:
    async with open_connection(url) as (_, _, connection):
        entries = await connection.call("config_entries/get", domain="esphome")
        devices = await connection.call("config/device_registry/list")
        key = await ha_socket.encryption_key(
            connection, pick_entry(entries, devices, mac)
        )
    return require_key(key, mac), None


async def key_by_name(url: str, name: str) -> tuple[str, str]:
    async with open_connection(url) as (http, token, connection):
        entries = await connection.call("config_entries/get", domain="esphome")
        ids = [str(e["entry_id"]) for e in entries]
        data = await asyncio.gather(
            *(ha_socket.diagnostics(http, url, token, i) for i in ids)
        )
        entry_id, host = pick_by_name(list(zip(ids, data)), name)
        print(f"{name} is at {host}")
        key = await ha_socket.encryption_key(connection, entry_id)
    return require_key(key, name), host


def require_key(key: str | None, who: str) -> str:
    if not key:
        raise ProvisionError(
            f"The Home Assistant entry for {who} has no encryption key"
        )
    return key


async def lookup_key(
    url: str, mac: str | None, host: str | None, name: str | None
) -> tuple[str, str | None]:
    """Return the key and, when found by name, the host."""
    if mac is None and host is not None:
        device, mac = await api.discover(host)
        print(f"The device at {host} is {device} with MAC {mac}")
    if mac is not None:
        return await key_by_mac(url, mac)
    if name is not None:
        return await key_by_name(url, name)
    raise ProvisionError(
        "Need a MAC, a host or a name to find the device in Home Assistant"
    )


def resolve_credentials(
    api_key: str | None,
    url: str | None,
    *,
    mac: str | None = None,
    host: str | None = None,
    name: str | None = None,
) -> Credentials | None:
    """Pick the key from the option, the environment or Home Assistant, in that order."""
    if api_key:
        return Credentials(api_key, "--api-key")
    if key := os.environ.get(KEY_ENV):
        return Credentials(key, KEY_ENV)
    if url:
        key, found_host = asyncio.run(lookup_key(url, mac, host, name))
        return Credentials(key, FROM_HA, found_host or host)
    return None


def find_credentials(
    args: argparse.Namespace,
    command: str,
    *,
    name: str | None = None,
    fallback: Callable[[], Credentials | None] = lambda: None,
    missing: str | None = None,
) -> tuple[str, str]:
    """Return the host and key of the device named by the connection options.

    The fallback key is used silently. Only the other sources are announced.
    """
    credentials = resolve_credentials(
        args.api_key,
        ha_url(args.ha_url),
        host=args.host,
        name=name,
    )
    announce = credentials is not None
    credentials = credentials or fallback()
    if credentials is None:
        raise ProvisionError(
            missing
            or f"No API key, pass --api-key, set {KEY_ENV} or give --ha-url "
            + f"(or set {URL_ENV}) to read it from Home Assistant"
        )
    host = credentials.host or args.host
    if not host:
        raise ProvisionError(
            f"{command} needs --host unless the key comes from Home Assistant"
        )
    if announce:
        print(f"API key from {credentials.source}")
    api.quiet_api_logging()
    return host, credentials.key


def add_connection_arguments(
    parser: argparse.ArgumentParser,
    *,
    host_required: bool = False,
    api_key_help: str | None = None,
) -> None:
    _ = parser.add_argument(
        "--host",
        required=host_required,
        help="Address of the device"
        if host_required
        else "Device address. Defaults to the host in Home Assistant",
    )
    _ = parser.add_argument(
        "--api-key",
        help=api_key_help or f"Noise key of the device. Defaults to {KEY_ENV}",
    )
    add_argument(parser)


def add_argument(parser: argparse.ArgumentParser) -> None:
    _ = parser.add_argument(
        "--ha-url",
        help=f"Home Assistant address to read the API key from. Defaults to {URL_ENV}",
    )


def require_url(args: argparse.Namespace) -> str:
    url = ha_url(args.ha_url)
    if not url:
        raise ProvisionError(f"Give --ha-url or set {URL_ENV}")
    return url


async def run_login(url: str) -> None:
    async with aiohttp.ClientSession() as http:
        _ = await ha_auth.login(http, url)


async def run_logout(url: str) -> None:
    async with aiohttp.ClientSession() as http:
        await ha_auth.logout(http, url)


def cmd_login(args: argparse.Namespace) -> None:
    asyncio.run(run_login(require_url(args)))


def cmd_logout(args: argparse.Namespace) -> None:
    asyncio.run(run_logout(require_url(args)))


def add_command(
    subparsers: "argparse._SubParsersAction[argparse.ArgumentParser]",
) -> None:
    group = subparsers.add_parser("ha", help="Manage the Home Assistant login")
    commands = group.add_subparsers(dest="ha_command", required=True)
    login = commands.add_parser(
        "login", help="Log in to Home Assistant in the browser and remember the login"
    )
    add_argument(login)
    login.set_defaults(handler=cmd_login)
    logout = commands.add_parser("logout", help="Revoke the stored login and delete it")
    add_argument(logout)
    logout.set_defaults(handler=cmd_logout)
