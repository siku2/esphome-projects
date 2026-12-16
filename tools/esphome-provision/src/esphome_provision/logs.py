"""Stream the log of a device over the API."""

import argparse
import asyncio

from aioesphomeapi import LogLevel

from esphome_provision import api, ha

LEVELS = ("none", "error", "warn", "info", "config", "debug", "verbose", "very_verbose")
FIRST_CONNECT_TIMEOUT = 30
RECONNECT_TIMEOUT = 60


def print_line(line: str) -> None:
    print(line, flush=True)


async def stream(host: str, psk: str, level: LogLevel) -> None:
    """Print log lines until cancelled. Reconnect when the device restarts or drops."""
    first = True
    while True:
        session = api.Session(host, psk, on_line=print_line)
        timeout = FIRST_CONNECT_TIMEOUT if first else RECONNECT_TIMEOUT
        try:
            await session.connect(timeout)
        except api.ConnectTimeout:
            if first:
                raise
            continue
        try:
            if not first:
                print_line(f"--- Reconnected to {host}")
            session.subscribe_logs(dump_config=first, level=level)
            first = False
            await session.wait_stopped()
        finally:
            await session.close()
        print_line(f"--- Connection to {host} lost, reconnecting")


def cmd_logs(args: argparse.Namespace) -> None:
    host, key = ha.find_credentials(args, "logs", name=args.device)
    level = LogLevel[f"LOG_LEVEL_{args.level.upper()}"]
    asyncio.run(stream(host, key, level))


def add_command(
    subparsers: "argparse._SubParsersAction[argparse.ArgumentParser]",
) -> None:
    logs = subparsers.add_parser("logs", help="Stream the log of an installed device")
    _ = logs.add_argument("device", help="Device name, for example bean-kopi")
    ha.add_connection_arguments(logs)
    _ = logs.add_argument(
        "--level",
        choices=LEVELS,
        default="very_verbose",
        help="The device limits this to its own maximum level",
    )
    logs.set_defaults(handler=cmd_logs)
