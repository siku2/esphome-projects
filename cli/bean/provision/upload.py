"""Upload a firmware image over the air with the API key from Home Assistant."""

import argparse
import asyncio
import base64
import time
from pathlib import Path

from aioesphomeapi.core import APIConnectionError
from esphome import espota2  # type: ignore[import-untyped]

from bean.provision import api, ha
from bean.provision.common import ProvisionError

OTA_PORT = 3232
BOOT_TIMEOUT = 120
POLL_INTERVAL = 2


def ota_password(key: str) -> str:
    """Return the OTA password the device derives from its API key."""
    return base64.b64decode(key).hex()


def default_firmware(device: str) -> Path:
    build = Path("devices/.esphome/build") / device
    esp32 = build / "build" / "firmware.ota.bin"
    imxrt = build / ".pioenvs" / device / "firmware.bin"
    return imxrt if imxrt.is_file() and not esp32.is_file() else esp32


async def read_compilation_time(host: str, key: str, timeout: float) -> str:
    session = api.Session(host, key)
    await session.connect(timeout)
    try:
        return (await session.device_info()).compilation_time
    finally:
        await session.close()


async def wait_for_new_image(host: str, key: str, before: str) -> str:
    """Poll until the device reports another compilation time or the timeout passes."""
    deadline = time.monotonic() + BOOT_TIMEOUT
    after = before
    while time.monotonic() < deadline and after == before:
        await asyncio.sleep(POLL_INTERVAL)
        try:
            after = await read_compilation_time(host, key, POLL_INTERVAL * 5)
        except (api.ConnectTimeout, APIConnectionError):
            continue
    return after


async def wait_for_restart(host: str, key: str) -> bool:
    """Poll until the device drops off and answers again, or the timeout passes."""
    deadline = time.monotonic() + BOOT_TIMEOUT
    went_down = False
    while time.monotonic() < deadline:
        await asyncio.sleep(POLL_INTERVAL)
        try:
            _ = await read_compilation_time(host, key, POLL_INTERVAL * 5)
        except (api.ConnectTimeout, APIConnectionError):
            went_down = True
            continue
        if went_down:
            return True
    return False


def send(host: str, key: str, firmware: Path) -> None:
    rc, _ = espota2.run_ota(host, OTA_PORT, ota_password(key), firmware, noise_psk=key)
    if rc != 0:
        raise ProvisionError(f"The upload to {host} failed")


async def upload(host: str, key: str, firmware: Path) -> None:
    before = await read_compilation_time(host, key, 30)
    print(f"Uploading {firmware} to {host}, running image built {before}", flush=True)
    same_build_time = before.encode() in firmware.read_bytes()
    await asyncio.to_thread(send, host, key, firmware)
    print("Upload finished, waiting for the device to restart", flush=True)
    if same_build_time:
        if not await wait_for_restart(host, key):
            raise ProvisionError("The device did not come back after the upload")
        print(
            f"The device restarted. The new image has the same build time {before} "
            + "as the old one, so this can't tell which one runs."
        )
        return
    after = await wait_for_new_image(host, key, before)
    if after == before:
        raise ProvisionError(
            f"The device still reports the compilation time {after}, "
            + "so the new image did not boot. It may have stayed on the old image."
        )
    print(f"The device runs the new image, built {after}")


def cmd_upload(args: argparse.Namespace) -> None:
    firmware: Path = args.firmware or default_firmware(args.device)
    if not firmware.is_file():
        raise ProvisionError(
            f"Firmware not found: {firmware}. Build it or pass --firmware"
        )
    host, key = ha.find_credentials(args, "upload", name=args.device)
    asyncio.run(upload(host, key, firmware))


def add_command(
    subparsers: "argparse._SubParsersAction[argparse.ArgumentParser]",
) -> None:
    upload = subparsers.add_parser(
        "upload", help="Upload a firmware image to an installed device over the air"
    )
    _ = upload.add_argument("device", help="Device name, for example bean-kopi")
    _ = upload.add_argument(
        "--firmware",
        type=Path,
        help="OTA image. Defaults to the ESP32 or the imxrt image in devices/.esphome/build/<device>",
    )
    ha.add_connection_arguments(upload)
    upload.set_defaults(handler=cmd_upload)
