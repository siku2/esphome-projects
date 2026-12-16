"""Upload an image over SMP on UDP: upload, mark for test, reset."""

import asyncio
import json
import logging
import socket
from functools import partial
from pathlib import Path

from esphome.core import CORE, EsphomeError
from esphome.espota2 import ProgressBar
from esphome.helpers import resolve_ip_address
from esphome.types import ConfigType

from .const import DOMAIN, SMP_UDP_PORT
from .framework import firmware_image_path

_LOGGER = logging.getLogger(__name__)

# The image is confirmed only after the device runs 60 s, so state reads show it as test
RESET_DELAY = 2.0


def resolve_hosts(host: str) -> list[str]:
    """IPv4 addresses of the host, from the address cache first."""
    cache = CORE.address_cache
    if cache and CORE.address and host in (cache.get_addresses(CORE.address) or ()):
        host = CORE.address
    resolved = resolve_ip_address(host, SMP_UDP_PORT, cache)
    addresses = [
        sockaddr[0]
        for family, _, _, _, sockaddr in resolved
        if family == socket.AF_INET
    ]
    if not addresses:
        raise EsphomeError(f"{host} has no IPv4 address")
    return list(dict.fromkeys(addresses))


def check_marked_for_test(reply: object, image_hash: bytes, device: str) -> None:
    """Fail unless the state write left our image pending and unconfirmed."""
    ours = next((i for i in reply.images if i.hash == image_hash), None)
    if ours is None:
        raise EsphomeError(f"{device} does not list the image after the state write")
    if not ours.pending:
        raise EsphomeError(f"{device} did not mark the image for test: {ours}")
    if ours.permanent:
        raise EsphomeError(f"{device} marked the image permanent, not for test")


async def _upload(device: str, firmware: Path) -> None:
    from esphome.components.nrf52.const import SMP_UDP_LINK_MTU
    from esphome.components.nrf52.ota import (
        _find_image,
        _get_image_tlv_sha256,
        _json_state,
        _request_with_retry,
    )
    from esphome.components.nrf52.ota_udp import (
        SMP_UDP_PROBE_TIMEOUT,
        SMP_UDP_REQUEST_TIMEOUT,
        SMP_UDP_STATE_RETRIES,
        SMPUnreachableError,
        _quiet_smpclient_timeouts,
        _SequenceMatchingUDPTransport,
        _udp_reset,
        _udp_upload,
    )
    from smpclient import SMPClient
    from smpclient.generics import error, success
    from smpclient.requests.image_management import ImageStatesRead, ImageStatesWrite

    image_hash = _get_image_tlv_sha256(firmware)
    target = f"{device} on UDP port {SMP_UDP_PORT}"
    client = SMPClient(
        _SequenceMatchingUDPTransport(mtu=SMP_UDP_LINK_MTU),
        device,
        timeout_s=SMP_UDP_PROBE_TIMEOUT,
    )
    with _quiet_smpclient_timeouts(True):
        try:
            await client.connect()
        except OSError as exc:
            raise SMPUnreachableError(f"Cannot reach {device}: {exc}") from exc
        try:
            state = await _request_with_retry(
                client, ImageStatesRead, None, SMP_UDP_STATE_RETRIES, target
            )
            if error(state):
                raise EsphomeError(f"Failed to read the image state: {state}")
            for image in state.images:
                _LOGGER.info(
                    "Image state:\n%s", json.dumps(image, indent=2, default=_json_state)
                )
                if image.active and not image.confirmed:
                    raise EsphomeError(
                        "The running image is not confirmed yet. Wait for it or reset the device."
                    )
            if (ours := _find_image(state, image_hash)) is not None:
                if ours.confirmed:
                    raise EsphomeError("The same image is already confirmed")
                _LOGGER.warning("The same image is already uploaded")
            else:
                image = firmware.read_bytes()
                progress = ProgressBar("Uploading")
                progress.update(0)
                try:
                    await _udp_upload(client, image, progress, target, image_hash)
                finally:
                    progress.done()

            _LOGGER.info("Mark image for testing")
            reply = await _request_with_retry(
                client,
                partial(ImageStatesWrite, hash=image_hash),
                SMP_UDP_REQUEST_TIMEOUT,
                SMP_UDP_STATE_RETRIES,
                target,
            )
            if not success(reply):
                raise EsphomeError(f"Failed to mark the image for test: {reply}")
            check_marked_for_test(reply, image_hash, device)

            await asyncio.sleep(RESET_DELAY)
            _LOGGER.info("Reset")
            await _udp_reset(client, device, image_hash)
        finally:
            await client.disconnect()


async def _upload_any(host: str, addresses: list[str], firmware: Path) -> None:
    from esphome.components.nrf52.ota_udp import SMPUnreachableError

    for index, address in enumerate(addresses, 1):
        _LOGGER.info("Uploading to %s at %s", host, address)
        try:
            await _upload(address, firmware)
            return
        except SMPUnreachableError as err:
            if index == len(addresses):
                raise
            _LOGGER.warning("%s, trying the next address", err)


def upload(config: ConfigType, args, host: str) -> bool:
    from esphome.upload_targets import PortType, get_port_type

    if get_port_type(host) != PortType.NETWORK or not any(
        ota.get("platform") == DOMAIN for ota in config.get("ota", [])
    ):
        return False
    file = getattr(args, "file", None)
    firmware = Path(file) if file else firmware_image_path()
    asyncio.run(_upload_any(host, resolve_hosts(host), firmware))
    return True
