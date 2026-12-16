"""Input checks and action values for the SureNet hub."""

import re
from pathlib import Path

from aioesphomeapi.client import ExecuteServiceDataType

from esphome_provision.common import ProvisionError

EUI = re.compile(r"[0-9a-fA-F]{16}")
KEY_MASK_BYTES = 16
MAX_PAN_ID = 0xFFFE
MAX_COUNTER = 0xFFFFFFFF


def parse_eui(value: str, option: str) -> str:
    if not EUI.fullmatch(value):
        raise ProvisionError(f"{option} needs 16 hex digits")
    return value.lower()


def parse_pan_id(value: str) -> int:
    try:
        pan_id = int(value, 0)
    except ValueError:
        raise ProvisionError("--pan-id needs a number, for example 4660 or 0x1234")
    if not 0 <= pan_id <= MAX_PAN_ID:
        raise ProvisionError(f"--pan-id must be between 0 and {MAX_PAN_ID:#x}")
    return pan_id


def parse_counter(value: int) -> int:
    if not 0 <= value <= MAX_COUNTER:
        raise ProvisionError(f"--hub-counter must be between 0 and {MAX_COUNTER}")
    return value


def read_key_mask(path: Path) -> str:
    """Return the key mask as 32 hex digits. The content is never put in a message."""
    try:
        data = path.read_bytes()
    except OSError as error:
        raise ProvisionError(f"Cannot read {path}") from error
    if len(data) == KEY_MASK_BYTES:
        return data.hex()
    text = data.strip()
    if len(text) == 2 * KEY_MASK_BYTES and re.fullmatch(rb"[0-9a-fA-F]+", text):
        return text.decode().lower()
    raise ProvisionError(
        f"The key mask file must hold {KEY_MASK_BYTES} raw bytes or {2 * KEY_MASK_BYTES} hex digits"
    )


def provision_values(
    hub_eui: str, pan_id: str, key_mask_file: Path, flap_eui: str, hub_counter: int
) -> ExecuteServiceDataType:
    return {
        "hub_eui": parse_eui(hub_eui, "--hub-eui"),
        "pan_id": parse_pan_id(pan_id),
        "key_mask": read_key_mask(key_mask_file),
        "flap_eui": parse_eui(flap_eui, "--flap-eui"),
        "hub_counter": parse_counter(hub_counter),
    }
