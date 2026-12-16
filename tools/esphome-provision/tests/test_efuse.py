import json

import pytest

from esphome_provision.common import ProvisionError
from esphome_provision.efuse import (
    SAFETY_FUSES,
    SafetyInfo,
    check_safe_to_flash,
    parse_summary_json,
    parse_summary_text,
    safety_fuses,
    safety_info,
)

FUSES = SAFETY_FUSES["esp32s3"]
NAMES = FUSES.names
ESP32_FUSES = SAFETY_FUSES["esp32"]


def sample(**changes: object) -> dict[str, object]:
    values: dict[str, object] = {
        "SPI_BOOT_CRYPT_CNT": "Disable",
        "SECURE_BOOT_EN": False,
        "DIS_DOWNLOAD_MODE": False,
        "ENABLE_SECURITY_DOWNLOAD": False,
    }
    values.update(changes)
    return values


def as_json(values: dict[str, object]) -> str:
    body = json.dumps({k: {"value": v} for k, v in values.items()})
    return 'espefuse v5.2.0\n\n=== Run "summary" command ===\n' + body


def test_json_parser_skips_the_banner() -> None:
    values = parse_summary_json(as_json(sample()), NAMES)
    check_safe_to_flash(safety_info(values, FUSES))


@pytest.mark.parametrize(
    "change",
    [
        {"SPI_BOOT_CRYPT_CNT": "Enable"},
        {"SECURE_BOOT_EN": True},
        {"DIS_DOWNLOAD_MODE": True},
        {"ENABLE_SECURITY_DOWNLOAD": True},
    ],
)
def test_unsafe_chips_are_refused(change: dict[str, object]) -> None:
    values = parse_summary_json(as_json(sample(**change)), NAMES)
    with pytest.raises(ProvisionError):
        check_safe_to_flash(safety_info(values, FUSES))


def test_missing_and_malformed_values_are_refused() -> None:
    with pytest.raises(ProvisionError):
        _ = parse_summary_json(as_json({"SECURE_BOOT_EN": False}), NAMES)
    with pytest.raises(ProvisionError):
        _ = parse_summary_json("no json here", NAMES)
    with pytest.raises(ProvisionError):
        values = parse_summary_json(as_json(sample(SECURE_BOOT_EN=3)), NAMES)
        _ = safety_info(values, FUSES)


def test_safety_info_fields() -> None:
    values = parse_summary_json(as_json(sample()), NAMES)
    assert safety_info(values, FUSES) == SafetyInfo("Disable", False, False, False)


def test_unknown_chips_are_refused() -> None:
    assert safety_fuses("esp32s3", "ESP32-S3")
    assert safety_fuses("esp32c6", "ESP32-C6") == FUSES
    with pytest.raises(ProvisionError, match="not implemented"):
        _ = safety_fuses("esp32c3", "ESP32-C3")


def esp32_sample(**changes: object) -> dict[str, object]:
    values: dict[str, object] = {
        "FLASH_CRYPT_CNT": 0,
        "ABS_DONE_0": False,
        "ABS_DONE_1": False,
        "UART_DOWNLOAD_DIS": False,
    }
    values.update(changes)
    return values


ESP32_TEXT = """\
FLASH_CRYPT_CNT (BLOCK0)                           Flash encryption is enabled if this field has an o = 0 R/W (0b0000000)
                                                   dd number of bits set
UART_DOWNLOAD_DIS (BLOCK0)                         Disable UART download mode. Valid for ESP32 V3 and = False R/W (0b0)
                                                    newer; only
ABS_DONE_0 (BLOCK0)                                Secure boot V1 is enabled for bootloader image     = False R/W (0b0)
ABS_DONE_1 (BLOCK0)                                Secure boot V2 is enabled for bootloader image     = False R/W (0b0)
"""


def test_esp32_json_and_text_agree_and_are_safe() -> None:
    values = parse_summary_json(as_json(esp32_sample()), ESP32_FUSES.names)
    assert parse_summary_text(ESP32_TEXT, ESP32_FUSES.names) == values
    info = safety_info(values, ESP32_FUSES)
    assert info == SafetyInfo("0", False, False, False)
    check_safe_to_flash(info)


@pytest.mark.parametrize(
    "change",
    [
        {"FLASH_CRYPT_CNT": 1},
        {"FLASH_CRYPT_CNT": 3},
        {"ABS_DONE_0": True},
        {"ABS_DONE_1": True},
        {"UART_DOWNLOAD_DIS": True},
    ],
)
def test_unsafe_esp32_chips_are_refused(change: dict[str, object]) -> None:
    values = parse_summary_json(as_json(esp32_sample(**change)), ESP32_FUSES.names)
    with pytest.raises(ProvisionError):
        check_safe_to_flash(safety_info(values, ESP32_FUSES))
