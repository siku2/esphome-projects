"""Parse espefuse output and check that a chip is safe to reflash."""

import json
import re
from collections.abc import Sequence
from dataclasses import dataclass

from esphome_provision.common import ProvisionError

EfuseValue = bool | str

HEX_BYTES = re.compile(r"(?:[0-9a-fA-F]{2} ){31}[0-9a-fA-F]{2}")
ACCESS = r"(?:R/W|R/-|-/W|-/-)"


@dataclass(frozen=True)
class SafetyFuses:
    """The eFuse names of one chip family that decide whether it is safe to reflash."""

    flash_encryption: str
    secure_boot: tuple[str, ...]
    download_mode_disabled: str
    security_download: str | None = None

    @property
    def names(self) -> list[str]:
        optional = [self.security_download] if self.security_download else []
        return [
            self.flash_encryption,
            *self.secure_boot,
            self.download_mode_disabled,
            *optional,
        ]


ESP32S3_FUSES = SafetyFuses(
    "SPI_BOOT_CRYPT_CNT",
    ("SECURE_BOOT_EN",),
    "DIS_DOWNLOAD_MODE",
    "ENABLE_SECURITY_DOWNLOAD",
)
SAFETY_FUSES = {
    "esp32": SafetyFuses(
        "FLASH_CRYPT_CNT", ("ABS_DONE_0", "ABS_DONE_1"), "UART_DOWNLOAD_DIS"
    ),
    "esp32s3": ESP32S3_FUSES,
    "esp32c6": ESP32S3_FUSES,
}
FLASH_ENCRYPTION_OFF = ("Disable", "0")


@dataclass(frozen=True)
class SafetyInfo:
    flash_encryption: str
    secure_boot: bool
    download_mode_disabled: bool
    security_download: bool


def safety_fuses(chip: str, label: str) -> SafetyFuses:
    if chip not in SAFETY_FUSES:
        raise ProvisionError(
            f"The eFuse safety check is not implemented for the {label}, "
            + "so this tool refuses to flash it"
        )
    return SAFETY_FUSES[chip]


def _normalize(name: str, raw: object) -> EfuseValue:
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, int):
        return str(raw)
    if isinstance(raw, str):
        return raw == "True" if raw in ("True", "False") else raw.strip()
    raise ProvisionError(f"Cannot read the eFuse {name}, got an unexpected value")


def _flag(values: dict[str, EfuseValue], name: str) -> bool:
    value = values[name]
    if not isinstance(value, bool):
        raise ProvisionError(f"Cannot read the eFuse {name}, got an unexpected value")
    return value


def safety_info(values: dict[str, EfuseValue], fuses: SafetyFuses) -> SafetyInfo:
    missing = [name for name in fuses.names if name not in values]
    if missing:
        raise ProvisionError("The eFuse output has no " + ", ".join(missing))
    crypt = values[fuses.flash_encryption]
    if not isinstance(crypt, str):
        raise ProvisionError(f"Cannot read the eFuse {fuses.flash_encryption}")
    return SafetyInfo(
        flash_encryption=crypt,
        secure_boot=any(_flag(values, name) for name in fuses.secure_boot),
        download_mode_disabled=_flag(values, fuses.download_mode_disabled),
        security_download=(
            _flag(values, fuses.security_download) if fuses.security_download else False
        ),
    )


def parse_summary_text(text: str, names: Sequence[str]) -> dict[str, EfuseValue]:
    """Parse the human readable `espefuse summary` output."""
    lines = text.splitlines()
    values: dict[str, EfuseValue] = {}
    for name in names:
        found = [i for i, line in enumerate(lines) if line.startswith(f"{name} (BLOCK")]
        if len(found) != 1:
            raise ProvisionError(
                f"The eFuse summary has {len(found)} entries for {name}"
            )
        line = lines[found[0]]
        match = re.match(r".* = (.+?)\s+" + ACCESS + r"\b", line)
        if match is None and found[0] + 1 < len(lines):
            match = re.match(
                r"\s+=\s+(" + HEX_BYTES.pattern + r")\s+" + ACCESS, lines[found[0] + 1]
            )
        if match is None:
            raise ProvisionError(f"Cannot read the eFuse {name} from the summary")
        values[name] = _normalize(name, match.group(1))
    return values


def parse_summary_json(text: str, names: Sequence[str]) -> dict[str, EfuseValue]:
    """Parse the output of `espefuse summary --format json`, which has banner lines first."""
    if text.lstrip().startswith("{"):
        body = text.lstrip()
    else:
        start = text.find("\n{")
        if start < 0:
            raise ProvisionError("The espefuse output has no JSON")
        body = text[start + 1 :]
    try:
        data, _ = json.JSONDecoder().raw_decode(body)
    except json.JSONDecodeError as error:
        raise ProvisionError("The espefuse JSON output is malformed") from error
    if not isinstance(data, dict):
        raise ProvisionError("The espefuse JSON output is malformed")
    values: dict[str, EfuseValue] = {}
    for name in names:
        entry = data.get(name)
        if not isinstance(entry, dict) or "value" not in entry:
            raise ProvisionError(f"The espefuse JSON has no {name}")
        values[name] = _normalize(name, entry["value"])
    return values


def check_safe_to_flash(info: SafetyInfo) -> None:
    if info.flash_encryption not in FLASH_ENCRYPTION_OFF:
        raise ProvisionError(
            "Flash encryption is enabled. This tool only supports plain flash."
        )
    if info.secure_boot:
        raise ProvisionError(
            "Secure boot is enabled. This tool only supports unsigned images."
        )
    if info.download_mode_disabled:
        raise ProvisionError("The ROM download mode is disabled.")
    if info.security_download:
        raise ProvisionError(
            "Secure download mode is enabled, flash reads are not possible."
        )
