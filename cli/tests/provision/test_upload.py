import base64
from pathlib import Path

import pytest

from bean import cli
from bean.provision import api, upload
from bean.provision.common import ProvisionError


def test_password_is_the_key_bytes_as_lowercase_hex() -> None:
    key = base64.b64encode(bytes(range(32))).decode()
    assert upload.ota_password(key) == bytes(range(32)).hex()
    assert upload.ota_password(api.ZERO_PSK) == "0" * 64


def test_default_firmware_path() -> None:
    assert upload.default_firmware("bean-kopi") == Path(
        "devices/.esphome/build/bean-kopi/build/firmware.ota.bin"
    )


def test_upload_options() -> None:
    args = cli.build_parser().parse_args(
        [
            "provision",
            "upload",
            "bean-kopi",
            "--firmware",
            "f.bin",
            "--host",
            "h",
            "--api-key",
            "k",
        ]
    )
    assert args.handler is upload.cmd_upload
    defaults = cli.build_parser().parse_args(["provision", "upload", "bean-kopi"])
    assert defaults.firmware is None
    assert defaults.host is None


def test_missing_firmware_is_an_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    args = cli.build_parser().parse_args(
        ["provision", "upload", "bean-kopi", "--api-key", "k"]
    )
    with pytest.raises(ProvisionError, match="Firmware not found"):
        upload.cmd_upload(args)


def test_default_firmware_falls_back_to_the_imxrt_image(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    image = tmp_path / "devices/.esphome/build/bean-hub/.pioenvs/bean-hub/firmware.bin"
    image.parent.mkdir(parents=True)
    image.write_bytes(b"x")
    assert upload.default_firmware("bean-hub") == image.relative_to(tmp_path)
