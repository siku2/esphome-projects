import asyncio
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


def fake_device(
    monkeypatch: pytest.MonkeyPatch, answers: list[str | None]
) -> list[Path]:
    """Answer each compilation time read in turn, None means the device is down."""
    sent: list[Path] = []

    async def read(_host: str, _key: str, _timeout: float) -> str:
        answer = answers.pop(0)
        if answer is None:
            raise api.ConnectTimeout
        return answer

    monkeypatch.setattr(upload, "read_compilation_time", read)
    monkeypatch.setattr(upload, "send", lambda _h, _k, f: sent.append(f))
    monkeypatch.setattr(upload, "POLL_INTERVAL", 0)
    return sent


def test_upload_checks_the_build_time(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    image = tmp_path / "firmware.bin"
    image.write_bytes(b"built new")
    sent = fake_device(monkeypatch, ["old", "old", None, "new"])
    asyncio.run(upload.upload("h", "k", image))
    assert sent == [image]


def test_upload_with_the_same_build_time_waits_for_a_restart(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    image = tmp_path / "firmware.bin"
    image.write_bytes(b"built old")
    _ = fake_device(monkeypatch, ["old", "old", None, "old"])
    asyncio.run(upload.upload("h", "k", image))
    assert "can't tell which one runs" in capsys.readouterr().out
