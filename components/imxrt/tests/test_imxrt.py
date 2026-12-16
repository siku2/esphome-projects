import importlib.util
import socket
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from esphome.core import CORE, EsphomeError

PACKAGE_DIR = Path(__file__).parent.parent
MODULE = "esphome.components.imxrt"


def _load(name: str, path: Path, package: bool = False):
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(
        name,
        path,
        submodule_search_locations=[str(path.parent)] if package else None,
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def imxrt():
    return _load(MODULE, PACKAGE_DIR / "__init__.py", package=True)


@pytest.fixture(scope="module")
def framework(imxrt):
    return sys.modules[f"{MODULE}.framework"]


@pytest.fixture(scope="module")
def ota_upload(imxrt):
    return _load(f"{MODULE}.ota_upload", PACKAGE_DIR / "ota_upload.py")


def test_image_version_fits_imgtool(framework):
    with patch.object(type(CORE), "config_hash", 0xDEADBEEF, create=True):
        version = framework.image_version()
    base, build = version.split("+")
    major, minor, patch_level = (int(p) for p in base.split("."))
    assert major <= 255
    assert minor <= 255
    assert patch_level <= 65535
    assert int(build) == 0xDEADBEEF


def test_zephyr_version_from_tree(framework, tmp_path):
    (tmp_path / "VERSION").write_text(
        "VERSION_MAJOR = 4\nVERSION_MINOR = 5\nPATCHLEVEL = 1\n"
    )
    version = framework.zephyr_version({"zephyr_base": str(tmp_path)}, None)
    assert (version.major, version.minor, version.patch) == (4, 5, 1)


def test_zephyr_version_default_without_tree(framework, monkeypatch):
    monkeypatch.delenv("ZEPHYR_BASE", raising=False)
    assert framework.zephyr_version({}, "default") == "default"


def test_board_roots_from_env(framework, monkeypatch, tmp_path):
    monkeypatch.setenv("ESPHOME_IMXRT_BOARD_ROOT", str(tmp_path))
    assert framework.board_roots({}) == [str(tmp_path.resolve())]


def test_board_root_config_wins(framework, monkeypatch, tmp_path):
    monkeypatch.setenv("ESPHOME_IMXRT_BOARD_ROOT", "/nonexistent")
    assert framework.board_roots({"board_root": str(tmp_path)}) == [
        str(tmp_path.resolve())
    ]


def test_modules_from_env(framework, monkeypatch):
    monkeypatch.setenv("ZEPHYR_MODULES", "/a;/b")
    assert framework.zephyr_modules({}) == ["/a", "/b"]


def test_missing_zephyr_base_fails(framework, monkeypatch):
    monkeypatch.delenv("ZEPHYR_BASE", raising=False)
    with pytest.raises(EsphomeError):
        framework.zephyr_base({})


def test_missing_toolchain_fails(framework, monkeypatch, tmp_path):
    monkeypatch.setenv("ZEPHYR_BASE", str(tmp_path))
    monkeypatch.delenv("GNUARMEMB_TOOLCHAIN_PATH", raising=False)
    monkeypatch.delenv("ZEPHYR_TOOLCHAIN_VARIANT", raising=False)
    with pytest.raises(EsphomeError):
        framework._build_env({})


def test_build_env_uses_gnuarmemb(framework, monkeypatch, tmp_path):
    monkeypatch.setenv("ZEPHYR_BASE", str(tmp_path))
    monkeypatch.setenv("GNUARMEMB_TOOLCHAIN_PATH", "/tools")
    monkeypatch.setenv("ESPHOME_IMXRT_BUILD_PYTHONPATH", "/py")
    env = framework._build_env({})
    assert env["ZEPHYR_TOOLCHAIN_VARIANT"] == "gnuarmemb"
    assert env["PYTHONPATH"] == "/py"


def test_image_size_limit(framework, tmp_path):
    image = tmp_path / "image.bin"
    image.write_bytes(b"\0" * 16)
    framework.check_image_size(image)
    with image.open("r+b") as file:
        file.truncate(framework.MAX_IMAGE_SIZE + 1)
    with pytest.raises(EsphomeError):
        framework.check_image_size(image)


def _reply(**image_fields):
    image = SimpleNamespace(
        hash=b"h", pending=False, permanent=False, confirmed=False, **image_fields
    )
    return image, SimpleNamespace(images=[image])


def test_marked_for_test_accepts_pending(ota_upload):
    image, reply = _reply()
    image.pending = True
    ota_upload.check_marked_for_test(reply, b"h", "dev")


def test_marked_for_test_rejects_not_pending(ota_upload):
    _, reply = _reply()
    with pytest.raises(EsphomeError):
        ota_upload.check_marked_for_test(reply, b"h", "dev")


def test_marked_for_test_rejects_permanent(ota_upload):
    image, reply = _reply()
    image.pending = True
    image.permanent = True
    with pytest.raises(EsphomeError):
        ota_upload.check_marked_for_test(reply, b"h", "dev")


def test_marked_for_test_rejects_missing_image(ota_upload):
    _, reply = _reply()
    with pytest.raises(EsphomeError):
        ota_upload.check_marked_for_test(reply, b"other", "dev")


def test_resolve_hosts_keeps_ipv4_only(ota_upload):
    resolved = [
        (socket.AF_INET6, 0, 0, "", ("fe80::1", 1337, 0, 0)),
        (socket.AF_INET, 0, 0, "", ("192.168.1.5", 1337)),
        (socket.AF_INET, 0, 0, "", ("192.168.1.5", 1337)),
    ]
    with patch.object(ota_upload, "resolve_ip_address", return_value=resolved):
        assert ota_upload.resolve_hosts("hub.local") == ["192.168.1.5"]


def test_resolve_hosts_without_ipv4_fails(ota_upload):
    resolved = [(socket.AF_INET6, 0, 0, "", ("fe80::1", 1337, 0, 0))]
    with (
        patch.object(ota_upload, "resolve_ip_address", return_value=resolved),
        pytest.raises(EsphomeError),
    ):
        ota_upload.resolve_hosts("hub.local")


def test_has_network_ota(imxrt):
    assert imxrt.has_network_ota({"ota": [{"platform": "imxrt"}]})
    assert not imxrt.has_network_ota({"ota": [{"platform": "esphome"}]})
    assert not imxrt.has_network_ota({})


def test_revert_must_follow_confirm(imxrt):
    import esphome.config_validation as cv
    from esphome.core import TimePeriod

    config = {
        "confirm_after": TimePeriod(seconds=60),
        "revert_after": TimePeriod(seconds=60),
        "watchdog_timeout": TimePeriod(seconds=30),
    }
    with pytest.raises(cv.Invalid):
        imxrt._final_validate(config)
    config["revert_after"] = TimePeriod(seconds=300)
    imxrt._final_validate(config)
    config["watchdog_timeout"] = TimePeriod(seconds=200)
    with pytest.raises(cv.Invalid):
        imxrt._final_validate(config)


def test_renamed_options(imxrt):
    from esphome.components.zephyr.const import KEY_PRJ_CONF, KEY_ZEPHYR

    CORE.data[KEY_ZEPHYR] = {
        KEY_PRJ_CONF: {"": {"CONFIG_NET_SOCKETS_POLL_MAX": (8, True)}}
    }
    with patch.object(imxrt, "zephyr_copy_files"):
        imxrt.copy_files()
    assert CORE.data[KEY_ZEPHYR][KEY_PRJ_CONF][""] == {
        "CONFIG_ZVFS_POLL_MAX": (8, True)
    }
