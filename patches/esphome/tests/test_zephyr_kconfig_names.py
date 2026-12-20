import asyncio
from unittest.mock import patch

import esphome.config_validation as cv
import pytest
from esphome.components import socket, time
from esphome.components.zephyr import zephyr_kconfig_name
from esphome.const import (
    KEY_CORE,
    KEY_FRAMEWORK_VERSION,
    KEY_TARGET_FRAMEWORK,
    KEY_TARGET_PLATFORM,
)
from esphome.core import CORE


def use_platform(platform: str) -> None:
    CORE.data[KEY_CORE] = {
        KEY_TARGET_PLATFORM: platform,
        KEY_TARGET_FRAMEWORK: "zephyr",
        KEY_FRAMEWORK_VERSION: cv.Version(4, 5, 0),
    }


@pytest.mark.parametrize(("platform", "expected"), [("nrf52", "OLD"), ("imxrt", "NEW")])
def test_kconfig_name_follows_the_platform(platform, expected):
    use_platform(platform)
    assert zephyr_kconfig_name("OLD", "NEW") == expected


def run_socket_to_code() -> dict:
    options = {}
    with (
        patch(
            "esphome.components.zephyr.zephyr_add_prj_conf",
            side_effect=lambda k, v, *a: options.update({k: v}),
        ),
        patch.object(socket, "zephyr_poll_max", return_value=8),
        patch.object(socket, "get_socket_counts"),
        patch.object(socket.cg, "add_define"),
    ):
        asyncio.run(socket.to_code({"implementation": "bsd_sockets"}))
    return options


@pytest.mark.parametrize(
    ("platform", "name"),
    [("nrf52", "NET_SOCKETS_POLL_MAX"), ("imxrt", "ZVFS_POLL_MAX")],
)
def test_socket_poll_max_name(platform, name):
    use_platform(platform)
    with patch.object(type(CORE), "using_zephyr", True, create=True):
        options = run_socket_to_code()
    assert options[name] == 8
    assert options["NET_SOCKETS"] is True


def run_time_to_code() -> dict:
    options = {}
    with (
        patch.object(
            time,
            "zephyr_add_prj_conf",
            side_effect=lambda k, v: options.update({k: v}),
        ),
        patch.object(time.cg, "add_define"),
        patch.object(time.cg, "add_global"),
    ):
        asyncio.run(time.to_code({}))
    return options


@pytest.mark.parametrize(
    ("platform", "name"), [("nrf52", "POSIX_CLOCK"), ("imxrt", "POSIX_TIMERS")]
)
def test_time_clock_option_name(platform, name):
    use_platform(platform)
    with patch.object(type(CORE), "using_zephyr", True, create=True):
        options = run_time_to_code()
    assert name in options
    assert options["XSI_SINGLE_PROCESS"] is True
