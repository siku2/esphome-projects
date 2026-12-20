from unittest.mock import patch

from esphome.components import mdns
from esphome.const import KEY_CORE, KEY_TARGET_FRAMEWORK, KEY_TARGET_PLATFORM
from esphome.core import CORE


def run_zephyr_to_code():
    defines = []
    options = {}
    with (
        patch.object(
            mdns.cg, "add_define", side_effect=lambda k, v=None: defines.append(k)
        ),
        patch(
            "esphome.components.zephyr.zephyr_add_prj_conf",
            side_effect=lambda k, v: options.update({k: v}),
        ),
    ):
        mdns._zephyr_to_code()
    return defines, options


def test_zephyr_to_code_enables_the_responder():
    defines, options = run_zephyr_to_code()
    assert defines == ["USE_MDNS_ZEPHYR_RESPONDER"]
    assert options == {"MDNS_RESPONDER": True, "DNS_SD": True}


def excluded_sources(platform: str) -> list[str]:
    CORE.data[KEY_CORE] = {
        KEY_TARGET_PLATFORM: platform,
        KEY_TARGET_FRAMEWORK: "zephyr",
    }
    return mdns.FILTER_SOURCE_FILES()


def test_zephyr_backend_is_compiled_for_imxrt():
    assert "mdns_zephyr.cpp" not in excluded_sources("imxrt")


def test_zephyr_backend_is_compiled_for_nrf52():
    excluded = excluded_sources("nrf52")
    assert "mdns_zephyr.cpp" not in excluded
    assert "mdns_esp32.cpp" in excluded
