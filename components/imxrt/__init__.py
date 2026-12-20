from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components.zephyr import (
    copy_files as zephyr_copy_files,
)
from esphome.components.zephyr import (
    zephyr_add_overlay,
    zephyr_add_prj_conf,
    zephyr_data,
    zephyr_set_core_data,
    zephyr_setup_preferences,
    zephyr_to_code,
)
from esphome.components.zephyr.const import (
    BOOTLOADER_MCUBOOT,
    KEY_BOOTLOADER,
    KEY_PRJ_CONF,
)
from esphome.const import (
    CONF_BOARD,
    CONF_DISABLED,
    CONF_OTA,
    CONF_SAFE_MODE,
    CONF_VARIANT,
    KEY_CORE,
    KEY_FRAMEWORK_VERSION,
    KEY_TARGET_FRAMEWORK,
    KEY_TARGET_PLATFORM,
)
from esphome.core import CORE, CoroPriority, coroutine_with_priority
from esphome.types import ConfigType

from . import framework
from .const import (
    CONF_BOARD_ROOT,
    CONF_MODULES,
    CONF_TOOLCHAIN_PATH,
    CONF_ZEPHYR_BASE,
    DOMAIN,
    VARIANTS,
)

AUTO_LOAD = ["zephyr", "preferences"]
IS_TARGET_PLATFORM = True

DEFAULT_VARIANT = "mimxrt1021"
CONF_ZEPHYR_OPTIONS = "zephyr_options"
DEFAULT_ZEPHYR_VERSION = cv.Version(4, 5, 0)


def _set_core_data(config: ConfigType) -> ConfigType:
    config = {**config, KEY_BOOTLOADER: BOOTLOADER_MCUBOOT}
    zephyr_set_core_data(config)
    CORE.data[KEY_CORE][KEY_TARGET_PLATFORM] = DOMAIN
    CORE.data[KEY_CORE][KEY_TARGET_FRAMEWORK] = "zephyr"
    CORE.data[KEY_CORE][KEY_FRAMEWORK_VERSION] = framework.zephyr_version(
        config, DEFAULT_ZEPHYR_VERSION
    )
    return config


def _validate_variant(config: ConfigType) -> ConfigType:
    if config[CONF_VARIANT] not in VARIANTS:
        raise cv.Invalid(f"Unknown variant, use one of {', '.join(VARIANTS)}")
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Required(CONF_BOARD): cv.string_strict,
            cv.Optional(CONF_VARIANT, default=DEFAULT_VARIANT): cv.string_strict,
            cv.Optional(CONF_BOARD_ROOT): cv.Any(
                cv.directory, cv.ensure_list(cv.directory)
            ),
            cv.Optional(CONF_ZEPHYR_BASE): cv.directory,
            cv.Optional(CONF_MODULES): cv.ensure_list(cv.directory),
            cv.Optional(CONF_TOOLCHAIN_PATH): cv.directory,
            cv.Optional(CONF_ZEPHYR_OPTIONS, default={}): cv.Schema(
                {cv.string_strict: cv.Any(cv.boolean, cv.int_, cv.string_strict)}
            ),
        }
    ),
    _validate_variant,
    _set_core_data,
)


def _safe_mode_enabled(full_config: ConfigType) -> bool:
    return not full_config.get(CONF_SAFE_MODE, {}).get(CONF_DISABLED, True)


def _rollback_enabled() -> bool:
    return CONF_OTA in CORE.config and _safe_mode_enabled(CORE.config)


def _final_validate(config: ConfigType) -> None:
    full_config = fv.full_config.get()
    if CONF_OTA in full_config and not _safe_mode_enabled(full_config):
        raise cv.Invalid(
            "OTA needs safe_mode, which confirms the new image. Without it MCUboot reverts the update."
        )


FINAL_VALIDATE_SCHEMA = _final_validate


@coroutine_with_priority(CoroPriority.PLATFORM)
async def to_code(config: ConfigType) -> None:
    cg.add_build_flag("-DUSE_IMXRT")
    cg.add_define("ESPHOME_BOARD", config[CONF_BOARD])
    cg.add_define("ESPHOME_VARIANT", config[CONF_VARIANT].upper())
    cg.add_define("ESPHOME_MANUFACTURER", "NXP")
    cg.add_define("USE_BOOTLOADER_MCUBOOT")
    cg.add_define("ESPHOME_THREAD_MULTI_ATOMICS")

    zephyr_setup_preferences()
    zephyr_to_code(config)

    zephyr_add_prj_conf("CPP", True)
    zephyr_add_prj_conf("REQUIRES_FULL_LIBCPP", True)
    zephyr_add_prj_conf("NEWLIB_LIBC", True)
    zephyr_add_prj_conf("NEWLIB_LIBC_FLOAT_PRINTF", True)
    zephyr_add_prj_conf("REBOOT", True)
    # Keep sys_csrand_get on the TRNG instead of the PSA DRBG
    zephyr_add_prj_conf("HARDWARE_DEVICE_CS_GENERATOR", True)
    zephyr_add_prj_conf("WATCHDOG", True)
    # ESPHome feeds the watchdog behind the watchdog0 alias
    zephyr_add_overlay(
        '/ { aliases { watchdog0 = &wdog0; }; };\n&wdog0 { status = "okay"; };\n'
    )
    zephyr_add_prj_conf("HWINFO", True)
    zephyr_add_prj_conf("TOOLCHAIN_CROSS_COMPILE_SUPPORTS_GNU_EXTENSIONS", True)
    zephyr_add_prj_conf("TOOLCHAIN_CROSS_COMPILE_SUPPORTS_THREAD_LOCAL_STORAGE", True)
    zephyr_add_prj_conf("BOOTLOADER_MCUBOOT", True)
    zephyr_add_prj_conf("MCUBOOT_GENERATE_UNSIGNED_IMAGE", True)
    zephyr_add_prj_conf("MCUBOOT_IMG_MANAGER", True)
    zephyr_add_prj_conf("IMG_MANAGER", True)
    zephyr_add_prj_conf("STREAM_FLASH", True)
    zephyr_add_prj_conf("SYS_CLOCK_TICKS_PER_SEC", 1000)
    zephyr_add_prj_conf("MCUBOOT_IMGTOOL_SIGN_VERSION", framework.image_version())
    zephyr_add_prj_conf("HEAP_MEM_POOL_SIZE", 16384, required=False)
    # ESPHome runs on the main thread. The Zephyr default of 2 KB overflows with the API.
    zephyr_add_prj_conf("MAIN_STACK_SIZE", 8192)

    # The board console is the logger UART, so Zephyr itself stays quiet
    zephyr_add_prj_conf("SERIAL", True)
    zephyr_add_prj_conf("PRINTK", False, False)
    zephyr_add_prj_conf("CONSOLE", False, False)
    zephyr_add_prj_conf("UART_CONSOLE", False)
    zephyr_add_prj_conf("BOOT_BANNER", False, False)

    # Safe mode confirms the MCUboot image once the boot counts as good
    if _rollback_enabled():
        cg.add_define("USE_OTA_ROLLBACK")


# Options that other components set for older Zephyr releases
RENAMED_OPTIONS = {
    # Set by the socket component
    "CONFIG_NET_SOCKETS_POLL_MAX": "CONFIG_ZVFS_POLL_MAX",
    # Set by the time component
    "CONFIG_POSIX_CLOCK": "CONFIG_POSIX_TIMERS",
}


def rename_options(prj_conf: dict[str, Any]) -> dict[str, Any]:
    return {RENAMED_OPTIONS.get(name, name): value for name, value in prj_conf.items()}


def copy_files() -> None:
    prj_conf = zephyr_data()[KEY_PRJ_CONF]
    prj_conf[""] = rename_options(prj_conf.get("", {}))
    for name, value in CORE.config[DOMAIN][CONF_ZEPHYR_OPTIONS].items():
        prj_conf[""][f"CONFIG_{name.removeprefix('CONFIG_')}"] = (value, True)
    zephyr_copy_files()


def run_compile(args, config: ConfigType) -> bool:
    framework.compile_firmware(config[DOMAIN])
    return True
