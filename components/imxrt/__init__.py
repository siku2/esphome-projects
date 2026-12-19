from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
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
    CONF_ENCRYPTION,
    CONF_ID,
    CONF_PORT,
    CONF_VARIANT,
    KEY_CORE,
    KEY_FRAMEWORK_VERSION,
    KEY_TARGET_FRAMEWORK,
    KEY_TARGET_PLATFORM,
)
from esphome.const import (
    __version__ as esphome_version,
)
from esphome.core import CORE, CoroPriority, EsphomeError, coroutine_with_priority
from esphome.helpers import cpp_string_escape
from esphome.types import ConfigType

from . import framework
from .const import (
    CONF_BOARD_ROOT,
    CONF_CONFIRM_AFTER,
    CONF_MODULES,
    CONF_REVERT_AFTER,
    CONF_TOOLCHAIN_PATH,
    CONF_ZEPHYR_BASE,
    DOMAIN,
    VARIANTS,
)

AUTO_LOAD = ["zephyr", "preferences"]
IS_TARGET_PLATFORM = True

imxrt_ns = cg.esphome_ns.namespace("imxrt")
ImxrtComponent = imxrt_ns.class_("ImxrtComponent", cg.Component)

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
            cv.GenerateID(): cv.declare_id(ImxrtComponent),
            cv.Required(CONF_BOARD): cv.string_strict,
            cv.Optional(CONF_VARIANT, default=DEFAULT_VARIANT): cv.string_strict,
            cv.Optional(CONF_BOARD_ROOT): cv.Any(
                cv.directory, cv.ensure_list(cv.directory)
            ),
            cv.Optional(CONF_ZEPHYR_BASE): cv.directory,
            cv.Optional(CONF_MODULES): cv.ensure_list(cv.directory),
            cv.Optional(CONF_TOOLCHAIN_PATH): cv.directory,
            cv.Optional(
                CONF_CONFIRM_AFTER, default="60s"
            ): cv.positive_time_period_seconds,
            cv.Optional(
                CONF_REVERT_AFTER, default="5min"
            ): cv.positive_time_period_seconds,
            cv.Optional(CONF_ZEPHYR_OPTIONS, default={}): cv.Schema(
                {cv.string_strict: cv.Any(cv.boolean, cv.int_, cv.string_strict)}
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_variant,
    _set_core_data,
)


def _final_validate(config: ConfigType) -> None:
    if (
        config[CONF_REVERT_AFTER].total_seconds
        <= config[CONF_CONFIRM_AFTER].total_seconds
    ):
        raise cv.Invalid(
            f"{CONF_REVERT_AFTER} must be longer than {CONF_CONFIRM_AFTER}",
            path=[CONF_REVERT_AFTER],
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
    zephyr_add_prj_conf("SYS_CLOCK_TICKS_PER_SEC", 1000)
    zephyr_add_prj_conf("MCUBOOT_IMGTOOL_SIGN_VERSION", framework.image_version())
    zephyr_add_prj_conf("HEAP_MEM_POOL_SIZE", 16384, required=False)
    # ESPHome runs on the main thread. The Zephyr default of 2 KB overflows with the API.
    zephyr_add_prj_conf("MAIN_STACK_SIZE", 8192)

    # ESPHome keeps IP addresses as in6_addr on Zephyr, so IPv6 stays on in the stack
    for option in ("NETWORKING", "NET_IPV4", "NET_IPV6", "NET_TCP", "NET_UDP"):
        zephyr_add_prj_conf(option, True)
    # DHCP, DNS, mDNS and the OTA listener hold contexts too. Each API client needs one more.
    zephyr_add_prj_conf("NET_MAX_CONTEXTS", 12)
    zephyr_add_prj_conf("NET_MAX_CONN", 8)
    zephyr_add_prj_conf("NET_PKT_RX_COUNT", 16)
    zephyr_add_prj_conf("NET_PKT_TX_COUNT", 16)
    zephyr_add_prj_conf("NET_BUF_RX_COUNT", 32)
    zephyr_add_prj_conf("NET_BUF_TX_COUNT", 32)
    zephyr_add_prj_conf("NET_TCP_MAX_RECV_WINDOW_SIZE", 2920)
    zephyr_add_prj_conf("NET_TCP_MAX_SEND_WINDOW_SIZE", 2920)

    # The board console is the logger UART, so Zephyr itself stays quiet
    zephyr_add_prj_conf("SERIAL", True)
    zephyr_add_prj_conf("PRINTK", False, False)
    zephyr_add_prj_conf("CONSOLE", False, False)
    zephyr_add_prj_conf("UART_CONSOLE", False)
    zephyr_add_prj_conf("BOOT_BANNER", False, False)

    _mdns_to_code()
    _ota_to_code()
    CORE.add_job(_component_to_code, config)


# The platform runs before the core creates App, so the component waits until after that
@coroutine_with_priority(CoroPriority.DIAGNOSTICS)
async def _component_to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    cg.add(var.set_confirm_after_s(config[CONF_CONFIRM_AFTER].total_seconds))
    cg.add(var.set_revert_after_s(config[CONF_REVERT_AFTER].total_seconds))
    await cg.register_component(var, config)


# Options that other components set for older Zephyr releases
RENAMED_OPTIONS = {
    # Set by the socket component
    "CONFIG_NET_SOCKETS_POLL_MAX": "CONFIG_ZVFS_POLL_MAX",
    # Set by the time component
    "CONFIG_POSIX_CLOCK": "CONFIG_POSIX_TIMERS",
}

MAX_TXT_ENTRY_BYTES = 255


def txt_record(entries: list[tuple[str, str]]) -> str:
    """C string literals for DNS-SD TXT entries, each with its length byte."""
    parts = []
    for key, value in entries:
        entry = f"{key}={value}"
        length = len(entry.encode("utf-8"))
        if length > MAX_TXT_ENTRY_BYTES:
            raise EsphomeError(
                f"The mDNS TXT entry '{key}' is {length} bytes, the limit is {MAX_TXT_ENTRY_BYTES}"
            )
        parts.append(f'"\\{length:03o}" {cpp_string_escape(entry)}')
    return " ".join(parts)


def _mdns_to_code() -> None:
    """Advertise the API service with the Zephyr mDNS responder.

    Zephyr keeps DNS-SD records in flash, so the TXT text is fixed at build time.
    The MAC address is filled in at boot.
    """
    mdns_conf = CORE.config.get("mdns")
    api_conf = CORE.config.get("api")
    if mdns_conf is None or mdns_conf.get(CONF_DISABLED) or api_conf is None:
        return
    entries = []
    if friendly_name := CORE.friendly_name:
        entries.append(("friendly_name", friendly_name))
    entries += [
        ("version", esphome_version),
        ("mac", "0" * 12),
        ("platform", "IMXRT"),
        ("board", CORE.config[DOMAIN][CONF_BOARD]),
        ("network", "ethernet"),
        ("config_hash", f"{CORE.config_hash:08x}"),
    ]
    if CONF_ENCRYPTION in api_conf:
        entries.append(("api_encryption", "Noise_NNpsk0_25519_ChaChaPoly_SHA256"))
    cg.add_define("USE_IMXRT_MDNS")
    cg.add_define("IMXRT_MDNS_TXT", cg.RawExpression(txt_record(entries)))
    cg.add_define("IMXRT_MDNS_INSTANCE", CORE.name)
    cg.add_define("IMXRT_MDNS_PORT", api_conf[CONF_PORT])
    for option in ("MDNS_RESPONDER", "DNS_SD", "MDNS_RESPONDER_DNS_SD"):
        zephyr_add_prj_conf(option, True)


def _ota_to_code() -> None:
    """The ESPHome OTA backend writes the new image to the secondary slot."""
    if not any(ota.get("platform") == "esphome" for ota in CORE.config.get("ota", [])):
        return
    for option in (
        "FLASH",
        "FLASH_MAP",
        "STREAM_FLASH",
        "IMG_ERASE_PROGRESSIVELY",
        "PSA_CRYPTO",
        "MBEDTLS",
        "MBEDTLS_PLATFORM_NO_STD_FUNCTIONS",
        "PSA_WANT_ALG_MD5",
        "PSA_WANT_ALG_SHA_256",
    ):
        zephyr_add_prj_conf(option, True)
    # Keep sys_csrand_get on the TRNG instead of the PSA DRBG
    zephyr_add_prj_conf("HARDWARE_DEVICE_CS_GENERATOR", True)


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
