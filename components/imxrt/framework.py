"""Build with a Zephyr tree, modules and toolchain supplied from outside."""

import logging
import os
import re
import shutil
from pathlib import Path

import esphome.config_validation as cv
from esphome.const import CONF_BOARD
from esphome.const import __version__ as esphome_version
from esphome.core import CORE, EsphomeError
from esphome.framework_helpers import (
    cmake_escape,
    get_cmake_compile_flags,
    get_cmake_link_flags,
    lex_cmake_build_flags,
    quote_cmake_args,
    run_command_ok,
)
from esphome.helpers import rmtree, write_file_if_changed
from esphome.types import ConfigType

from .const import (
    CONF_BOARD_ROOT,
    CONF_MCUBOOT,
    CONF_MODULES,
    CONF_TOOLCHAIN_PATH,
    CONF_ZEPHYR_BASE,
    ENV_BUILD_PYTHONPATH,
    ENV_MODULES,
    ENV_TOOLCHAIN_PATH,
    ENV_ZEPHYR_BASE,
)
from .devicetree import slot_layout

_LOGGER = logging.getLogger(__name__)


def _as_list(value: str | Path | list[str] | list[Path] | None) -> list[str]:
    if value is None:
        return []
    return [value] if isinstance(value, (str, Path)) else list(value)


def _configured_zephyr_base(config: ConfigType) -> str | None:
    return config.get(CONF_ZEPHYR_BASE) or os.environ.get(ENV_ZEPHYR_BASE)


def zephyr_base(config: ConfigType) -> Path:
    base = _configured_zephyr_base(config)
    if not base:
        raise EsphomeError(
            f"No Zephyr tree. Set {ENV_ZEPHYR_BASE} or '{CONF_ZEPHYR_BASE}' in the imxrt block."
        )
    # CMake stores the normalized absolute path, so compare and export that
    return Path(os.path.abspath(base))


def zephyr_modules(config: ConfigType) -> list[str]:
    if CONF_MODULES in config:
        return [str(Path(m).resolve()) for m in config[CONF_MODULES]]
    return [os.path.abspath(m) for m in os.environ.get(ENV_MODULES, "").split(";") if m]


def board_roots(config: ConfigType) -> list[str]:
    return [str(Path(r).resolve()) for r in _as_list(config.get(CONF_BOARD_ROOT))]


def zephyr_version(config: ConfigType, default: cv.Version) -> cv.Version:
    """The version of the Zephyr tree, or the default when no tree is given."""
    base = _configured_zephyr_base(config)
    if not base:
        return default
    try:
        text = (Path(base) / "VERSION").read_text(encoding="utf-8")
    except OSError:
        return default
    fields = dict(re.findall(r"^(\w+)\s*=\s*(\d+)", text, re.MULTILINE))
    try:
        return cv.Version(
            int(fields["VERSION_MAJOR"]),
            int(fields["VERSION_MINOR"]),
            int(fields["PATCHLEVEL"]),
        )
    except KeyError:
        return default


def image_version() -> str:
    """MCUboot version of the image, from the ESPHome version and the config hash.

    imgtool keeps the major and minor numbers in one byte each, so the year is
    shortened to two digits. The config hash is the build number.
    """
    year, month, patch = (int(p) for p in re.findall(r"\d+", esphome_version)[:3])
    return f"{year % 100}.{month}.{patch}+{CORE.config_hash}"


def _build_env(config: ConfigType) -> dict[str, str]:
    env = os.environ.copy()
    env["ZEPHYR_BASE"] = str(zephyr_base(config))
    if modules := zephyr_modules(config):
        env["ZEPHYR_MODULES"] = ";".join(modules)
    toolchain = config.get(CONF_TOOLCHAIN_PATH) or env.get(ENV_TOOLCHAIN_PATH)
    if toolchain:
        env["ZEPHYR_TOOLCHAIN_VARIANT"] = "cross-compile"
        env["CROSS_COMPILE"] = f"{toolchain}/bin/arm-none-eabi-"
        env["CROSS_COMPILE_TOOLCHAIN_PATH"] = str(toolchain)
    elif "ZEPHYR_TOOLCHAIN_VARIANT" not in env:
        raise EsphomeError(
            f"No toolchain. Set {ENV_TOOLCHAIN_PATH} or '{CONF_TOOLCHAIN_PATH}' in the imxrt block."
        )
    if pythonpath := env.get(ENV_BUILD_PYTHONPATH):
        env["PYTHONPATH"] = pythonpath
    return env


def _generate_cmake_lists() -> bool:
    entries = lex_cmake_build_flags("imxrt")
    compile_flags = get_cmake_compile_flags(entries)
    link_flags = get_cmake_link_flags(entries)

    from esphome.components.zephyr.library import DEFINES_VAR, generate_zephyr_modules

    module_dirs = generate_zephyr_modules(list(CORE.platformio_libraries.values()))
    defines = [flag for flag in compile_flags if flag.startswith("-D")]
    options = [flag for flag in compile_flags if not flag.startswith("-D")]

    lines = [
        "cmake_minimum_required(VERSION 3.20.0)",
        "",
        'set(Zephyr_DIR "$ENV{ZEPHYR_BASE}/share/zephyr-package/cmake/")',
        "",
    ]
    if module_dirs:
        modules = ";".join(str(d).replace("\\", "/") for d in module_dirs)
        lines += [f'set(EXTRA_ZEPHYR_MODULES "{modules}")', ""]
        if defines:
            escaped = ";".join(cmake_escape(flag) for flag in defines)
            lines += [f'set({DEFINES_VAR} "{escaped}")', ""]
    lines += [
        "find_package(Zephyr REQUIRED)",
        "",
        f"project({CORE.name})",
        "",
        'file(GLOB_RECURSE APP_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/../src/*.cpp" "${CMAKE_CURRENT_LIST_DIR}/../src/*.c")',
        "",
        "target_sources(app PRIVATE ${APP_SOURCES})",
        'target_include_directories(app PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../src")',
    ]
    if defines:
        lines += [
            "",
            "target_compile_options(app PRIVATE",
            *[f"  {arg}" for arg in quote_cmake_args(defines)],
            ")",
        ]
    if options:
        lines += [
            "",
            "set_source_files_properties(${APP_SOURCES} PROPERTIES",
            f'  COMPILE_OPTIONS "{";".join(cmake_escape(flag) for flag in options)}"',
            ")",
        ]
    if link_flags:
        lines += [
            "",
            "zephyr_ld_options(",
            *[f"  {arg}" for arg in quote_cmake_args(link_flags)],
            ")",
        ]
    return write_file_if_changed(
        CORE.relative_build_path("zephyr", "CMakeLists.txt"),
        "\n".join(lines) + "\n",
    )


def build_dir() -> Path:
    return CORE.relative_pioenvs_path(CORE.name)


def signed_image_path() -> Path:
    return build_dir() / "zephyr" / "zephyr.signed.bin"


def firmware_image_path() -> Path:
    return build_dir() / "firmware.bin"


def ota_image_path() -> Path:
    return CORE.relative_build_path("build", "firmware.ota.bin")


def factory_image_path() -> Path:
    return CORE.relative_build_path("build", "firmware.factory.bin")


def factory_image(mcuboot: bytes, app: bytes, devicetree: Path) -> bytes:
    """A flash image from offset 0 with MCUboot and the signed app in slot 0."""
    layout = slot_layout(devicetree)
    if len(mcuboot) > layout.slot0_offset:
        raise EsphomeError(
            f"MCUboot is {len(mcuboot)} bytes, but slot 0 starts at {layout.slot0_offset}."
        )
    padding = b"\xff" * (layout.slot0_offset - len(mcuboot))
    return mcuboot + padding + app


def create_output_images(config: ConfigType) -> None:
    """Write the ESPHome build outputs next to the other platforms."""
    signed = firmware_image_path()
    ota = ota_image_path()
    ota.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(signed, ota)
    if CONF_MCUBOOT not in config:
        _LOGGER.warning(
            "No MCUboot image configured, the factory image is the OTA image"
        )
        shutil.copy2(signed, factory_image_path())
        return
    dts = build_dir() / "zephyr" / "zephyr.dts"
    factory_image_path().write_bytes(
        factory_image(Path(config[CONF_MCUBOOT]).read_bytes(), signed.read_bytes(), dts)
    )


def max_image_size(devicetree: Path) -> int:
    """The largest image MCUboot swap using offset accepts.

    The trailer takes one sector in each slot. The secondary slot also needs one
    padding sector for the offset. OTA writes the secondary slot, so the smaller
    of the two limits applies.
    """
    layout = slot_layout(devicetree)
    return min(
        layout.slot0_size - layout.erase_size,
        layout.slot1_size - 2 * layout.erase_size,
    )


def check_image_size(image: Path, devicetree: Path) -> None:
    size = image.stat().st_size
    limit = max_image_size(devicetree)
    if size > limit:
        raise EsphomeError(
            f"The image is {size} bytes, but MCUboot can swap in at most {limit} bytes."
        )
    _LOGGER.info("Application image: %d of %d bytes MCUboot can swap in", size, limit)


def _cached_cmake_values(cache: Path) -> dict[str, str]:
    try:
        lines = cache.read_text(encoding="utf-8").splitlines()
    except OSError:
        return {}
    return {
        match.group(1): match.group(2)
        for line in lines
        if (match := re.match(r"(\w+):\w+=(.*)", line))
    }


def _is_stale(out: Path, cmake_lists_changed: bool, expected: dict[str, str]) -> bool:
    cached = _cached_cmake_values(out / "CMakeCache.txt")
    return cmake_lists_changed or any(
        cached.get(key, "") != value for key, value in expected.items()
    )


def compile_firmware(config: ConfigType) -> None:
    env = _build_env(config)
    cmake_lists_changed = _generate_cmake_lists()
    out = build_dir()
    source_dir = CORE.relative_build_path("zephyr")
    roots = board_roots(config)

    expected = {
        "BOARD": config[CONF_BOARD],
        "BOARD_ROOT": ";".join(roots),
        "ZEPHYR_BASE": env["ZEPHYR_BASE"],
        "ZEPHYR_MODULES": env.get("ZEPHYR_MODULES", ""),
        "ZEPHYR_TOOLCHAIN_VARIANT": env.get("ZEPHYR_TOOLCHAIN_VARIANT", ""),
        "CROSS_COMPILE": env.get("CROSS_COMPILE", ""),
        "MBEDTLS_FATAL_WARNINGS": "OFF",
        "TF_PSA_CRYPTO_FATAL_WARNINGS": "OFF",
    }
    if out.is_dir() and _is_stale(out, cmake_lists_changed, expected):
        _LOGGER.info("Build inputs changed, cleaning %s", out)
        rmtree(out)

    configure = [
        "cmake",
        "-GNinja",
        "-S",
        str(source_dir),
        "-B",
        str(out),
        f"-DBOARD={config[CONF_BOARD]}",
        "-DCMAKE_BUILD_TYPE=MinSizeRel",
        "-DTOOLCHAIN_HAS_GLIBCXX=ON",
        # GCC 15 reports an array bounds warning in the Mbed TLS GCM code
        "-DMBEDTLS_FATAL_WARNINGS=OFF",
        "-DTF_PSA_CRYPTO_FATAL_WARNINGS=OFF",
        f"-DUSER_CACHE_DIR={out.parent / '.zephyr-cache'}",
    ]
    if roots:
        configure.append(f"-DBOARD_ROOT={';'.join(roots)}")
    if not (out / "build.ninja").is_file() and not run_command_ok(
        configure, env=env, stream_output=True
    ):
        raise EsphomeError("Zephyr configure failed")
    if not run_command_ok(["ninja", "-C", str(out)], env=env, stream_output=True):
        raise EsphomeError("Zephyr build failed")

    signed = signed_image_path()
    if not signed.is_file():
        raise EsphomeError(f"{signed} was not produced")
    check_image_size(signed, build_dir() / "zephyr" / "zephyr.dts")
    shutil.copy2(signed, firmware_image_path())
    create_output_images(config)
