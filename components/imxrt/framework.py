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
    CONF_DEVICETREE_OVERLAY,
    CONF_MODULES,
    CONF_TOOLCHAIN_PATH,
    CONF_ZEPHYR_BASE,
    ENV_BOARD_ROOT,
    ENV_BUILD_PYTHONPATH,
    ENV_MODULES,
    ENV_TOOLCHAIN_PATH,
    ENV_ZEPHYR_BASE,
)
from .devicetree import slot_layout

_LOGGER = logging.getLogger(__name__)


COMPAT_DIR = Path(__file__).parent / "compat"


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
    return Path(base)


def zephyr_modules(config: ConfigType) -> list[str]:
    if CONF_MODULES in config:
        return [str(Path(m).resolve()) for m in config[CONF_MODULES]]
    return [m for m in os.environ.get(ENV_MODULES, "").split(";") if m]


def board_roots(config: ConfigType) -> list[str]:
    roots = _as_list(config.get(CONF_BOARD_ROOT))
    if not roots:
        roots = [r for r in os.environ.get(ENV_BOARD_ROOT, "").split(os.pathsep) if r]
    return [str(Path(r).resolve()) for r in roots]


def devicetree_overlays(config: ConfigType) -> list[str]:
    return [str(Path(f).resolve()) for f in config.get(CONF_DEVICETREE_OVERLAY, [])]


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
        f'target_include_directories(app PRIVATE "{COMPAT_DIR.as_posix()}")',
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


def max_image_size(devicetree: Path) -> int:
    """Swap using offset keeps the image one sector in and gives the trailer one sector."""
    slot_size, sector_size = slot_layout(devicetree)
    return slot_size - 2 * sector_size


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


def _is_stale(
    out: Path,
    cmake_lists_changed: bool,
    board: str,
    roots: list[str],
    overlays: list[str],
    toolchain_variant: str,
) -> bool:
    cached = _cached_cmake_values(out / "CMakeCache.txt")
    return (
        cmake_lists_changed
        or cached.get("BOARD") != board
        or cached.get("BOARD_ROOT", "") != ";".join(roots)
        or cached.get("EXTRA_DTC_OVERLAY_FILE", "") != ";".join(overlays)
        or cached.get("ZEPHYR_TOOLCHAIN_VARIANT") != toolchain_variant
    )


def compile_firmware(config: ConfigType) -> None:
    env = _build_env(config)
    cmake_lists_changed = _generate_cmake_lists()
    out = build_dir()
    source_dir = CORE.relative_build_path("zephyr")
    roots = board_roots(config)
    overlays = devicetree_overlays(config)

    if out.is_dir() and _is_stale(
        out,
        cmake_lists_changed,
        config[CONF_BOARD],
        roots,
        overlays,
        env.get("ZEPHYR_TOOLCHAIN_VARIANT", ""),
    ):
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
        f"-DUSER_CACHE_DIR={out.parent / '.zephyr-cache'}",
    ]
    if roots:
        configure.append(f"-DBOARD_ROOT={';'.join(roots)}")
    if overlays:
        configure.append(f"-DEXTRA_DTC_OVERLAY_FILE={';'.join(overlays)}")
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
