import socket
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from esphome.core import CORE, EsphomeError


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
    monkeypatch.delenv("ESPHOME_IMXRT_TOOLCHAIN_PATH", raising=False)
    monkeypatch.delenv("ZEPHYR_TOOLCHAIN_VARIANT", raising=False)
    with pytest.raises(EsphomeError):
        framework._build_env({})


def test_build_env_uses_cross_compile(framework, monkeypatch, tmp_path):
    monkeypatch.setenv("ZEPHYR_BASE", str(tmp_path))
    monkeypatch.setenv("ESPHOME_IMXRT_TOOLCHAIN_PATH", "/tools")
    monkeypatch.setenv("ESPHOME_IMXRT_BUILD_PYTHONPATH", "/py")
    env = framework._build_env({})
    assert env["ZEPHYR_TOOLCHAIN_VARIANT"] == "cross-compile"
    assert env["CROSS_COMPILE"] == "/tools/bin/arm-none-eabi-"
    assert env["PYTHONPATH"] == "/py"


DEVICETREE = """
/ {
	soc {
		flash@0 {
			erase-block-size = < 0x1000 >; /* in board.dts:99 */
			partitions {
				/* node '/soc/flash@0/partitions/partition@0' defined in board.dts:111 */
				boot_partition: partition@0 {
					reg = < 0x0 0x20000 >;
				};
				slot0_partition: partition@20000 {
					label = "image-0";
					reg = < 0x20000 0x1e8000 >;
				};
			};
		};
	};
};
"""


@pytest.fixture
def dts(tmp_path):
    path = tmp_path / "zephyr.dts"
    path.write_text(DEVICETREE)
    return path


def test_slot_layout(devicetree, dts):
    assert devicetree.slot_layout(dts) == (0x1E8000, 0x1000)


def test_slot_layout_without_slot_fails(devicetree, tmp_path):
    dts = tmp_path / "zephyr.dts"
    dts.write_text("/ { };")
    with pytest.raises(EsphomeError):
        devicetree.slot_layout(dts)


def test_image_size_limit(framework, dts, tmp_path):
    limit = 0x1E8000 - 2 * 0x1000
    assert framework.max_image_size(dts) == limit
    image = tmp_path / "image.bin"
    image.write_bytes(b"\0" * 16)
    framework.check_image_size(image, dts)
    with image.open("r+b") as file:
        file.truncate(limit + 1)
    with pytest.raises(EsphomeError):
        framework.check_image_size(image, dts)


def test_build_is_stale_when_inputs_change(framework, tmp_path):
    (tmp_path / "CMakeCache.txt").write_text(
        "BOARD:STRING=hub\nBOARD_ROOT:UNINITIALIZED=/a;/b\n"
        "ZEPHYR_TOOLCHAIN_VARIANT:STRING=cross-compile\n"
    )
    args = ("hub", ["/a", "/b"], "cross-compile")
    assert not framework._is_stale(tmp_path, False, *args)
    assert framework._is_stale(tmp_path, True, *args)
    assert framework._is_stale(tmp_path, False, "other", ["/a", "/b"], "cross-compile")
    assert framework._is_stale(tmp_path, False, "hub", ["/a"], "cross-compile")
    assert framework._is_stale(tmp_path, False, "hub", ["/a", "/b"], "gnuarmemb")
    assert framework._is_stale(tmp_path / "missing", False, "hub", [], "cross-compile")


CMAKE_LISTS = """\
cmake_minimum_required(VERSION 3.20.0)

set(Zephyr_DIR "$ENV{ZEPHYR_BASE}/share/zephyr-package/cmake/")

set(EXTRA_ZEPHYR_MODULES "/mods/a")

set(ESPHOME_LIBRARY_DEFINES "-DUSE_IMXRT;-DNAME=\\"x\\"")

find_package(Zephyr REQUIRED)

project(hub)

file(GLOB_RECURSE APP_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/../src/*.cpp" "${CMAKE_CURRENT_LIST_DIR}/../src/*.c")

target_sources(app PRIVATE ${APP_SOURCES})
target_include_directories(app PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../src")
target_include_directories(app PRIVATE "/compat")

target_compile_options(app PRIVATE
  "-DUSE_IMXRT"
  "-DNAME=\\"x\\""
)

set_source_files_properties(${APP_SOURCES} PROPERTIES
  COMPILE_OPTIONS "-Wno-unused"
)

zephyr_ld_options(
  "-Wl,--gc-sections"
)
"""


def test_generate_cmake_lists(framework):
    written = {}
    flags = [["-DUSE_IMXRT", '-DNAME="x"', "-Wno-unused", "-Wl,--gc-sections"]]

    def write(path, text):
        written[path] = text
        return True

    with (
        patch.object(framework, "lex_cmake_build_flags", return_value=flags),
        patch.object(framework, "write_file_if_changed", side_effect=write),
        patch.object(framework, "COMPAT_DIR", Path("/compat")),
        patch.object(CORE, "name", "hub"),
        patch.object(type(CORE), "platformio_libraries", {}, create=True),
        patch.object(
            CORE, "relative_build_path", side_effect=lambda *p: Path("/b").joinpath(*p)
        ),
        patch(
            "esphome.components.zephyr.library.generate_zephyr_modules",
            return_value=[Path("/mods/a")],
        ),
    ):
        assert framework._generate_cmake_lists()
    assert written == {Path("/b/zephyr/CMakeLists.txt"): CMAKE_LISTS}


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
    }
    with pytest.raises(cv.Invalid):
        imxrt._final_validate(config)
    config["revert_after"] = TimePeriod(seconds=300)
    imxrt._final_validate(config)


def test_renamed_options(imxrt):
    prj_conf = {
        "CONFIG_NET_SOCKETS_POLL_MAX": (8, True),
        "CONFIG_POSIX_CLOCK": (True, True),
        "CONFIG_CPP": (True, True),
    }
    assert imxrt.rename_options(prj_conf) == {
        "CONFIG_ZVFS_POLL_MAX": (8, True),
        "CONFIG_POSIX_TIMERS": (True, True),
        "CONFIG_CPP": (True, True),
    }


def test_txt_record_escapes_and_prefixes_length(imxrt):
    record = imxrt.txt_record([("friendly_name", 'A "B" \\ \u00e4')])
    assert record == ('"\\030" "friendly_name=A \\042B\\042 \\134 \\303\\244"')


def test_txt_record_joins_entries(imxrt):
    assert imxrt.txt_record([("a", "b"), ("c", "d")]) == '"\\003" "a=b" "\\003" "c=d"'


def test_txt_record_rejects_long_entry(imxrt):
    imxrt.txt_record([("k", "v" * 253)])
    with pytest.raises(EsphomeError, match="'k' is 256 bytes"):
        imxrt.txt_record([("k", "v" * 254)])


def test_txt_record_counts_bytes_not_characters(imxrt):
    with pytest.raises(EsphomeError):
        imxrt.txt_record([("k", "\u00e4" * 127)])
