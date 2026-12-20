from pathlib import Path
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


def test_board_roots_from_config(framework, tmp_path):
    assert framework.board_roots({"board_root": str(tmp_path)}) == [
        str(tmp_path.resolve())
    ]


def test_board_roots_ignore_environment(framework, monkeypatch, tmp_path):
    monkeypatch.setenv("ESPHOME_IMXRT_BOARD_ROOT", str(tmp_path))
    assert framework.board_roots({}) == []


def test_modules_from_env(framework, monkeypatch):
    monkeypatch.setenv("ZEPHYR_MODULES", "/a;/b")
    assert framework.zephyr_modules({}) == ["/a", "/b"]


def test_zephyr_base_is_normalized(framework, monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    expected = Path(tmp_path.parent / "zephyr")
    assert framework.zephyr_base({"zephyr_base": "../zephyr"}) == expected
    assert (
        framework.zephyr_base({"zephyr_base": f"{tmp_path.parent}/x/../zephyr/"})
        == expected
    )
    assert (
        framework.zephyr_base({"zephyr_base": "rel//tree/."}) == tmp_path / "rel/tree"
    )


def test_build_env_exports_normalized_paths(framework, monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("ESPHOME_IMXRT_TOOLCHAIN_PATH", "/tools")
    monkeypatch.setenv("ZEPHYR_MODULES", "mods/a/;/abs/../b")
    env = framework._build_env({"zephyr_base": "tree/"})
    assert env["ZEPHYR_BASE"] == str(tmp_path / "tree")
    assert env["ZEPHYR_MODULES"] == f"{tmp_path}/mods/a;/b"


def test_normalized_base_does_not_make_build_stale(framework, tmp_path):
    (tmp_path / "CMakeCache.txt").write_text(f"ZEPHYR_BASE:PATH={tmp_path}/zephyr\n")
    base = framework.zephyr_base({"zephyr_base": f"{tmp_path}/other/../zephyr/"})
    assert not framework._is_stale(tmp_path, False, {"ZEPHYR_BASE": str(base)})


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


def flash_dts(slot0=0x1E8000, slot1=0x1E8000, erase=0x1000):
    return f"""
/ {{
	soc {{
		flash@0 {{
			erase-block-size = < {erase:#x} >; /* in board.dts:99 */
			partitions {{
				/* node '/soc/flash@0/partitions/partition@0' defined in board.dts:111 */
				boot_partition: partition@0 {{
					reg = < 0x0 0x20000 >;
				}};
				slot0_partition: partition@20000 {{
					label = "image-0";
					reg = < 0x20000 {slot0:#x} >;
				}};
				slot1_partition: partition@208000 {{
					label = "image-1";
					reg = < 0x208000 {slot1:#x} >;
				}};
			}};
		}};
	}};
}};
"""


@pytest.fixture
def write_dts(tmp_path):
    def write(text=None, **sizes):
        path = tmp_path / "zephyr.dts"
        path.write_text(text or flash_dts(**sizes))
        return path

    return write


@pytest.fixture
def dts(write_dts):
    return write_dts()


def test_slot_layout(devicetree, dts):
    assert devicetree.slot_layout(dts) == devicetree.SlotLayout(
        0x1E8000, 0x1E8000, 0x1000
    )


def test_slot_layout_without_slot_fails(devicetree, write_dts):
    with pytest.raises(EsphomeError):
        devicetree.slot_layout(write_dts("/ { };"))


def test_slot_layout_without_slot1_fails(devicetree, write_dts):
    text = flash_dts().replace("slot1_partition:", "other:")
    with pytest.raises(EsphomeError, match="slot1_partition"):
        devicetree.slot_layout(write_dts(text))


def test_slot_layout_missing_file_fails(devicetree, tmp_path):
    with pytest.raises(EsphomeError):
        devicetree.slot_layout(tmp_path / "missing.dts")


def test_slot_layout_erase_size_mismatch_fails(devicetree, write_dts):
    text = """
/ {
	flash@0 {
		erase-block-size = < 0x1000 >;
		slot0_partition: partition@0 { reg = < 0x0 0x10000 >; };
	};
	flash@1 {
		erase-block-size = < 0x10000 >;
		slot1_partition: partition@0 { reg = < 0x0 0x10000 >; };
	};
};
"""
    with pytest.raises(EsphomeError, match="erase"):
        devicetree.slot_layout(write_dts(text))


def test_parse_keeps_special_characters_in_strings(devicetree):
    text = r"""
/ {
	node: n@0 {
		a = "x;y", "z {w}";
		b = "/* not a comment */";
		c = "quote \" ; here";
		d = < 0x1 >; /* real comment; with { braces } */
	};
};
"""
    node = next(n for n in devicetree._parse(text) if n.labels == ["node"])
    assert node.props == {
        "a": '"x;y", "z {w}"',
        "b": '"/* not a comment */"',
        "c": r'"quote \" ; here"',
        "d": "< 0x1 >",
    }


def test_parse_nodes_without_labels(devicetree):
    text = "/dts-v1/;\n/ { soc { flash@0 { reg = < 0x0 0x10 >; }; }; };"
    nodes = devicetree._parse(text)
    assert [n.labels for n in nodes] == [[], [], [], []]
    flash = nodes[-1]
    assert flash.props == {"reg": "< 0x0 0x10 >"}
    assert flash.parent.parent.parent is nodes[0]


def test_parse_several_labels(devicetree):
    nodes = devicetree._parse("/ { a: b: node@0 { x = < 1 >; }; };")
    assert nodes[-1].labels == ["a", "b"]


def test_slot_found_without_label_on_flash(devicetree, write_dts):
    text = flash_dts().replace("slot0_partition:", "alias: slot0_partition:")
    assert devicetree.slot_layout(write_dts(text)).slot0_size == 0x1E8000


def test_two_cell_reg_is_rejected(devicetree, write_dts):
    text = flash_dts().replace("< 0x20000 0x1e8000 >", "< 0x0 0x20000 0x0 0x1e8000 >")
    with pytest.raises(EsphomeError):
        devicetree.slot_layout(write_dts(text))


@pytest.mark.parametrize(
    ("slot0", "slot1", "limit"),
    [
        (0x1E8000, 0x1E8000, 0x1E8000 - 2 * 0x1000),
        (0x1E8000, 0x1E9000, 0x1E8000 - 0x1000),
        (0x1E9000, 0x1E8000, 0x1E8000 - 2 * 0x1000),
        (0x1E8000, 0x100000, 0x100000 - 2 * 0x1000),
    ],
)
def test_image_size_limit_uses_both_slots(framework, write_dts, slot0, slot1, limit):
    assert framework.max_image_size(write_dts(slot0=slot0, slot1=slot1)) == limit


def test_image_size_check(framework, dts, tmp_path):
    limit = 0x1E8000 - 2 * 0x1000
    image = tmp_path / "image.bin"
    image.write_bytes(b"\0" * 16)
    framework.check_image_size(image, dts)
    with image.open("r+b") as file:
        file.truncate(limit + 1)
    with pytest.raises(EsphomeError):
        framework.check_image_size(image, dts)


def test_build_is_stale_when_inputs_change(framework, tmp_path):
    (tmp_path / "CMakeCache.txt").write_text(
        "BOARD:STRING=board\nBOARD_ROOT:UNINITIALIZED=/a;/b\nZEPHYR_BASE:PATH=/zephyr\n"
    )
    expected = {"BOARD": "board", "BOARD_ROOT": "/a;/b", "ZEPHYR_BASE": "/zephyr"}
    assert not framework._is_stale(tmp_path, False, expected)
    assert not framework._is_stale(tmp_path, False, {**expected, "CROSS_COMPILE": ""})
    assert framework._is_stale(tmp_path, True, expected)
    assert framework._is_stale(tmp_path, False, {**expected, "BOARD": "other"})
    assert framework._is_stale(tmp_path, False, {**expected, "ZEPHYR_BASE": "/new"})
    assert framework._is_stale(tmp_path / "missing", False, expected)


CMAKE_LISTS = """\
cmake_minimum_required(VERSION 3.20.0)

set(Zephyr_DIR "$ENV{ZEPHYR_BASE}/share/zephyr-package/cmake/")

set(EXTRA_ZEPHYR_MODULES "/mods/a")

set(ESPHOME_LIBRARY_DEFINES "-DUSE_IMXRT;-DNAME=\\"x\\"")

find_package(Zephyr REQUIRED)

project(board)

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
        patch.object(CORE, "name", "board"),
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
