from pathlib import Path

import pytest

from bean.cli import build_parser, main


def test_view_defaults() -> None:
    args = build_parser().parse_args(["voxel-cloud", "view", "p.json"])
    assert args.positions == Path("p.json")
    assert (args.bind, args.http_port, args.ddp_port) == ("127.0.0.1", 8080, 4048)


def test_calibrate_defaults() -> None:
    args = build_parser().parse_args(
        [
            "voxel-cloud",
            "calibrate",
            "a.mp4",
            "b.mp4",
            "-o",
            "p.json",
            "--num-leds",
            "666",
        ]
    )
    assert args.videos == [Path("a.mp4"), Path("b.mp4")]
    assert (args.output, args.num_leds, args.spacing, args.slot_ms) == (
        Path("p.json"),
        666,
        0.03,
        100,
    )


def test_calibrate_rejects_more_leds_than_the_pattern_holds(
    capsys: pytest.CaptureFixture[str],
) -> None:
    assert (
        main(
            ["voxel-cloud", "calibrate", "a.mp4", "-o", "p.json", "--num-leds", "2049"]
        )
        == 2
    )
    assert "at most 2048 LEDs" in capsys.readouterr().err
