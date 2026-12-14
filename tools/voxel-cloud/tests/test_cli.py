from pathlib import Path

from voxel_cloud import cli


def test_view_defaults() -> None:
    args = cli.parse_args(["view", "p.json"])
    assert args.positions == Path("p.json")
    assert (args.bind, args.http_port, args.ddp_port) == ("127.0.0.1", 8080, 4048)
