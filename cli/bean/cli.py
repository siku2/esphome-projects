"""The `bean` command line interface."""

import argparse
import sys
from collections.abc import Callable, Sequence

from bean import sniff
from bean.hub import cli as hub
from bean.provision import cli as provision
from bean.sim import cli as sim
from bean.voxel_cloud import cli as voxel_cloud


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="bean", description="Tools for the ESPHome projects in this repository."
    )
    commands = parser.add_subparsers(dest="tool", required=True, metavar="tool")
    hub.add_command(commands)
    sim.add_command(commands)
    provision.add_command(commands)
    sniff.add_command(commands)
    voxel_cloud.add_command(commands)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    own = list(sys.argv[1:] if argv is None else argv)
    extra: list[str] = []
    if own[:1] == ["sim"]:
        own, extra = sim.split_extra(own)
    args = build_parser().parse_args(own)
    args.extra = extra
    run: Callable[[argparse.Namespace], int] = args.run
    return run(args)
