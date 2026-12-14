"""Tools for voxel-cloud LED installations.

view  Show DDP frames on the LEDs at their 3D positions in a browser.
"""

import argparse
import asyncio
from pathlib import Path

from voxel_cloud import viewer


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="voxel-cloud",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    sub = parser.add_subparsers(dest="command", required=True)
    view = sub.add_parser(
        "view", help="show DDP frames on the 3D positions in a browser"
    )
    view.add_argument("positions", type=Path, help="positions JSON file")
    view.add_argument(
        "--bind",
        default="127.0.0.1",
        help="address for HTTP and DDP (default: %(default)s)",
    )
    view.add_argument(
        "--http-port", type=int, default=8080, help="(default: %(default)s)"
    )
    view.add_argument(
        "--ddp-port", type=int, default=4048, help="(default: %(default)s)"
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    args = parse_args(argv)
    if args.command == "view":
        try:
            asyncio.run(
                viewer.serve(args.positions, args.bind, args.http_port, args.ddp_port)
            )
        except KeyboardInterrupt:
            pass
