"""Tools for voxel-cloud LED installations.

  calibrate  Find the LED positions from calibration videos. With the
             OpenCamera Sensors files next to the videos, z points up and y
             points to magnetic north.
  view       Show DDP frames on the LEDs at their 3D positions in a browser.
  upload     Write the positions to a device. Gaps along the strip are filled in.

The API key for upload comes from --api-key or VOXEL_CLOUD_API_KEY.
"""

import argparse
import asyncio
import json
import os
import sys
from pathlib import Path

from bean.voxel_cloud import positions, upload, viewer

KEY_ENV = "VOXEL_CLOUD_API_KEY"


PROG = "bean voxel-cloud"


def add_command(
    subparsers: "argparse._SubParsersAction[argparse.ArgumentParser]",
) -> None:
    parser = subparsers.add_parser(
        "voxel-cloud",
        help="Calibrate and preview volumetric LED strips",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.set_defaults(run=run)
    sub = parser.add_subparsers(dest="command", required=True)
    cal = sub.add_parser("calibrate", help="find the LED positions from videos")
    cal.add_argument("videos", type=Path, nargs="+", help="calibration videos")
    cal.add_argument(
        "-o", "--output", type=Path, required=True, help="positions JSON file"
    )
    cal.add_argument(
        "--num-leds", type=int, required=True, help="LEDs in the calibration pattern"
    )
    cal.add_argument(
        "--spacing",
        type=float,
        default=0.03,
        help="LED spacing in meters (default: %(default)s)",
    )
    cal.add_argument(
        "--slot-ms",
        type=float,
        default=100,
        help="pattern slot duration (default: %(default)s)",
    )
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
    up = sub.add_parser("upload", help="write the positions to a device")
    up.add_argument("positions", type=Path, help="positions JSON file")
    up.add_argument("host", help="device address")
    up.add_argument("--port", type=int, default=6053, help="(default: %(default)s)")
    up.add_argument(
        "--api-key", default=os.environ.get(KEY_ENV), help=f"(default: ${KEY_ENV})"
    )
    up.add_argument(
        "--num-leds",
        type=int,
        help="LEDs to fill in (default: up to the last known one)",
    )


def run(args: argparse.Namespace) -> int:
    if args.command == "calibrate":
        from bean.voxel_cloud.calibrate import calibrate, pattern

        if args.num_leds > pattern.MAX_LEDS:
            print(
                f"{PROG}: error: the calibration pattern supports at most "
                + f"{pattern.MAX_LEDS} LEDs",
                file=sys.stderr,
            )
            return 2
        try:
            found = calibrate(
                args.videos,
                args.num_leds,
                args.spacing,
                args.slot_ms / 1000,
                lambda msg: print(msg, flush=True),
            )
        except (OSError, ValueError) as err:
            print(f"{PROG}: error: {err}", file=sys.stderr)
            return 1
        args.output.write_text(
            json.dumps(
                {"max_spacing_m": args.spacing, "positions": positions.to_json(found)}
            )
        )
        missing = sorted(set(range(args.num_leds)) - set(found))
        print(f"Wrote {args.output}, {len(missing)} LEDs missing: {missing}")
    elif args.command == "view":
        try:
            asyncio.run(
                viewer.serve(args.positions, args.bind, args.http_port, args.ddp_port)
            )
        except KeyboardInterrupt:
            pass
        except OSError as err:
            print(f"{PROG}: error: {err}", file=sys.stderr)
            return 1
    elif args.command == "upload":
        try:
            known = positions.load(args.positions)
        except (OSError, ValueError, KeyError, IndexError) as err:
            print(
                f"{PROG}: error: cannot read {args.positions}: {err}", file=sys.stderr
            )
            return 1
        count = (
            args.num_leds if args.num_leds is not None else max(known, default=-1) + 1
        )
        filled = positions.fill_gaps(known, count)
        try:
            asyncio.run(upload.upload(args.host, args.port, args.api_key, filled))
        except (upload.UploadError, OSError) as err:
            print(f"{PROG}: error: {err}", file=sys.stderr)
            return 1
        print(
            f"Uploaded {len(filled)} positions, "
            + f"{len(filled.keys() - known.keys())} of them filled in"
        )
    return 0
