"""Tools for the SureFlap iHB v2 board.

  recover      Talk to the MCUboot serial recovery: echo, list, upload, reset.
  flash-image  Build and check the first-flash image for a SOIC clip programmer.

Firmware updates over the air use "bean provision upload".
"""

import argparse
import sys
from pathlib import Path

import serial  # type: ignore[import-untyped]

from bean.ihb_v2 import image, smp

GROUP = "ihb-v2"
BAUD = 115200


def cmd_recover(args: argparse.Namespace) -> int:
    if args.action == "upload" and not args.argument:
        print("Error: upload needs an image file", file=sys.stderr)
        return 2
    try:
        with serial.Serial(args.port, BAUD, timeout=0.2) as port:
            port.reset_input_buffer()
            client = smp.Smp(port)
            match args.action:
                case "echo":
                    print(client.echo(args.argument or "ping"))
                case "list":
                    print(client.list_images())
                case "reset":
                    print(client.reset())
                case "upload":
                    client.upload(Path(args.argument))
    except (serial.SerialException, smp.SmpError, OSError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    return 0


def cmd_flash_image(args: argparse.Namespace) -> int:
    boot = args.mcuboot.read_bytes()
    app = args.app.read_bytes()
    try:
        flash = image.build_image(boot, app, args.app_offset)
    except image.ImageError as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    args.output.write_bytes(flash)
    print(f"{args.output}: {len(flash)} bytes, app at 0x{args.app_offset:x}")

    report = image.Report()
    image.check_boot(boot, report)
    image.check_app(app, report, slot=args.app_offset)
    if len(flash) > image.VENDOR_CONFIG_OFFSET:
        report.fail("the image reaches into the vendor-config partition")
    for note in report.notes:
        print("ok  ", note)
    for problem in report.problems:
        print("FAIL", problem)
    print(f"{len(report.problems)} problem(s)")
    print(
        f"Write only flash offsets 0x0 to 0x{len(flash) - 1:x} ({len(flash)} bytes). "
        "Do not erase the whole chip."
    )
    print(
        f"The vendor-config partition at 0x{image.VENDOR_CONFIG_OFFSET:x} to "
        f"0x{image.VENDOR_CONFIG_OFFSET + image.VENDOR_CONFIG_SIZE - 1:x} holds "
        "board specific data that cannot be restored."
    )
    return 1 if report.problems else 0


def hex_int(text: str) -> int:
    return int(text, 0)


def add_command(
    subparsers: "argparse._SubParsersAction[argparse.ArgumentParser]",
) -> None:
    parser = subparsers.add_parser(GROUP, help=__doc__, description=__doc__)
    commands = parser.add_subparsers(
        dest="ihb_v2_tool", required=True, metavar="command"
    )

    recover = commands.add_parser("recover", help="Use the MCUboot serial recovery")
    recover.add_argument("action", choices=["echo", "list", "upload", "reset"])
    recover.add_argument(
        "argument", nargs="?", help="Text for echo or the image file for upload"
    )
    recover.add_argument("--port", default="/dev/ttyUSB0")
    recover.set_defaults(run=cmd_recover)

    flash = commands.add_parser(
        "flash-image", help="Build and check the first-flash image"
    )
    flash.add_argument("mcuboot", type=Path, help="MCUboot binary (zephyr.bin)")
    flash.add_argument("app", type=Path, help="Signed app image (firmware.ota.bin)")
    flash.add_argument("output", type=Path, help="Image to write at flash offset 0")
    flash.add_argument("--app-offset", type=hex_int, default=image.APP_OFFSET)
    flash.set_defaults(run=cmd_flash_image)
