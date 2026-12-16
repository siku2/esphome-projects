#!/usr/bin/env python3
"""Builds the first-flash image that starts at flash offset 0."""

import argparse

ap = argparse.ArgumentParser()
ap.add_argument("mcuboot")
ap.add_argument("app")
ap.add_argument("out")
ap.add_argument("--app-offset", type=lambda x: int(x, 0), default=0x20000)
a = ap.parse_args()
boot = open(a.mcuboot, "rb").read()
app = open(a.app, "rb").read()
if len(boot) > a.app_offset:
    raise SystemExit("mcuboot does not fit before the app slot")
image = boot + b"\xff" * (a.app_offset - len(boot)) + app
open(a.out, "wb").write(image)
print("%s: %d bytes, app at 0x%x" % (a.out, len(image), a.app_offset))
