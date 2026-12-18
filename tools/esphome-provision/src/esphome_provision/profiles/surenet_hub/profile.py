"""The SureNet hub profile. The device is provisioned later with its own commands."""

import argparse
from typing import Any

from esphome_provision.api import SessionFactory
from esphome_provision.common import ProvisionError
from esphome_provision.flasher import ChipInfo, Preflight
from esphome_provision.profiles.surenet_hub import commands

CHIP = "ESP32-C6"


class SureNetHubProfile:
    name: str = "surenet-hub"
    project_name: bytes = b"siku2.surenet-hub"
    efuse_names: tuple[str, ...] = ()
    install_options: tuple[str, ...] = ()

    def add_install_arguments(self, parser: argparse._ArgumentGroup) -> None:
        del parser

    def backup_name(self, args: argparse.Namespace) -> str | None:
        del args
        return None

    def resume_arguments(self, args: argparse.Namespace) -> list[str]:
        del args
        return []

    def check_firmware(self, data: bytes, args: argparse.Namespace) -> None:
        del data, args

    def check_chip(self, chip: ChipInfo) -> None:
        if chip.chip.label != CHIP:
            raise ProvisionError(f"The chip is an {chip.chip.label}, not an {CHIP}")

    def check_device(self, pre: Preflight, args: argparse.Namespace) -> None:
        del pre, args

    def prepare(
        self, image: bytes, args: argparse.Namespace, secrets: dict[str, str]
    ) -> None:
        del image, args, secrets

    async def provision(
        self, factory: SessionFactory, context: Any, args: argparse.Namespace
    ) -> None:
        del factory, context, args

    def add_subcommands(
        self, subparsers: "argparse._SubParsersAction[argparse.ArgumentParser]"
    ) -> None:
        commands.add_subcommands(subparsers)
