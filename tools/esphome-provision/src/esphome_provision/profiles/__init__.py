"""Device profiles. A profile adds project specific checks and provisioning steps."""

import argparse
from typing import Any, Protocol

from esphome_provision.api import SessionFactory
from esphome_provision.common import ProvisionError
from esphome_provision.flasher import ChipInfo, Preflight


class Profile(Protocol):
    name: str
    project_name: bytes
    efuse_names: tuple[str, ...]
    install_options: tuple[str, ...]

    def add_install_arguments(self, parser: argparse._ArgumentGroup) -> None: ...

    def backup_name(self, args: argparse.Namespace) -> str | None: ...

    def resume_arguments(self, args: argparse.Namespace) -> list[str]: ...

    def check_firmware(self, data: bytes, args: argparse.Namespace) -> None: ...

    def check_chip(self, chip: ChipInfo) -> None: ...

    def check_device(self, pre: Preflight, args: argparse.Namespace) -> None: ...

    def prepare(
        self, image: bytes, args: argparse.Namespace, secrets: dict[str, str]
    ) -> Any: ...

    async def provision(
        self, factory: SessionFactory, context: Any, args: argparse.Namespace
    ) -> None: ...

    def add_subcommands(
        self, subparsers: "argparse._SubParsersAction[argparse.ArgumentParser]"
    ) -> None: ...


def all_profiles() -> dict[str, Profile]:
    from esphome_provision.profiles.surenet_hub import PROFILE as surenet_hub
    from esphome_provision.profiles.zeromouse import PROFILE as zeromouse

    return {zeromouse.name: zeromouse, surenet_hub.name: surenet_hub}


def detect_profile(firmware: bytes) -> Profile | None:
    found = [p for p in all_profiles().values() if p.project_name in firmware]
    if len(found) > 1:
        names = ", ".join(p.name for p in found)
        raise ProvisionError(
            f"The firmware matches several profiles ({names}), pass --profile"
        )
    return found[0] if found else None
