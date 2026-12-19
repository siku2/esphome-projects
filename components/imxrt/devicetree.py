"""Read the flash layout of the application image from the generated devicetree."""

import re
from dataclasses import dataclass, field
from pathlib import Path

from esphome.core import EsphomeError

SLOT_LABEL = "slot0_partition"


@dataclass
class Node:
    label: str
    props: dict[str, str] = field(default_factory=dict)
    parent: "Node | None" = None
    children: list["Node"] = field(default_factory=list)


def _parse(text: str) -> list[Node]:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    root = Node("")
    nodes = [root]
    current = root
    for statement in re.finditer(r"([^{};]*)([{};])", text):
        body, end = statement.group(1).strip(), statement.group(2)
        if end == "{":
            node = Node(body.split(":")[0].strip(), parent=current)
            current.children.append(node)
            nodes.append(node)
            current = node
        elif end == "}":
            current = current.parent or root
        elif "=" in body:
            name, value = body.split("=", 1)
            current.props[name.strip()] = value.strip()
    return nodes


def _numbers(value: str) -> list[int]:
    return [int(n, 0) for n in re.findall(r"0x[0-9a-fA-F]+|\d+", value)]


def slot_layout(dts: Path) -> tuple[int, int]:
    """The size of the application slot and the erase size of the flash holding it."""
    try:
        text = dts.read_text(encoding="utf-8")
    except OSError as err:
        raise EsphomeError(f"Cannot read the devicetree: {err}") from err
    slot = next((n for n in _parse(text) if n.label == SLOT_LABEL), None)
    if slot is None or "reg" not in slot.props:
        raise EsphomeError(f"{dts} has no {SLOT_LABEL} with a reg property")
    reg = _numbers(slot.props["reg"])
    flash = slot.parent
    while flash is not None and "erase-block-size" not in flash.props:
        flash = flash.parent
    if len(reg) != 2 or flash is None:
        raise EsphomeError(f"{SLOT_LABEL} in {dts} has no size or erase block size")
    return reg[1], _numbers(flash.props["erase-block-size"])[0]
