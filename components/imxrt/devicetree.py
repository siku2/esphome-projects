"""Read the flash layout of the application image from the generated devicetree."""

import re
from dataclasses import dataclass, field
from pathlib import Path

from esphome.core import EsphomeError

SLOT0_LABEL = "slot0_partition"
SLOT1_LABEL = "slot1_partition"

_STRING = r'"(?:[^"\\]|\\.)*"'
_COMMENTS = re.compile(rf"{_STRING}|/\*.*?\*/", re.DOTALL)
_STATEMENTS = re.compile(rf"((?:{_STRING}|[^{{}};\"])*)([{{}};])")


@dataclass
class Node:
    labels: list[str]
    props: dict[str, str] = field(default_factory=dict)
    parent: "Node | None" = None
    children: list["Node"] = field(default_factory=list)


@dataclass
class SlotLayout:
    slot0_offset: int
    slot0_size: int
    slot1_size: int
    erase_size: int


def _parse(text: str) -> list[Node]:
    text = _COMMENTS.sub(lambda m: m.group(0) if m.group(0)[0] == '"' else "", text)
    root = Node([])
    nodes = [root]
    current = root
    for statement in _STATEMENTS.finditer(text):
        body, end = statement.group(1).strip(), statement.group(2)
        if end == "{":
            node = Node(re.findall(r"([\w-]+)\s*:", body), parent=current)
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


def _partition(nodes: list[Node], label: str, dts: Path) -> tuple[int, int, int]:
    """The offset and size of the labeled partition and the erase size of its flash."""
    node = next((n for n in nodes if label in n.labels), None)
    if node is None or "reg" not in node.props:
        raise EsphomeError(f"{dts} has no {label} with a reg property")
    reg = _numbers(node.props["reg"])
    flash = node.parent
    while flash is not None and "erase-block-size" not in flash.props:
        flash = flash.parent
    if len(reg) != 2 or flash is None:
        raise EsphomeError(f"{label} in {dts} has no size or erase block size")
    return reg[0], reg[1], _numbers(flash.props["erase-block-size"])[0]


def slot_layout(dts: Path) -> SlotLayout:
    """The offset of slot 0, the sizes of both image slots and their erase size."""
    try:
        text = dts.read_text(encoding="utf-8")
    except OSError as err:
        raise EsphomeError(f"Cannot read the devicetree: {err}") from err
    nodes = _parse(text)
    slot0_offset, slot0_size, erase0 = _partition(nodes, SLOT0_LABEL, dts)
    _, slot1_size, erase1 = _partition(nodes, SLOT1_LABEL, dts)
    if erase0 != erase1:
        raise EsphomeError(f"The image slots in {dts} have different erase sizes")
    return SlotLayout(slot0_offset, slot0_size, slot1_size, erase0)
