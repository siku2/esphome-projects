"""Run the upload against a fake SMP server on the loopback interface."""

import asyncio
import hashlib
import struct
import sys
from pathlib import Path

import cbor2
import pytest
from esphome.core import EsphomeError
from smp import header as smpheader

from .test_imxrt import MODULE, PACKAGE_DIR, _load  # noqa: F401  (loads the package)

OLD_HASH = hashlib.sha256(b"old").digest()


def image_hash(path: Path) -> bytes:
    from smpclient.mcuboot import IMAGE_TLV, ImageInfo

    return ImageInfo.load_file(str(path)).get_tlv(IMAGE_TLV.SHA256).value


def make_image(path: Path) -> None:
    header = struct.pack("<IIHHIIBBHI", 0x96F3B83D, 0, 0x400, 0, 2048, 0, 1, 2, 3, 4)
    body = header.ljust(0x400, b"\0") + b"\xaa" * 2048
    tlv = struct.pack("<BBH", 0x10, 0, 32) + hashlib.sha256(b"new").digest()
    path.write_bytes(body + struct.pack("<HH", 0x6907, 4 + len(tlv)) + tlv)


class FakeHub(asyncio.DatagramProtocol):
    """Zephyr image management with a switch that drops the test flag."""

    def __init__(self, honor_test_flag: bool, new_hash: bytes) -> None:
        self.new_hash = new_hash
        self.honor_test_flag = honor_test_flag
        self.uploaded = 0
        self.total = 0
        self.slot1_hash = None
        self.pending = False
        self.rebooted = False
        self.transport = None

    def connection_made(self, transport) -> None:
        self.transport = transport

    def _images(self) -> list[dict]:
        if self.rebooted and self.pending:
            running = {"slot": 0, "version": "1.2.3", "hash": self.new_hash}
            running.update(active=True, confirmed=False, bootable=True)
            return [running]
        images = [
            {
                "slot": 0,
                "version": "0.0.1",
                "hash": OLD_HASH,
                "bootable": True,
                "confirmed": True,
                "active": True,
            }
        ]
        if self.slot1_hash is not None:
            images.append(
                {
                    "slot": 1,
                    "version": "1.2.3",
                    "hash": self.slot1_hash,
                    "bootable": True,
                    "pending": self.pending,
                }
            )
        return images

    def datagram_received(self, data: bytes, addr) -> None:
        request = smpheader.Header.loads(data[:8])
        body = cbor2.loads(data[8:]) if len(data) > 8 else {}
        group, command = int(request.group_id), int(request.command_id)
        is_write = request.op == smpheader.OP.WRITE
        reply: dict = {"rc": 0}
        if group == 0 and command == 6:
            reply = {"buf_size": 1252, "buf_count": 1}
        elif group == 0 and command == 5:
            self.rebooted = True
            reply = {}
        elif group == 1 and command == 0:
            if is_write and self.honor_test_flag:
                assert not body.get("confirm")
                self.pending = body["hash"] == self.slot1_hash
            reply = {"images": self._images(), "splitStatus": 0}
        elif group == 1 and command == 1:
            offset = body["off"]
            if offset == 0:
                self.total = body["len"]
            if offset == self.uploaded:
                self.uploaded += len(body["data"])
            if self.uploaded >= self.total:
                self.slot1_hash = self.new_hash
            reply = {"rc": 0, "off": self.uploaded}
        payload = cbor2.dumps(reply)
        op = smpheader.OP.WRITE_RSP if is_write else smpheader.OP.READ_RSP
        out = smpheader.Header(
            op,
            request.version,
            smpheader.Flag(0),
            len(payload),
            request.group_id,
            request.sequence,
            request.command_id,
        )
        self.transport.sendto(bytes(out) + payload, addr)


async def _run(upload, firmware: Path, hub: FakeHub) -> None:
    loop = asyncio.get_running_loop()
    transport, _ = await loop.create_datagram_endpoint(
        lambda: hub, local_addr=("127.0.0.1", 1337)
    )
    try:
        await upload._upload("127.0.0.1", firmware)
    finally:
        transport.close()


@pytest.fixture
def upload(monkeypatch):
    module = _load(f"{MODULE}.ota_upload", PACKAGE_DIR / "ota_upload.py")
    monkeypatch.setattr(module, "RESET_DELAY", 0.0)
    return module


def test_upload_marks_for_test_and_resets(upload, tmp_path):
    firmware = tmp_path / "firmware.bin"
    make_image(firmware)
    hub = FakeHub(honor_test_flag=True, new_hash=image_hash(firmware))
    asyncio.run(_run(upload, firmware, hub))
    assert hub.pending
    assert hub.rebooted
    assert hub.uploaded == firmware.stat().st_size


def test_upload_fails_when_test_flag_is_not_set(upload, tmp_path):
    firmware = tmp_path / "firmware.bin"
    make_image(firmware)
    hub = FakeHub(honor_test_flag=False, new_hash=image_hash(firmware))
    with pytest.raises(EsphomeError, match="did not mark the image for test"):
        asyncio.run(_run(upload, firmware, hub))
    assert not hub.rebooted


sys.modules.setdefault("tests_imxrt_flow", sys.modules[__name__])
