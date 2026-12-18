from bean.voxel_cloud import ddp


def packet(offset: int, data: bytes, push: bool, timecode: bool = False) -> bytes:
    flags = 0x40 | (0x01 if push else 0) | (0x10 if timecode else 0)
    header = ddp.HEADER.pack(flags, 1, 0x0B, 1, offset, len(data))
    return header + (b"\0\0\0\0" if timecode else b"") + data


def test_parse_reads_offset_data_and_push() -> None:
    p = ddp.parse(packet(30, b"\1\2\3", True))
    assert p == ddp.Packet(30, b"\1\2\3", True)


def test_parse_skips_the_timecode() -> None:
    p = ddp.parse(packet(0, b"\x07\x08\x09", False, timecode=True))
    assert p == ddp.Packet(0, b"\x07\x08\x09", False)


def test_parse_rejects_other_versions_and_short_packets() -> None:
    assert ddp.parse(b"\x80" + packet(0, b"\1", True)[1:]) is None
    assert ddp.parse(b"\x41\1") is None
    assert ddp.parse(packet(0, b"\1\2\3", True)[:-1]) is None


def test_frame_is_published_on_push_and_keeps_other_ranges() -> None:
    buf = ddp.FrameBuffer()
    assert buf.add(ddp.Packet(3, b"\4\5\6", False)) is None
    assert buf.add(ddp.Packet(0, b"\1\2\3", True)) == b"\1\2\3\4\5\6"
    assert buf.add(ddp.Packet(0, b"\x09\x09\x09", True)) == b"\x09\x09\x09\4\5\6"
