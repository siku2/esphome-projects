import numpy as np

from bean.voxel_cloud.calibrate import pattern


def slots(index: int) -> str:
    return "".join(
        "1" if pattern.led_on(index, s) else "0" for s in range(pattern.CYCLE_SLOTS)
    )


def test_matches_firmware() -> None:
    assert slots(0) == "1111000001010101010101010101010101010101"
    assert slots(1) == "0000111101010110011010100110101010101010"
    assert slots(666) == "1111000001101001011001101001011010011001"


def test_codewords_differ_in_four_bits() -> None:
    words = np.array([pattern.codeword(i) for i in range(pattern.MAX_LEDS)])
    diff = np.bitwise_xor(words[:, None], words[None, :])
    bits = np.unpackbits(
        diff.astype(">u2").view(np.uint8).reshape(*diff.shape, 2), axis=-1
    ).sum(-1)
    np.fill_diagonal(bits, 99)
    assert bits.min() == 4


def test_templates() -> None:
    t = pattern.templates(3)
    assert t.shape == (3, pattern.CYCLE_SLOTS)
    assert t[0, 0] == 1 and t[1, 0] == -1
