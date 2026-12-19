"""The calibration blink pattern. Mirrors components/voxel_cloud/calibration_code.h."""

import numpy as np

INDEX_BITS = 11
MAX_LEDS = 1 << INDEX_BITS
CODE_BITS = 16
ODD_MASK = 0x7FFF
SYNC_SLOTS = 4
PAYLOAD_START = 2 * SYNC_SLOTS
CYCLE_SLOTS = PAYLOAD_START + 2 * CODE_BITS


def codeword(index: int) -> int:
    """The extended Hamming [16,11] codeword of `index`, position `p` in bit `p`."""
    word = 0
    data_bit = INDEX_BITS
    for p in range(3, CODE_BITS):
        if p & (p - 1) == 0:
            continue
        data_bit -= 1
        if (index >> data_bit) & 1:
            word |= 1 << p
    parity = 1
    while parity < CODE_BITS:
        if sum((word >> p) & 1 for p in range(1, CODE_BITS) if p & parity) % 2:
            word |= 1 << parity
        parity <<= 1
    return word | (bin(word).count("1") % 2)


def led_on(index: int, slot: int) -> bool:
    slot %= CYCLE_SLOTS
    odd = bool(index & 1)
    if slot < PAYLOAD_START:
        return (slot < SYNC_SLOTS) != odd
    slot -= PAYLOAD_START
    sent = codeword(index) ^ (ODD_MASK if odd else 0)
    return bool((sent >> (slot // 2)) & 1) == (slot % 2 == 0)


def templates(num_leds: int) -> np.ndarray:
    """(num_leds, CYCLE_SLOTS) array with 1 for bright and -1 for dim slots."""
    return np.array(
        [
            [1.0 if led_on(i, s) else -1.0 for s in range(CYCLE_SLOTS)]
            for i in range(num_leds)
        ]
    )
