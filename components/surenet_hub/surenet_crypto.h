#pragma once

#include "surenet_types.h"

namespace surenet {

// XTEA with 16 bit words, keyed by the first 8 bytes of the key.
uint32_t xtea16_encrypt_block(uint32_t block, const uint8_t *key8);

// Legacy stream cipher of frame type 0x01. Encrypting and decrypting are the same operation.
void legacy_stream(uint8_t *data, size_t len, const Key16 &key);

// Body of a key frame: the key xor the mask.
Key16 mask_key(const Key16 &key, const Key16 &mask);

uint8_t xor_checksum(const uint8_t *data, size_t len);

}  // namespace surenet
