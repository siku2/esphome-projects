#include "surenet_crypto.h"

namespace surenet {

uint32_t xtea16_encrypt_block(uint32_t block, const uint8_t *key8) {
  uint16_t k[4];
  for (int i = 0; i < 4; i++)
    k[i] = static_cast<uint16_t>(key8[2 * i] | key8[2 * i + 1] << 8);
  uint16_t v0 = static_cast<uint16_t>(block);
  uint16_t v1 = static_cast<uint16_t>(block >> 16);
  uint16_t sum = 0;
  for (int i = 0; i < 32; i++) {
    v0 = static_cast<uint16_t>(v0 + ((((v1 << 4) ^ (v1 >> 5)) + v1) ^ static_cast<uint16_t>(sum + k[sum & 3])));
    sum = static_cast<uint16_t>(sum + 0x9e37);
    v1 = static_cast<uint16_t>(v1 + ((((v0 << 4) ^ (v0 >> 5)) + v0) ^ static_cast<uint16_t>(sum + k[(sum >> 11) & 3])));
  }
  return static_cast<uint32_t>(v1) << 16 | v0;
}

void legacy_stream(uint8_t *data, size_t len, const Key16 &key) {
  uint32_t keystream = 0;
  for (size_t chunk = 0; chunk < (len >> 2) + 1; chunk++) {
    keystream = xtea16_encrypt_block((keystream & 0x00ffffff) | static_cast<uint32_t>(chunk & 0xff) << 24, key.data());
    for (size_t j = 0; j < 4 && chunk * 4 + j < len; j++)
      data[chunk * 4 + j] ^= static_cast<uint8_t>(keystream >> (8 * j));
  }
}

Key16 mask_key(const Key16 &key, const Key16 &mask) {
  Key16 out{};
  for (size_t i = 0; i < out.size(); i++)
    out[i] = key[i] ^ mask[i];
  return out;
}

uint8_t xor_checksum(const uint8_t *data, size_t len) {
  uint8_t sum = 0xaa;
  for (size_t i = 0; i < len; i++)
    sum ^= data[i];
  return sum;
}

}  // namespace surenet
