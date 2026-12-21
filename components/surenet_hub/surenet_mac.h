#pragma once

#include "surenet_types.h"

namespace surenet {

constexpr size_t kMaxPsdu = 125;

constexpr uint8_t kMacBeacon = 0;
constexpr uint8_t kMacData = 1;
constexpr uint8_t kMacCommand = 3;

constexpr uint8_t kCmdAssociationRequest = 1;
constexpr uint8_t kCmdAssociationResponse = 2;
constexpr uint8_t kCmdBeaconRequest = 7;

constexpr uint8_t kAddrNone = 0;
constexpr uint8_t kAddrShort = 2;
constexpr uint8_t kAddrExtended = 3;

constexpr uint16_t kFcfData = 0xcc41;
constexpr uint16_t kFcfAssociationResponse = 0xcc63;

struct MacFrame {
  uint16_t fcf = 0;
  uint8_t frame_type = 0;
  bool security = false;
  bool frame_pending = false;
  bool ack_request = false;
  uint8_t dst_mode = kAddrNone;
  uint8_t src_mode = kAddrNone;
  uint8_t dsn = 0;
  uint16_t dst_pan = 0;
  uint16_t src_pan = 0;
  uint16_t dst_short = 0;
  uint16_t src_short = 0;
  Eui64 dst_ext{};
  Eui64 src_ext{};
  const uint8_t *payload = nullptr;
  size_t payload_len = 0;
};

bool parse_mac_frame(const uint8_t *psdu, size_t len, MacFrame &out);

size_t build_beacon(uint8_t *out, uint8_t bsn, uint16_t pan, const Eui64 &hub, bool association_permit,
                    uint8_t payload_byte1);
size_t build_association_response(uint8_t *out, uint8_t dsn, uint16_t pan, const Eui64 &dst, const Eui64 &src,
                                  uint16_t short_address, uint8_t status);
// Returns 0 when the payload does not fit into a PSDU.
size_t build_data_frame(uint8_t *out, uint8_t dsn, uint16_t pan, const Eui64 &dst, const Eui64 &src,
                        const uint8_t *payload, size_t payload_len);

class DuplicateFilter {
 public:
  bool is_duplicate(const MacFrame &frame);

 private:
  bool have_last_ = false;
  uint8_t last_dsn_ = 0;
  uint8_t last_mode_ = 0;
  Eui64 last_src_{};
};

}  // namespace surenet
