#include "surenet_mac.h"

#include <cstring>

namespace surenet {

namespace {

constexpr uint16_t kSuperframePermit = 0xcfff;
constexpr uint16_t kSuperframeNoPermit = 0x4fff;
constexpr uint8_t kBeaconPayloadId = 0x7e;

void put16(uint8_t *&p, uint16_t v) {
  *p++ = static_cast<uint8_t>(v);
  *p++ = static_cast<uint8_t>(v >> 8);
}

void put_eui(uint8_t *&p, const Eui64 &a) {
  std::memcpy(p, a.data(), a.size());
  p += a.size();
}

uint16_t get16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | p[1] << 8); }

size_t addr_size(uint8_t mode) { return mode == kAddrExtended ? 8 : mode == kAddrShort ? 2 : 0; }

}  // namespace

bool parse_mac_frame(const uint8_t *psdu, size_t len, MacFrame &out) {
  if (len < 3 || len > kMaxPsdu)
    return false;
  out = MacFrame{};
  out.fcf = get16(psdu);
  out.frame_type = out.fcf & 7;
  out.security = out.fcf & 0x08;
  out.frame_pending = out.fcf & 0x10;
  out.ack_request = out.fcf & 0x20;
  bool compress = out.fcf & 0x40;
  out.dst_mode = (out.fcf >> 10) & 3;
  out.src_mode = (out.fcf >> 14) & 3;
  if (out.dst_mode == 1 || out.src_mode == 1)
    return false;
  out.dsn = psdu[2];
  size_t pos = 3;
  size_t need =
      addr_size(out.dst_mode) + addr_size(out.src_mode) + (out.dst_mode ? 2 : 0) + (out.src_mode && !compress ? 2 : 0);
  if (len < pos + need)
    return false;
  if (out.dst_mode) {
    out.dst_pan = get16(psdu + pos);
    pos += 2;
    if (out.dst_mode == kAddrExtended) {
      std::memcpy(out.dst_ext.data(), psdu + pos, 8);
      pos += 8;
    } else {
      out.dst_short = get16(psdu + pos);
      pos += 2;
    }
  }
  if (out.src_mode) {
    if (compress) {
      out.src_pan = out.dst_pan;
    } else {
      out.src_pan = get16(psdu + pos);
      pos += 2;
    }
    if (out.src_mode == kAddrExtended) {
      std::memcpy(out.src_ext.data(), psdu + pos, 8);
      pos += 8;
    } else {
      out.src_short = get16(psdu + pos);
      pos += 2;
    }
  }
  out.payload = psdu + pos;
  out.payload_len = len - pos;
  return true;
}

size_t build_beacon(uint8_t *out, uint8_t bsn, uint16_t pan, const Eui64 &hub, bool association_permit,
                    uint8_t payload_byte1) {
  uint8_t *p = out;
  put16(p, kMacBeacon | kAddrExtended << 14);
  *p++ = bsn;
  put16(p, pan);
  put_eui(p, hub);
  put16(p, association_permit ? kSuperframePermit : kSuperframeNoPermit);
  *p++ = 0;
  *p++ = 0;
  *p++ = kBeaconPayloadId;
  *p++ = payload_byte1;
  *p++ = 0;
  return p - out;
}

size_t build_association_response(uint8_t *out, uint8_t dsn, uint16_t pan, const Eui64 &dst, const Eui64 &src,
                                  uint16_t short_address, uint8_t status) {
  uint8_t *p = out;
  put16(p, kFcfAssociationResponse);
  *p++ = dsn;
  put16(p, pan);
  put_eui(p, dst);
  put_eui(p, src);
  *p++ = kCmdAssociationResponse;
  put16(p, short_address);
  *p++ = status;
  return p - out;
}

size_t build_data_frame(uint8_t *out, uint8_t dsn, uint16_t pan, const Eui64 &dst, const Eui64 &src,
                        const uint8_t *payload, size_t payload_len) {
  constexpr size_t kHeader = 2 + 1 + 2 + 8 + 8;
  if (kHeader + payload_len > kMaxPsdu)
    return 0;
  uint8_t *p = out;
  put16(p, kFcfData);
  *p++ = dsn;
  put16(p, pan);
  put_eui(p, dst);
  put_eui(p, src);
  if (payload_len)
    std::memcpy(p, payload, payload_len);
  return kHeader + payload_len;
}

bool DuplicateFilter::is_duplicate(const MacFrame &frame) {
  Eui64 src{};
  if (frame.src_mode == kAddrExtended) {
    src = frame.src_ext;
  } else {
    src[0] = static_cast<uint8_t>(frame.src_short);
    src[1] = static_cast<uint8_t>(frame.src_short >> 8);
  }
  bool dup = have_last_ && last_dsn_ == frame.dsn && last_mode_ == frame.src_mode && last_src_ == src;
  have_last_ = true;
  last_dsn_ = frame.dsn;
  last_mode_ = frame.src_mode;
  last_src_ = src;
  return dup;
}

}  // namespace surenet
