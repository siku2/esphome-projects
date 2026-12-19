#include "flap_codec.h"

namespace surenet {

namespace {

int64_t days_from_civil(int y, int m, int d) {
  y -= m <= 2;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const int64_t yoe = y - era * 400;
  const int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

void civil_from_days(int64_t z, int &y, int &m, int &d) {
  z += 719468;
  const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const int64_t doe = z - era * 146097;
  const int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const int64_t mp = (5 * doy + 2) / 153;
  d = static_cast<int>(doy - (153 * mp + 2) / 5 + 1);
  m = static_cast<int>(mp < 10 ? mp + 3 : mp - 9);
  y = static_cast<int>(yoe + era * 400 + (m <= 2));
}

uint32_t get_u32(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 | static_cast<uint32_t>(p[2]) << 16 |
         static_cast<uint32_t>(p[3]) << 24;
}

constexpr uint64_t NATIONAL_MASK = (1ULL << 38) - 1;
constexpr uint64_t TAG_MARKER = 1ULL << 48;

}  // namespace

DateTime to_datetime(int64_t t) {
  int64_t days = t / 86400;
  int64_t rest = t % 86400;
  if (rest < 0) {
    rest += 86400;
    days -= 1;
  }
  DateTime dt{};
  civil_from_days(days, dt.year, dt.month, dt.day);
  dt.hour = static_cast<int>(rest / 3600);
  dt.minute = static_cast<int>(rest % 3600 / 60);
  dt.second = static_cast<int>(rest % 60);
  return dt;
}

int64_t to_unix(const DateTime &dt) {
  return days_from_civil(dt.year, dt.month, dt.day) * 86400 + dt.hour * 3600 + dt.minute * 60 + dt.second;
}

uint32_t pack_datetime(const DateTime &dt) {
  return static_cast<uint32_t>(dt.year - 2000) << 26 | static_cast<uint32_t>(dt.month) << 22 |
         static_cast<uint32_t>(dt.day) << 17 | static_cast<uint32_t>(dt.hour) << 12 |
         static_cast<uint32_t>(dt.minute) << 6 | static_cast<uint32_t>(dt.second);
}

DateTime unpack_datetime(uint32_t p) {
  DateTime dt{};
  dt.year = 2000 + static_cast<int>(p >> 26);
  dt.month = static_cast<int>(p >> 22 & 0xf);
  dt.day = static_cast<int>(p >> 17 & 0x1f);
  dt.hour = static_cast<int>(p >> 12 & 0x1f);
  dt.minute = static_cast<int>(p >> 6 & 0x3f);
  dt.second = static_cast<int>(p & 0x3f);
  return dt;
}

uint32_t pack_time(int64_t unix_seconds) {
  DateTime dt = to_datetime(unix_seconds);
  if (dt.year < 2000)
    return 0;
  if (dt.year > 2063)
    dt = DateTime{2063, 12, 31, 23, 59, 59};
  return pack_datetime(dt);
}

int64_t unpack_time(uint32_t packed) { return to_unix(unpack_datetime(packed)); }

uint32_t pack_time_of_day(int64_t now, uint8_t hour, uint8_t minute) {
  DateTime dt = to_datetime(now);
  dt.hour = hour;
  dt.minute = minute;
  dt.second = 0;
  return pack_datetime(dt);
}

TagCode encode_tag(const TagId &id) {
  const uint64_t v = (id.national_id & NATIONAL_MASK) | static_cast<uint64_t>(id.country & 0x3ff) << 38 | TAG_MARKER;
  TagCode code{};
  for (size_t i = 0; i < code.size(); i++)
    code[i] = static_cast<uint8_t>(v >> (8 * i));
  return code;
}

bool decode_tag(const uint8_t *code, TagId &out) {
  uint64_t v = 0;
  for (size_t i = 0; i < 7; i++)
    v |= static_cast<uint64_t>(code[i]) << (8 * i);
  out.national_id = v & NATIONAL_MASK;
  out.country = static_cast<uint16_t>(v >> 38 & 0x3ff);
  return (v & TAG_MARKER) != 0;
}

bool parse_tag_text(const std::string &text, TagId &out) {
  const size_t dot = text.find('.');
  if (dot == std::string::npos || dot == 0 || dot > 4 || dot + 1 >= text.size() || text.size() - dot - 1 > 12)
    return false;
  uint64_t country = 0;
  uint64_t national = 0;
  for (size_t i = 0; i < text.size(); i++) {
    if (i == dot)
      continue;
    if (text[i] < '0' || text[i] > '9')
      return false;
    uint64_t &acc = i < dot ? country : national;
    acc = acc * 10 + static_cast<uint64_t>(text[i] - '0');
  }
  if (country > 0x3ff || national > NATIONAL_MASK)
    return false;
  out.country = static_cast<uint16_t>(country);
  out.national_id = national;
  return true;
}

std::string format_tag(const TagId &id) {
  std::string national = std::to_string(id.national_id);
  if (national.size() < 12)
    national.insert(0, 12 - national.size(), '0');
  return std::to_string(id.country) + "." + national;
}

std::vector<uint8_t> encode_record(const Record &rec) {
  std::vector<uint8_t> out;
  out.reserve(RECORD_HEADER_SIZE + rec.data.size());
  out.push_back(rec.kind);
  out.push_back(0);
  out.push_back(static_cast<uint8_t>(rec.counter));
  out.push_back(static_cast<uint8_t>(rec.counter >> 8));
  for (int i = 0; i < 4; i++)
    out.push_back(static_cast<uint8_t>(rec.time >> (8 * i)));
  out.insert(out.end(), rec.data.begin(), rec.data.end());
  return out;
}

bool decode_record(const uint8_t *p, size_t n, Record &out) {
  if (n < RECORD_HEADER_SIZE)
    return false;
  out.kind = p[0];
  out.counter = static_cast<uint16_t>(p[2] | p[3] << 8);
  out.time = get_u32(p + 4);
  out.data.assign(p + RECORD_HEADER_SIZE, p + n);
  return true;
}

bool parse_chain(const uint8_t *body, size_t len, std::vector<Record> &out) {
  size_t pos = 0;
  while (pos < len) {
    const size_t n = static_cast<size_t>(body[pos]) + 1;
    if (pos + n > len)
      return false;
    Record rec;
    if (!decode_record(body + pos + 1, n - 1, rec))
      return false;
    out.push_back(std::move(rec));
    pos += n;
  }
  return true;
}

bool decode_pet_event(const Record &rec, PetEvent &out) {
  const auto &d = rec.data;
  if (d.size() < 19)
    return false;
  out.time = unpack_time(rec.time);
  out.value = get_u32(&d[4]);
  out.action = d[8];
  out.side = d[9];
  for (size_t i = 0; i < out.tag.size(); i++)
    out.tag[i] = d[10 + i];
  out.event = d[17];
  out.unknown = d[18];
  return true;
}

bool decode_lock_status(const Record &rec, LockStatus &out) {
  const auto &d = rec.data;
  if (d.size() < 22)
    return false;
  out.uptime_ms = get_u32(&d[0]);
  out.set_mode = d[20];
  out.active_mode = d[21];
  return true;
}

bool decode_battery(const Record &rec, Battery &out) {
  const auto &d = rec.data;
  if (d.size() < 9)
    return false;
  out.battery_mv = get_u32(&d[0]);
  out.supply_mv = get_u32(&d[4]);
  out.temp_raw = d[8];
  return true;
}

bool decode_param(const Record &rec, ParamEcho &out) {
  const auto &d = rec.data;
  if (d.size() < 5)
    return false;
  out.param = d[0];
  out.value = get_u32(&d[1]);
  return true;
}

bool decode_tag_entry(const Record &rec, TagEntry &out) {
  const auto &d = rec.data;
  if (d.size() < 10)
    return false;
  for (size_t i = 0; i < out.tag.size(); i++)
    out.tag[i] = d[i];
  out.profile = d[7];
  out.slot = d[8];
  out.op = d[9];
  return true;
}

bool decode_device_info(const Record &rec, DeviceInfo &out) {
  const auto &d = rec.data;
  if (d.size() < 12)
    return false;
  out.raw = d;
  out.fw_major = get_u32(&d[4]);
  out.fw_minor = get_u32(&d[8]);
  return true;
}

}  // namespace surenet
