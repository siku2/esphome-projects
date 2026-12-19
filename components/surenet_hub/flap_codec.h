#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace surenet {

struct DateTime {
  int year;
  int month;
  int day;
  int hour;
  int minute;
  int second;
};

DateTime to_datetime(int64_t unix_seconds);
int64_t to_unix(const DateTime &dt);
uint32_t pack_datetime(const DateTime &dt);
DateTime unpack_datetime(uint32_t packed);

// Years outside 2000 to 2063 are clamped.
uint32_t pack_time(int64_t unix_seconds);
int64_t unpack_time(uint32_t packed);

// Packed time with the UTC date of now and the given time of day.
uint32_t pack_time_of_day(int64_t now, uint8_t hour, uint8_t minute);

using TagCode = std::array<uint8_t, 7>;

struct TagId {
  uint16_t country;
  uint64_t national_id;
};

TagCode encode_tag(const TagId &id);
// Returns false if the always-set bit 48 is missing.
bool decode_tag(const uint8_t *code, TagId &out);
// Accepts "756.123456789012".
bool parse_tag_text(const std::string &text, TagId &out);
std::string format_tag(const TagId &id);

struct Record {
  uint8_t kind{0};
  uint16_t counter{0};
  uint32_t time{0};
  std::vector<uint8_t> data;
};

constexpr size_t RECORD_HEADER_SIZE = 8;

// Without the length byte of the cmd 0x14 chain.
std::vector<uint8_t> encode_record(const Record &rec);
bool decode_record(const uint8_t *p, size_t n, Record &out);
// Keeps the records parsed before an error and returns false on a bad chain.
bool parse_chain(const uint8_t *body, size_t len, std::vector<Record> &out);

namespace kind {
constexpr uint8_t ACK = 0x00;
constexpr uint8_t READ = 0x01;
constexpr uint8_t TIME = 0x07;
constexpr uint8_t PARAM = 0x09;
constexpr uint8_t INFO = 0x0b;
constexpr uint8_t BATTERY = 0x0c;
constexpr uint8_t LOCK_STATUS = 0x0d;
constexpr uint8_t UNKNOWN_10 = 0x10;
constexpr uint8_t TAG = 0x11;
constexpr uint8_t CURFEW = 0x12;
constexpr uint8_t PET_EVENT = 0x13;
}  // namespace kind

constexpr uint8_t PARAM_POLL_INTERVAL = 0x0b;

struct PetEvent {
  int64_t time;  // unix seconds from the record header
  uint32_t value;
  uint8_t action;
  uint8_t side;
  TagCode tag;
  uint8_t event;
  uint8_t unknown;
};

struct LockStatus {
  uint32_t uptime_ms;
  uint8_t set_mode;
  uint8_t active_mode;
};

struct Battery {
  uint32_t battery_mv;
  uint32_t supply_mv;
  uint8_t temp_raw;
};

struct ParamEcho {
  uint8_t param;
  uint32_t value;
};

struct TagEntry {
  TagCode tag;
  uint8_t profile;
  uint8_t slot;
  uint8_t op;
};

struct DeviceInfo {
  std::vector<uint8_t> raw;
  uint32_t fw_major;
  uint32_t fw_minor;
};

bool decode_pet_event(const Record &rec, PetEvent &out);
bool decode_lock_status(const Record &rec, LockStatus &out);
bool decode_battery(const Record &rec, Battery &out);
bool decode_param(const Record &rec, ParamEcho &out);
bool decode_tag_entry(const Record &rec, TagEntry &out);
bool decode_device_info(const Record &rec, DeviceInfo &out);

}  // namespace surenet
