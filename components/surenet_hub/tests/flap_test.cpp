#include "../flap.h"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace surenet;

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond); \
      std::exit(1); \
    } \
  } while (0)

namespace {

using Bytes = std::vector<uint8_t>;

struct Sent {
  uint16_t cmd;
  Bytes body;
};

struct Listener : FlapListener {
  std::vector<PetEvent> pets;
  std::vector<LockStatus> locks;
  std::vector<Battery> batteries;
  std::vector<ParamEcho> params;
  std::vector<TagEntry> tags;
  std::vector<DeviceInfo> infos;
  std::vector<Bytes> unknown10;
  std::vector<std::pair<uint8_t, uint16_t>> failed;

  void on_pet_event(const PetEvent &e) override { pets.push_back(e); }
  void on_lock_status(const LockStatus &e) override { locks.push_back(e); }
  void on_battery(const Battery &e) override { batteries.push_back(e); }
  void on_param(const ParamEcho &e) override { params.push_back(e); }
  void on_tag_entry(const TagEntry &e) override { tags.push_back(e); }
  void on_device_info(const DeviceInfo &e) override { infos.push_back(e); }
  void on_unknown_10(const Bytes &e) override { unknown10.push_back(e); }
  void on_record_failed(uint8_t k, uint16_t c) override { failed.emplace_back(k, c); }
};

// 2026-12-15 03:59:25 UTC
const DateTime START{2026, 12, 15, 3, 59, 25};

struct Rig {
  int64_t now{to_unix(START)};
  std::vector<Sent> sent;
  Listener listener;
  Flap flap{[this](uint16_t cmd, Bytes body) {
              sent.push_back({cmd, std::move(body)});
              return true;
            },
            [this]() { return now; }, &listener};

  Record last() const {
    Record r;
    CHECK(!sent.empty());
    CHECK(sent.back().cmd == 0x13);
    CHECK(decode_record(sent.back().body.data(), sent.back().body.size(), r));
    return r;
  }

  void feed(const std::vector<Record> &records) {
    Bytes body;
    for (const Record &r : records) {
      Bytes b = encode_record(r);
      body.push_back(static_cast<uint8_t>(b.size()));
      body.insert(body.end(), b.begin(), b.end());
    }
    flap.handle_message(0x14, body.data(), body.size());
  }
};

Record make(uint8_t kind, uint16_t counter, Bytes data) {
  Record r;
  r.kind = kind;
  r.counter = counter;
  r.time = 0x6b1e3ed9;
  r.data = std::move(data);
  return r;
}

void test_time() {
  CHECK(pack_time(to_unix(START)) == 0x6b1e3ed9);
  CHECK(unpack_time(0x6b1e3ed9) == to_unix(START));
  const int64_t samples[] = {946684800, 1000000000, 1797129117, 1709164799, 1709164800, 2000000000};
  for (int64_t t : samples)
    CHECK(unpack_time(pack_time(t)) == t);
  CHECK(to_datetime(0).year == 1970);
  CHECK(pack_time(0) == 0);
  CHECK(to_datetime(1709164800).day == 29);

  // 22:00 and 06:00 local time are 21:00 and 05:00 UTC
  CHECK(pack_time_of_day(to_unix(START), 21, 0) == 0x6b1f5000);
  CHECK(pack_time_of_day(to_unix(START), 5, 0) == 0x6b1e5000);
  // the empty curfew time is 2000-01-01 00:00:00
  const DateTime empty = unpack_datetime(0x00420000);
  CHECK(empty.year == 2000 && empty.month == 1 && empty.day == 1);
  CHECK(empty.hour == 0 && empty.minute == 0 && empty.second == 0);
}

void test_tag() {
  const TagId id{999, 123456789};
  const TagCode code = encode_tag(id);
  const TagCode expected = {0x15, 0xcd, 0x5b, 0x07, 0xc0, 0xf9, 0x01};
  CHECK(code == expected);
  TagId back{};
  CHECK(decode_tag(code.data(), back));
  CHECK(back.country == 999 && back.national_id == 123456789);

  const TagId max{1023, (1ULL << 38) - 1};
  CHECK(decode_tag(encode_tag(max).data(), back));
  CHECK(back.country == 1023 && back.national_id == max.national_id);

  const uint8_t no_marker[7] = {1, 2, 3, 4, 5, 6, 0};
  CHECK(!decode_tag(no_marker, back));

  CHECK(parse_tag_text("999.000123456789", back));
  CHECK(back.country == 999 && back.national_id == 123456789);
  CHECK(format_tag(back) == "999.000123456789");
  CHECK(parse_tag_text("38.000000000042", back));
  CHECK(back.country == 38 && back.national_id == 42);
  CHECK(!parse_tag_text("999000123456789", back));
  CHECK(!parse_tag_text("999.", back));
  CHECK(!parse_tag_text(".123", back));
  CHECK(!parse_tag_text("99a.123", back));
  CHECK(!parse_tag_text("1024.1", back));
  CHECK(!parse_tag_text("999.999999999999", back));
}

void test_records() {
  Record r = make(0x0d, 0x0a0b, {1, 2, 3});
  const Bytes b = encode_record(r);
  const Bytes expected = {0x0d, 0, 0x0b, 0x0a, 0xd9, 0x3e, 0x1e, 0x6b, 1, 2, 3};
  CHECK(b == expected);
  Record back;
  CHECK(decode_record(b.data(), b.size(), back));
  CHECK(back.kind == 0x0d && back.counter == 0x0a0b && back.time == 0x6b1e3ed9 && back.data.size() == 3);
  CHECK(!decode_record(b.data(), 7, back));

  Bytes chain;
  for (const Record &x : {make(0x0c, 1, {9, 9}), make(0x10, 2, {})}) {
    Bytes e = encode_record(x);
    chain.push_back(static_cast<uint8_t>(e.size()));
    chain.insert(chain.end(), e.begin(), e.end());
  }
  std::vector<Record> out;
  CHECK(parse_chain(chain.data(), chain.size(), out));
  CHECK(out.size() == 2 && out[0].kind == 0x0c && out[1].counter == 2 && out[1].data.empty());

  out.clear();
  CHECK(!parse_chain(chain.data(), chain.size() - 1, out));
  CHECK(out.size() == 1);
  out.clear();
  const Bytes short_record = {3, 1, 2, 3, 4};
  CHECK(!parse_chain(short_record.data(), short_record.size(), out));
  CHECK(out.empty());
}

void test_ack_and_duplicates() {
  Rig t;
  const Bytes pet = {0,    0,    0,    0,    0xb5, 0xb2, 0xd4, 0,    0, 0, 0x15,
                     0xcd, 0x5b, 0x07, 0xc0, 0xf9, 0x01, 0x06, 0x1b, 1, 0, 0};
  t.feed({make(0x13, 2643, pet), make(0x10, 2644, Bytes(16, 0))});
  CHECK(t.sent.size() == 2);
  Record ack = t.last();
  CHECK(ack.kind == 0x00 && ack.counter == 2644 && ack.time == 0x6b1e3ed9);
  const Bytes ack_data = {0x10, 0, 0};
  CHECK(ack.data == ack_data);
  CHECK(t.listener.pets.size() == 1);
  CHECK(t.listener.unknown10.size() == 1);

  t.feed({make(0x13, 2643, pet)});
  CHECK(t.sent.size() == 3);
  CHECK(t.listener.pets.size() == 1);

  // same counter with another kind is a different record
  t.feed({make(0x10, 2643, Bytes(16, 0))});
  CHECK(t.listener.unknown10.size() == 2);

  // acks never create acks
  t.feed({make(0x00, 5, {0x01, 0, 0})});
  CHECK(t.sent.size() == 4);
}

void test_pet_event() {
  Rig t;
  const Bytes data = {0,    0,    0,    0,    0xb5, 0xb2, 0xd4, 0,    0, 0, 0x15,
                      0xcd, 0x5b, 0x07, 0xc0, 0xf9, 0x01, 0x06, 0x1b, 1, 0, 0};
  t.feed({make(0x13, 1, data)});
  CHECK(t.listener.pets.size() == 1);
  const PetEvent &e = t.listener.pets[0];
  CHECK(e.time == to_unix(START));
  CHECK(e.value == 0x00d4b2b5);
  CHECK(e.action == 0 && e.side == 0);
  CHECK(e.tag == encode_tag({999, 123456789}));
  CHECK(e.event == 6 && e.unknown == 0x1b);
}

void test_status_records() {
  Rig t;
  Bytes lock = {0x6c, 0x64, 0xcf, 0x07};
  lock.insert(lock.end(), 12, 0);
  lock.insert(lock.end(), {0x31, 0, 2, 0, 0x03, 0x06});
  t.feed({make(0x0d, 1, lock)});
  CHECK(t.listener.locks.size() == 1);
  CHECK(t.listener.locks[0].uptime_ms == 0x07cf646c);
  CHECK(t.listener.locks[0].set_mode == 3 && t.listener.locks[0].active_mode == 6);

  t.feed({make(0x0c, 2, {0x65, 0x14, 0, 0, 0xe1, 0x0c, 0, 0, 0x1b, 1, 0, 0, 0, 0, 0, 0})});
  CHECK(t.listener.batteries.size() == 1);
  CHECK(t.listener.batteries[0].battery_mv == 5221);
  CHECK(t.listener.batteries[0].supply_mv == 3297);
  CHECK(t.listener.batteries[0].temp_raw == 0x1b);

  t.feed({make(0x09, 3, {0x0b, 0x88, 0x13, 0, 0})});
  CHECK(t.listener.params.size() == 1);
  CHECK(t.listener.params[0].param == 0x0b && t.listener.params[0].value == 5000);

  t.feed({make(0x11, 4, {0x15, 0xcd, 0x5b, 0x07, 0xc0, 0xf9, 0x01, 2, 1, 0})});
  CHECK(t.listener.tags.size() == 1);
  CHECK(t.listener.tags[0].profile == 2 && t.listener.tags[0].slot == 1 && t.listener.tags[0].op == 0);

  Bytes info = {0x0b, 0, 0, 0, 0x4f, 0x01, 0, 0, 0xa6, 0x01, 0, 0, 1, 2, 3};
  t.feed({make(0x0b, 5, info)});
  CHECK(t.listener.infos.size() == 1);
  CHECK(t.listener.infos[0].fw_major == 335 && t.listener.infos[0].fw_minor == 422);
  CHECK(t.listener.infos[0].raw == info);

  // too short bodies are acked but not reported
  t.feed({make(0x0c, 6, {1, 2})});
  CHECK(t.listener.batteries.size() == 1);
  CHECK(t.last().counter == 6);
}

void test_time_sync() {
  Rig t;
  t.feed({make(0x01, 2632, {0x07, 0})});
  CHECK(t.sent.size() == 2);
  Record r = t.last();
  CHECK(r.kind == 0x07 && r.counter == 1);
  CHECK(r.time == pack_time(t.now));
  const Bytes data = {0, 0, 0, 0, 3};
  CHECK(r.data == data);
  CHECK(t.flap.pending_count() == 1);

  // other read requests get only the ack
  t.feed({make(0x01, 2633, {0x0b, 0})});
  CHECK(t.sent.size() == 3);

  // a repeated request is acked but not answered twice
  t.feed({make(0x01, 2632, {0x07, 0})});
  CHECK(t.sent.size() == 4);
  CHECK(t.last().kind == 0x00);
}

void test_lock_mode() {
  Rig t;
  t.flap.set_hub_counter(405);
  CHECK(t.flap.set_lock_mode(LockMode::KEEP_IN) == 406);
  Record r = t.last();
  CHECK(r.kind == 0x11 && r.counter == 406);
  const Bytes keep_in = {0, 0, 0, 0, 0, 0, 7, 0x03, 0x00, 0x02};
  CHECK(r.data == keep_in);
  t.flap.set_lock_mode(LockMode::KEEP_OUT);
  CHECK(t.last().data[7] == 0x05);
  t.flap.set_lock_mode(LockMode::LOCKED);
  CHECK(t.last().data[7] == 0x04);
  t.flap.set_lock_mode(LockMode::UNLOCKED);
  CHECK(t.last().data[7] == 0x06);
  CHECK(t.flap.hub_counter() == 409);
}

void test_tags() {
  Rig t;
  const TagCode tag = encode_tag({999, 123456789});
  t.flap.set_tag(1, tag, PROFILE_INDOOR_ONLY);
  const Bytes set = {0x15, 0xcd, 0x5b, 0x07, 0xc0, 0xf9, 0x01, 0x03, 0x01, 0x00};
  CHECK(t.last().kind == 0x11 && t.last().data == set);
  t.flap.remove_tag(2, tag, PROFILE_NORMAL);
  const Bytes del = {0x15, 0xcd, 0x5b, 0x07, 0xc0, 0xf9, 0x01, 0x02, 0x02, 0x01};
  CHECK(t.last().data == del);
}

void test_curfew() {
  Rig t;
  t.now = to_unix({2026, 12, 15, 1, 18, 26});
  t.flap.set_curfew({{21, 0, 5, 0, true}});
  Record r = t.last();
  CHECK(r.kind == 0x12);
  const Bytes one = {0,    0,    0,    0,    0,    0,    7,    0,    0x00, 0x50, 0x1f, 0x6b, 0x00, 0x50, 0x1e,
                     0x6b, 0x03, 0x00, 0x00, 0x42, 0x00, 0x00, 0x00, 0x42, 0x00, 0x06, 0x00, 0x00, 0x42, 0x00,
                     0x00, 0x00, 0x42, 0x00, 0x06, 0x00, 0x00, 0x42, 0x00, 0x00, 0x00, 0x42, 0x00, 0x06};
  CHECK(r.data == one);

  // disabled slots keep their times with mode 06
  t.flap.set_curfew({{21, 0, 5, 0, false}, {12, 0, 13, 0, true}});
  r = t.last();
  CHECK(r.data.size() == 44);
  CHECK(r.data[16] == 0x06);
  CHECK(r.data[25] == 0x03);
  const uint32_t lock2 = r.data[17] | r.data[18] << 8 | r.data[19] << 16 | static_cast<uint32_t>(r.data[20]) << 24;
  CHECK(unpack_datetime(lock2).hour == 12);
  CHECK(r.data[34] == 0x06 && r.data[43] == 0x06);

  t.flap.set_curfew({});
  CHECK(t.last().data[10] == 0x42 && t.last().data[16] == 0x06);

  std::vector<CurfewSlot> many(6, CurfewSlot{1, 0, 2, 0, true});
  t.flap.set_curfew(many);
  CHECK(t.last().data.size() == 44);
}

void test_poll_interval() {
  Rig t;
  t.flap.set_poll_interval(5000);
  const Bytes slow = {0x0b, 0x88, 0x13, 0, 0};
  CHECK(t.last().kind == 0x09 && t.last().data == slow);
  t.flap.set_poll_interval(500);
  const Bytes fast = {0x0b, 0xf4, 0x01, 0, 0};
  CHECK(t.last().data == fast);
}

void test_pending() {
  Rig t;
  t.flap.set_hub_counter(65535);
  CHECK(t.flap.set_poll_interval(500) == 0);
  const int64_t t0 = t.now;
  CHECK(*t.flap.next_deadline() == t0 + 30);

  t.now = t0 + 29;
  t.flap.poll();
  CHECK(t.sent.size() == 1);

  for (int i = 1; i <= 5; i++) {
    t.now = t0 + 30 * i;
    t.flap.poll();
    CHECK(t.sent.size() == static_cast<size_t>(1 + i));
    CHECK(t.sent.back().body == t.sent.front().body);
    CHECK(*t.flap.next_deadline() == t.now + 30);
  }
  CHECK(t.listener.failed.empty());
  t.now = t0 + 180;
  t.flap.poll();
  CHECK(t.sent.size() == 6);
  CHECK(t.listener.failed.size() == 1);
  CHECK(t.listener.failed[0].first == 0x09 && t.listener.failed[0].second == 0);
  CHECK(!t.flap.next_deadline());
  CHECK(t.flap.pending_count() == 0);
}

void test_pending_ack() {
  Rig t;
  t.flap.set_poll_interval(500);
  t.flap.set_lock_mode(LockMode::LOCKED);
  CHECK(t.flap.pending_count() == 2);

  // wrong kind or counter does not clear
  t.feed({make(0x00, 1, {0x11, 0, 0}), make(0x00, 2, {0x09, 0, 0})});
  CHECK(t.flap.pending_count() == 2);
  t.feed({make(0x00, 1, {0x09, 0, 0})});
  CHECK(t.flap.pending_count() == 1);

  t.now += 40;
  t.flap.poll();
  CHECK(t.sent.size() == 3);
  t.feed({make(0x00, 2, {0x11, 0, 0})});
  CHECK(t.flap.pending_count() == 0);
  CHECK(!t.flap.next_deadline());
  t.now += 1000;
  t.flap.poll();
  CHECK(t.sent.size() == 3);
  CHECK(t.listener.failed.empty());
}

void test_on_connected() {
  Rig t;
  t.flap.set_hub_counter(1000);
  t.flap.on_connected();
  CHECK(t.sent.size() == 4);
  const uint8_t kinds[4] = {0x10, 0x0c, 0x0b, 0x0d};
  for (size_t i = 0; i < 4; i++) {
    Record r;
    CHECK(decode_record(t.sent[i].body.data(), t.sent[i].body.size(), r));
    CHECK(r.kind == 0x01 && r.counter == 1001 + i);
    CHECK(r.data.size() == 2 && r.data[0] == kinds[i] && r.data[1] == 0);
  }
  CHECK(t.flap.pending_count() == 4);
}

void test_reset() {
  Rig t;
  t.flap.set_poll_interval(500);
  t.feed({make(0x0c, 7, {0x65, 0x14, 0, 0, 0xe1, 0x0c, 0, 0, 0x1b, 1, 0, 0, 0, 0, 0, 0})});
  CHECK(t.listener.batteries.size() == 1);
  CHECK(t.flap.pending_count() == 1);

  t.flap.reset();
  CHECK(t.flap.pending_count() == 0);
  CHECK(!t.flap.next_deadline());
  t.now += 1000;
  const size_t sent = t.sent.size();
  t.flap.poll();
  CHECK(t.sent.size() == sent);

  t.feed({make(0x0c, 7, {0x65, 0x14, 0, 0, 0xe1, 0x0c, 0, 0, 0x1b, 1, 0, 0, 0, 0, 0, 0})});
  CHECK(t.listener.batteries.size() == 2);
  CHECK(t.flap.hub_counter() == 1);
}

void test_other_cmd_ignored() {
  Rig t;
  const Bytes body = {1, 2, 3};
  t.flap.handle_message(0x13, body.data(), body.size());
  CHECK(t.sent.empty());
}

}  // namespace

int main() {
  test_time();
  test_tag();
  test_records();
  test_ack_and_duplicates();
  test_pet_event();
  test_status_records();
  test_time_sync();
  test_lock_mode();
  test_tags();
  test_curfew();
  test_poll_interval();
  test_pending();
  test_pending_ack();
  test_on_connected();
  test_reset();
  test_other_cmd_ignored();
  std::puts("flap_test: ok");
  return 0;
}
