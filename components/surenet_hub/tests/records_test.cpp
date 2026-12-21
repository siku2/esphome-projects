#include "../hub_records.h"
#include "test_support.h"

using namespace esphome::surenet_hub;

namespace {

void test_identity_round_trip() {
  surenet::HubConfig hub;
  hub.eui = surenet::test::eui(0x10);
  hub.key_mask = surenet::test::made_up_mask();
  hub.pan_id = 0xabcd;
  const surenet::Eui64 flap = surenet::test::eui(0x30);
  const IdentityRecord record = encode_identity(hub, flap);

  surenet::HubConfig out;
  surenet::Eui64 out_flap{};
  CHECK(decode_identity(record, out, out_flap));
  CHECK(out.eui == hub.eui);
  CHECK(out.key_mask == hub.key_mask);
  CHECK(out.pan_id == 0xabcd);
  CHECK(out_flap == flap);
}

void test_empty_identity_is_not_provisioned() {
  IdentityRecord record{};
  surenet::HubConfig hub;
  surenet::Eui64 flap{};
  CHECK(!decode_identity(record, hub, flap));
}

void test_identity_without_flap_stays_provisioned() {
  surenet::HubConfig hub;
  hub.eui = surenet::test::eui(0x10);
  hub.key_mask = surenet::test::made_up_mask();
  hub.pan_id = 0x1234;
  const IdentityRecord record = encode_identity(hub, surenet::Eui64{});

  surenet::HubConfig out;
  surenet::Eui64 out_flap = surenet::test::eui(0x30);
  CHECK(decode_identity(record, out, out_flap));
  CHECK(out.eui == hub.eui);
  CHECK(out.pan_id == 0x1234);
  CHECK(!has_flap(out_flap));
}

void test_has_flap() {
  CHECK(!has_flap(surenet::Eui64{}));
  CHECK(has_flap(surenet::test::eui(0x30)));
  surenet::Eui64 last{};
  last.back() = 1;
  CHECK(has_flap(last));
}

void test_device_list_round_trip() {
  std::vector<uint8_t> blob;
  for (uint8_t i = 0; i < 3; i++) {
    const surenet::Eui64 mac = surenet::test::eui(0x40 + i * 8);
    blob.insert(blob.end(), mac.begin(), mac.end());
    blob.push_back(static_cast<uint8_t>(6 + i));
  }
  const auto devices = decode_device_list(encode_device_list(blob));
  CHECK(devices.size() == 3);
  CHECK(devices[1].mac == surenet::test::eui(0x48));
  CHECK(devices[2].product_type == 8);
}

void test_empty_device_list() {
  CHECK(decode_device_list(DeviceListRecord{}).empty());
  CHECK(decode_device_list(encode_device_list({})).empty());
}

void test_device_list_is_capped() {
  std::vector<uint8_t> blob((surenet::kMaxDevices + 5) * DEVICE_RECORD_SIZE, 0x11);
  CHECK(decode_device_list(encode_device_list(blob)).size() == surenet::kMaxDevices);
}

void test_corrupt_device_count_is_capped() {
  DeviceListRecord record{};
  record[0] = 0xff;
  CHECK(decode_device_list(record).size() == surenet::kMaxDevices);
}

void test_partial_device_record_is_ignored() {
  std::vector<uint8_t> blob(DEVICE_RECORD_SIZE + 4, 0x22);
  CHECK(decode_devices(blob).size() == 1);
}

void test_counter_round_trip() {
  for (uint32_t value : {0u, 1u, 0x1234u, 0xffffu})
    CHECK(decode_counter(encode_counter(static_cast<uint16_t>(value))) == value);
}

}  // namespace

int main() {
  test_identity_round_trip();
  test_empty_identity_is_not_provisioned();
  test_identity_without_flap_stays_provisioned();
  test_has_flap();
  test_device_list_round_trip();
  test_empty_device_list();
  test_device_list_is_capped();
  test_corrupt_device_count_is_capped();
  test_partial_device_record_is_ignored();
  test_counter_round_trip();
  std::printf("records ok\n");
  return 0;
}
