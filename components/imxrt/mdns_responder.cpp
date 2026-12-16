#include "esphome/core/defines.h"
#if defined(USE_IMXRT) && defined(USE_IMXRT_MDNS)

#include "esphome/core/helpers.h"

#include <zephyr/init.h>
#include <zephyr/net/dns_sd.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_if.h>
#include <string_view>

// The TXT text is writable. The record only points to it.
static char mdns_txt[] = IMXRT_MDNS_TXT;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

DNS_SD_REGISTER_TCP_SERVICE(esphome_api, IMXRT_MDNS_INSTANCE, "_esphomelib", "local", mdns_txt, IMXRT_MDNS_PORT);

namespace esphome::imxrt {

void update_mdns_mac() {
  static constexpr char KEY[] = "mac=";
  struct net_if *iface = net_if_get_first_by_type(&NET_L2_GET_NAME(ETHERNET));
  if (iface == nullptr) {
    return;
  }
  const struct net_linkaddr *addr = net_if_get_link_addr(iface);
  const size_t pos = std::string_view(mdns_txt, sizeof(mdns_txt) - 1).find(KEY);
  if (pos == std::string_view::npos || addr->len != MAC_ADDRESS_SIZE) {
    return;
  }
  char *mac = mdns_txt + pos + sizeof(KEY) - 1;
  for (size_t i = 0; i < MAC_ADDRESS_SIZE; i++) {
    static constexpr char HEX[] = "0123456789abcdef";
    mac[i * 2] = HEX[addr->addr[i] >> 4];
    mac[i * 2 + 1] = HEX[addr->addr[i] & 0xF];
  }
}

}  // namespace esphome::imxrt

// Runs before the responder announces the service
static int mdns_mac_init() {
  esphome::imxrt::update_mdns_mac();
  return 0;
}
SYS_INIT(mdns_mac_init, APPLICATION, 90);

#endif
