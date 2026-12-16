#include "esphome/core/defines.h"
#ifdef USE_IMXRT

#include "esphome/core/helpers.h"

#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_if.h>
#include <cstring>

namespace esphome {

void get_mac_address_raw(uint8_t *mac) {  // NOLINT(readability-non-const-parameter)
  struct net_if *iface = net_if_get_first_by_type(&NET_L2_GET_NAME(ETHERNET));
  struct net_linkaddr *addr = iface != nullptr ? net_if_get_link_addr(iface) : nullptr;
  if (addr != nullptr && addr->len == MAC_ADDRESS_SIZE) {
    memcpy(mac, addr->addr, MAC_ADDRESS_SIZE);
  } else {
    memset(mac, 0, MAC_ADDRESS_SIZE);
  }
}

}  // namespace esphome

#endif
