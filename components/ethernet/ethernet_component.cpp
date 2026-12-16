#include "ethernet_component.h"

#ifdef USE_ETHERNET

#include "esphome/core/application.h"
#include "esphome/core/log.h"

#include <zephyr/net/dhcpv4.h>
#include <zephyr/net/dns_resolve.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/ethernet_mgmt.h>
#include <zephyr/net/hostname.h>

namespace esphome::ethernet {

ESPHOME_LOG_TAG(TAG, "ethernet");

EthernetComponent *global_eth_component;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
static struct net_mgmt_event_callback if_cb;
static struct net_mgmt_event_callback ipv4_cb;
static struct net_mgmt_event_callback carrier_cb;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

EthernetComponent::EthernetComponent() { global_eth_component = this; }

void EthernetComponent::net_event_(struct net_mgmt_event_callback *cb, uint64_t event, struct net_if *iface) {
  // Runs in the net_mgmt thread. The main loop does the work.
  if (global_eth_component != nullptr && iface == global_eth_component->iface_) {
    global_eth_component->enable_loop_soon_any_context();
  }
}

bool EthernetComponent::link_up_() const {
  return this->iface_ != nullptr && net_if_is_up(this->iface_) && net_if_is_carrier_ok(this->iface_);
}

bool EthernetComponent::has_ipv4_() const {
  return this->iface_ != nullptr && net_if_ipv4_get_global_addr(this->iface_, NET_ADDR_PREFERRED) != nullptr;
}

void EthernetComponent::apply_ip_config_() {
#ifdef USE_ETHERNET_MANUAL_IP
  uint8_t b[ETHERNET_MANUAL_IP_SIZE];
  progmem_memcpy(b, ETHERNET_MANUAL_IP, sizeof(b));
  struct net_in_addr addr{};
  struct net_in_addr gateway{};
  struct net_in_addr subnet{};
  memcpy(&addr, b, 4);
  memcpy(&gateway, b + 4, 4);
  memcpy(&subnet, b + 8, 4);
  net_if_ipv4_addr_add(this->iface_, &addr, NET_ADDR_MANUAL, 0);
  net_if_ipv4_set_netmask_by_addr(this->iface_, &addr, &subnet);
  net_if_ipv4_set_gw(this->iface_, &gateway);
  for (size_t i = 0; i < 2; i++) {
    struct net_in_addr dns{};
    memcpy(&dns, b + 12 + i * 4, 4);
    if (dns.s_addr != 0) {
      ESP_LOGD(TAG, "Manual DNS server %u is not applied", static_cast<unsigned>(i + 1));
    }
  }
#else
  net_dhcpv4_start(this->iface_);
#endif
}

void EthernetComponent::setup() {
  this->iface_ = net_if_get_first_by_type(&NET_L2_GET_NAME(ETHERNET));
  if (this->iface_ == nullptr) {
    ESP_LOGE(TAG, "No Ethernet interface");
    this->mark_failed();
    return;
  }

  const std::string &name = App.get_name();
  net_hostname_set(name.c_str(), name.size());

  if (this->fixed_mac_.has_value()) {
    // The link address can only change while the interface is down
    net_if_down(this->iface_);
    int err = net_if_set_link_addr(this->iface_, this->fixed_mac_->data(), MAC_ADDRESS_SIZE, NET_LINK_ETHERNET);
    if (err != 0) {
      ESP_LOGW(TAG, "Setting the MAC address failed: %d", err);
    }
    net_if_up(this->iface_);
  }

  net_mgmt_init_event_callback(&if_cb, net_event_, NET_EVENT_IF_UP | NET_EVENT_IF_DOWN);
  net_mgmt_add_event_callback(&if_cb);
  net_mgmt_init_event_callback(&ipv4_cb, net_event_, NET_EVENT_IPV4_ADDR_ADD | NET_EVENT_IPV4_ADDR_DEL);
  net_mgmt_add_event_callback(&ipv4_cb);
  net_mgmt_init_event_callback(&carrier_cb, net_event_, NET_EVENT_ETHERNET_CARRIER_ON | NET_EVENT_ETHERNET_CARRIER_OFF);
  net_mgmt_add_event_callback(&carrier_cb);

  if (!this->enable_on_boot_) {
    this->disabled_ = true;
    net_if_down(this->iface_);
    return;
  }
  this->apply_ip_config_();
}

void EthernetComponent::loop() {
  const bool link = this->link_up_();
  const bool has_ip = link && this->has_ipv4_();
  const EthernetComponentState target = !link    ? EthernetComponentState::STOPPED
                                        : has_ip ? EthernetComponentState::CONNECTED
                                                 : EthernetComponentState::CONNECTING;
  const EthernetComponentState previous = this->state_;
  if (target != previous) {
    this->state_ = target;
    switch (target) {
      case EthernetComponentState::STOPPED:
        ESP_LOGI(TAG, "Link down");
        break;
      case EthernetComponentState::CONNECTING:
        ESP_LOGI(TAG, "Link up, waiting for an IP address");
        this->status_set_warning(LOG_STR("waiting for IP configuration"));
        break;
      case EthernetComponentState::CONNECTED:
        ESP_LOGI(TAG, "Connected");
        this->dump_connect_params_();
        this->status_clear_warning();
#ifdef USE_ETHERNET_IP_STATE_LISTENERS
        for (auto *listener : this->ip_state_listeners_) {
          listener->on_ip_state(this->get_ip_addresses(), this->get_dns_address(0), this->get_dns_address(1));
        }
#endif
#ifdef USE_ETHERNET_CONNECT_TRIGGER
        this->connect_trigger_.trigger();
#endif
        break;
    }
#ifdef USE_ETHERNET_DISCONNECT_TRIGGER
    if (previous == EthernetComponentState::CONNECTED) {
      this->disconnect_trigger_.trigger();
    }
#endif
  }
  // The next change arrives as a net_mgmt event
  this->disable_loop();
}

void EthernetComponent::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Ethernet:\n"
                "  Connected: %s",
                YESNO(this->is_connected()));
  this->dump_connect_params_();
}

void EthernetComponent::dump_connect_params_() {
  if (this->iface_ == nullptr) {
    return;
  }
  char ip_buf[network::IP_ADDRESS_BUFFER_SIZE];
  char mac_buf[MAC_ADDRESS_PRETTY_BUFFER_SIZE];
  ESP_LOGCONFIG(TAG,
                "  IP Address: %s\n"
                "  Hostname: '%s'\n"
                "  MAC Address: %s",
                this->get_ip_addresses()[0].str_to(ip_buf), App.get_name().c_str(),
                this->get_eth_mac_address_pretty_into_buffer(mac_buf));
}

network::IPAddresses EthernetComponent::get_ip_addresses() {
  network::IPAddresses addresses;
  if (this->iface_ == nullptr) {
    return addresses;
  }
  if (const struct net_in_addr *ip4 = net_if_ipv4_get_global_addr(this->iface_, NET_ADDR_PREFERRED)) {
    addresses[0] = network::IPAddress(ip4->s4_addr[0], ip4->s4_addr[1], ip4->s4_addr[2], ip4->s4_addr[3]);
  }
#if USE_NETWORK_IPV6
  if (const struct net_in6_addr *ip6 = net_if_ipv6_get_ll(this->iface_, NET_ADDR_PREFERRED)) {
    addresses[1] = network::IPAddress(reinterpret_cast<const struct in6_addr *>(ip6));
  }
#endif
  return addresses;
}

network::IPAddress EthernetComponent::get_dns_address(uint8_t num) {
  struct dns_resolve_context *ctx = dns_resolve_get_default();
  if (ctx == nullptr || num >= DNS_RESOLVER_MAX_SERVERS) {
    return {};
  }
  const struct net_sockaddr &server = ctx->servers[num].dns_server;
  if (server.sa_family != NET_AF_INET) {
    return {};
  }
  const struct net_in_addr &ip4 = net_sin(&server)->sin_addr;
  return network::IPAddress(ip4.s4_addr[0], ip4.s4_addr[1], ip4.s4_addr[2], ip4.s4_addr[3]);
}

void EthernetComponent::get_eth_mac_address_raw(uint8_t *mac) {
  struct net_linkaddr *addr = this->iface_ != nullptr ? net_if_get_link_addr(this->iface_) : nullptr;
  if (addr != nullptr && addr->len == MAC_ADDRESS_SIZE) {
    memcpy(mac, addr->addr, MAC_ADDRESS_SIZE);
  } else {
    memset(mac, 0, MAC_ADDRESS_SIZE);
  }
}

const char *EthernetComponent::get_eth_mac_address_pretty_into_buffer(
    std::span<char, MAC_ADDRESS_PRETTY_BUFFER_SIZE> buf) {
  uint8_t mac[MAC_ADDRESS_SIZE];
  this->get_eth_mac_address_raw(mac);
  format_mac_addr_upper(mac, buf.data());
  return buf.data();
}

void EthernetComponent::enable() {
  if (!this->disabled_ || this->iface_ == nullptr) {
    return;
  }
  this->disabled_ = false;
  net_if_up(this->iface_);
  this->apply_ip_config_();
}

void EthernetComponent::disable() {
  if (this->disabled_ || this->iface_ == nullptr) {
    return;
  }
  this->disabled_ = true;
  net_if_down(this->iface_);
}

}  // namespace esphome::ethernet

#endif  // USE_ETHERNET
