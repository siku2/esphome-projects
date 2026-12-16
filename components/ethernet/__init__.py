import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
from esphome.components.network import (
    add_use_address,
    get_network_priority,
    require_ipv4,
)
from esphome.const import (
    CONF_DNS1,
    CONF_DNS2,
    CONF_DOMAIN,
    CONF_ENABLE_ON_BOOT,
    CONF_ETHERNET,
    CONF_GATEWAY,
    CONF_ID,
    CONF_MAC_ADDRESS,
    CONF_MANUAL_IP,
    CONF_ON_CONNECT,
    CONF_ON_DISCONNECT,
    CONF_STATIC_IP,
    CONF_SUBNET,
    CONF_USE_ADDRESS,
)
from esphome.core import CORE, CoroPriority, coroutine_with_priority
from esphome.types import ConfigType

# Zephyr-only replacement for the ESPHome ethernet component. The link, PHY and
# MAC come from the board devicetree, so the schema has no pin options.

AUTO_LOAD = ["network"]
DOMAIN = "ethernet"

ETHERNET_IP_STATE_LISTENERS_KEY = "ethernet_ip_state_listeners"


def request_ethernet_ip_state_listener() -> None:
    CORE.data[ETHERNET_IP_STATE_LISTENERS_KEY] = (
        CORE.data.get(ETHERNET_IP_STATE_LISTENERS_KEY, 0) + 1
    )


ethernet_ns = cg.esphome_ns.namespace("ethernet")
EthernetComponent = ethernet_ns.class_("EthernetComponent", cg.Component)

MANUAL_IP_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_STATIC_IP): cv.ipv4address,
        cv.Required(CONF_GATEWAY): cv.ipv4address,
        cv.Required(CONF_SUBNET): cv.ipv4address,
        cv.Optional(CONF_DNS1, default="0.0.0.0"): cv.ipv4address,
        cv.Optional(CONF_DNS2, default="0.0.0.0"): cv.ipv4address,
    }
)


def _validate(config: ConfigType) -> ConfigType:
    if CORE.target_platform != "imxrt":
        raise cv.Invalid("This ethernet component only supports the imxrt platform")
    if CONF_USE_ADDRESS not in config:
        if CONF_MANUAL_IP in config:
            config[CONF_USE_ADDRESS] = str(config[CONF_MANUAL_IP][CONF_STATIC_IP])
        else:
            config[CONF_USE_ADDRESS] = CORE.name + config[CONF_DOMAIN]
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(EthernetComponent),
            cv.Optional(CONF_MANUAL_IP): MANUAL_IP_SCHEMA,
            cv.Optional(CONF_DOMAIN, default=".local"): cv.domain_name,
            cv.Optional(CONF_USE_ADDRESS): cv.string_strict,
            cv.Optional(CONF_MAC_ADDRESS): cv.mac_address,
            cv.Optional(CONF_ENABLE_ON_BOOT, default=True): cv.boolean,
            cv.Optional(CONF_ON_CONNECT): automation.validate_automation(single=True),
            cv.Optional(CONF_ON_DISCONNECT): automation.validate_automation(
                single=True
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate,
    require_ipv4(CONF_ETHERNET),
)


def _manual_ip_table(config: ConfigType) -> list[int]:
    keys = (CONF_STATIC_IP, CONF_GATEWAY, CONF_SUBNET, CONF_DNS1, CONF_DNS2)
    return [octet for key in keys for octet in config[key].packed]


@coroutine_with_priority(CoroPriority.COMMUNICATION)
async def to_code(config: ConfigType) -> None:
    from esphome.components.zephyr import zephyr_add_prj_conf

    var = cg.new_Pvariable(config[CONF_ID])
    if (prio := get_network_priority("ethernet")) is not None:
        cg.set_setup_priority(var, prio)
    await cg.register_component(var, config)

    add_use_address(var, config[CONF_USE_ADDRESS])
    if not config[CONF_ENABLE_ON_BOOT]:
        cg.add(var.set_enable_on_boot(False))
    if mac_address := config.get(CONF_MAC_ADDRESS):
        cg.add(var.set_fixed_mac(mac_address.parts))
    if CONF_MANUAL_IP in config:
        cg.add_define("USE_ETHERNET_MANUAL_IP")
        cg.extern_progmem_array(
            "esphome::ethernet::ETHERNET_MANUAL_IP",
            cg.uint8,
            _manual_ip_table(config[CONF_MANUAL_IP]),
        )
    cg.add_define("USE_ETHERNET")

    if on_connect_config := config.get(CONF_ON_CONNECT):
        cg.add_define("USE_ETHERNET_CONNECT_TRIGGER")
        await automation.build_automation(
            var.get_connect_trigger(), [], on_connect_config
        )
    if on_disconnect_config := config.get(CONF_ON_DISCONNECT):
        cg.add_define("USE_ETHERNET_DISCONNECT_TRIGGER")
        await automation.build_automation(
            var.get_disconnect_trigger(), [], on_disconnect_config
        )
    if ip_state_count := CORE.data.get(ETHERNET_IP_STATE_LISTENERS_KEY, 0):
        cg.add_define("USE_ETHERNET_IP_STATE_LISTENERS")
        cg.add_define("ESPHOME_ETHERNET_IP_STATE_LISTENERS", ip_state_count)

    zephyr_add_prj_conf("NETWORKING", True)
    zephyr_add_prj_conf("NET_L2_ETHERNET", True)
    zephyr_add_prj_conf("NET_MGMT", True)
    zephyr_add_prj_conf("NET_MGMT_EVENT", True)
    zephyr_add_prj_conf("NET_MGMT_EVENT_STACK_SIZE", 2048)
    zephyr_add_prj_conf("NET_HOSTNAME_ENABLE", True)
    zephyr_add_prj_conf("NET_HOSTNAME_DYNAMIC", True)
    if CONF_MANUAL_IP not in config:
        zephyr_add_prj_conf("NET_DHCPV4", True)
        zephyr_add_prj_conf("DNS_RESOLVER", True)
        zephyr_add_prj_conf("NET_DHCPV4_OPTION_DNS_ADDRESS", True)


automation.register_apply_condition(
    "ethernet.connected",
    cv.Schema({cv.GenerateID(): cv.use_id(EthernetComponent)}),
    "is_connected()",
)
