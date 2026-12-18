import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import network
from esphome.components.imxrt.const import DOMAIN, SMP_UDP_PORT
from esphome.components.ota import BASE_OTA_SCHEMA, OTAComponent, ota_to_code
from esphome.components.zephyr import zephyr_add_prj_conf
from esphome.components.zephyr.const import SMP_UDP_LINK_MTU
from esphome.const import CONF_ID
from esphome.core import CoroPriority, coroutine_with_priority
from esphome.types import ConfigType

DEPENDENCIES = [DOMAIN]

ImxrtMcumgrOTAComponent = cg.esphome_ns.namespace("imxrt").class_(
    "McumgrOTAComponent", OTAComponent
)

# The host sends frames of at most SMP_UDP_LINK_MTU bytes, so the device needs
# room for that minus the IPv4 and UDP headers.
UDP_MTU = SMP_UDP_LINK_MTU - 28

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ImxrtMcumgrOTAComponent),
        }
    )
    .extend(BASE_OTA_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA),
    network.require_ipv4(DOMAIN),
)


@coroutine_with_priority(CoroPriority.OTA_UPDATES)
async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await ota_to_code(var, config)
    await cg.register_component(var, config)

    for option in (
        "NET_BUF",
        "NET_SOCKETS",
        "ZCBOR",
        "MCUMGR",
        "MCUMGR_GRP_IMG",
        "MCUMGR_GRP_OS",
        "MCUMGR_GRP_OS_MCUMGR_PARAMS",
        "MCUMGR_GRP_OS_RESET_HOOK",
        "MCUMGR_MGMT_NOTIFICATION_HOOKS",
        "MCUMGR_GRP_IMG_STATUS_HOOKS",
        "MCUMGR_GRP_IMG_UPLOAD_CHECK_HOOK",
        "MCUMGR_TRANSPORT_UDP",
        "MCUMGR_TRANSPORT_UDP_IPV4",
        "STREAM_FLASH",
        "FLASH_MAP",
        "FLASH",
        "IMG_ERASE_PROGRESSIVELY",
    ):
        zephyr_add_prj_conf(option, True)
    zephyr_add_prj_conf("MCUMGR_TRANSPORT_UDP_PORT", SMP_UDP_PORT)
    zephyr_add_prj_conf("MCUMGR_TRANSPORT_UDP_MTU", UDP_MTU)
    zephyr_add_prj_conf("MCUMGR_TRANSPORT_NETBUF_SIZE", UDP_MTU + 64)
    zephyr_add_prj_conf("MCUMGR_TRANSPORT_UDP_STACK_SIZE", 2048)
    zephyr_add_prj_conf("MCUMGR_TRANSPORT_WORKQUEUE_STACK_SIZE", 4096)
