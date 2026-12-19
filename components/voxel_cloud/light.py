import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import light
from esphome.const import (
    CONF_MAX_REFRESH_RATE,
    CONF_NUM_LEDS,
    CONF_OFFSET,
    CONF_OUTPUT_ID,
    CONF_PORT,
    PLATFORM_HOST,
)

from . import voxel_cloud_ns

CONF_TARGET = "target"

DdpLightOutput = voxel_cloud_ns.class_(
    "DdpLightOutput", light.AddressableLight, cg.Component
)

CONFIG_SCHEMA = cv.All(
    cv.only_on(PLATFORM_HOST),
    light.ADDRESSABLE_LIGHT_SCHEMA.extend(
        {
            cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(DdpLightOutput),
            cv.Required(CONF_NUM_LEDS): cv.positive_not_null_int,
            cv.Optional(CONF_OFFSET, default=0): cv.positive_int,
            cv.Optional(CONF_TARGET, default="127.0.0.1"): cv.ipv4address,
            cv.Optional(CONF_PORT, default=4048): cv.port,
            cv.Optional(
                CONF_MAX_REFRESH_RATE, default="20ms"
            ): cv.positive_time_period_microseconds,
        }
    ).extend(cv.COMPONENT_SCHEMA),
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_OUTPUT_ID])
    await light.register_light(var, config)
    await cg.register_component(var, config)
    cg.add(var.set_num_leds(config[CONF_NUM_LEDS]))
    cg.add(var.set_offset(config[CONF_OFFSET]))
    cg.add(var.set_target(str(config[CONF_TARGET]), config[CONF_PORT]))
    cg.add(var.set_max_refresh_rate(config[CONF_MAX_REFRESH_RATE]))
