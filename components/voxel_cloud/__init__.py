import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components.light.effects import register_addressable_effect
from esphome.components.light.types import AddressableLightEffect
from esphome.const import CONF_NAME

CODEOWNERS = ["@siku2"]

CONF_DIM_LEVEL = "dim_level"
CONF_SLOT_DURATION = "slot_duration"

voxel_cloud_ns = cg.esphome_ns.namespace("voxel_cloud")
CalibrationEffect = voxel_cloud_ns.class_("CalibrationEffect", AddressableLightEffect)

CONFIG_SCHEMA = cv.Schema({})


async def to_code(config):
    pass


@register_addressable_effect(
    "voxel_cloud_calibration",
    CalibrationEffect,
    "Calibration",
    {
        cv.Optional(
            CONF_SLOT_DURATION, default="100ms"
        ): cv.positive_not_null_time_period,
        cv.Optional(CONF_DIM_LEVEL, default="25%"): cv.percentage,
    },
)
async def calibration_effect_to_code(config, effect_id):
    var = cg.new_Pvariable(effect_id, config[CONF_NAME])
    cg.add(var.set_slot_duration(config[CONF_SLOT_DURATION].total_milliseconds))
    cg.add(var.set_dim_level(config[CONF_DIM_LEVEL]))
    return var
