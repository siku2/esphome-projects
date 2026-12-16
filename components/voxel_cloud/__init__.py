import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components.light.effects import register_addressable_effect
from esphome.components.light.types import AddressableLightEffect
from esphome.const import CONF_ID, CONF_NAME, CONF_NUM_LEDS

CODEOWNERS = ["@siku2"]

CONF_BANDS = "bands"
CONF_COUNT = "count"
CONF_FIREFLIES = "fireflies"
CONF_SPACING = "spacing"
CONF_DIM_LEVEL = "dim_level"
CONF_PERIOD = "period"
CONF_SLOT_DURATION = "slot_duration"
CONF_THICKNESS = "thickness"
CONF_VOXEL_CLOUD_ID = "voxel_cloud_id"

voxel_cloud_ns = cg.esphome_ns.namespace("voxel_cloud")
VoxelCloud = voxel_cloud_ns.class_("VoxelCloud", cg.Component)
CalibrationEffect = voxel_cloud_ns.class_("CalibrationEffect", AddressableLightEffect)
SpatialEffect = voxel_cloud_ns.class_("SpatialEffect", AddressableLightEffect)
GradientEffect = voxel_cloud_ns.class_("GradientEffect", SpatialEffect)
PlaneEffect = voxel_cloud_ns.class_("PlaneEffect", SpatialEffect)
RippleEffect = voxel_cloud_ns.class_("RippleEffect", SpatialEffect)
ParticleEffect = voxel_cloud_ns.class_("ParticleEffect", AddressableLightEffect)
FirefliesEffect = voxel_cloud_ns.class_("FirefliesEffect", ParticleEffect)
FireworksEffect = voxel_cloud_ns.class_("FireworksEffect", ParticleEffect)
LightningEffect = voxel_cloud_ns.class_("LightningEffect", ParticleEffect)
CandleEffect = voxel_cloud_ns.class_("CandleEffect", ParticleEffect)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(VoxelCloud),
        cv.Required(CONF_NUM_LEDS): cv.int_range(min=1, max=65535),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_num_leds(config[CONF_NUM_LEDS]))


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


SPATIAL_SCHEMA = {
    cv.GenerateID(CONF_VOXEL_CLOUD_ID): cv.use_id(VoxelCloud),
    cv.Optional(CONF_PERIOD, default="3s"): cv.positive_not_null_time_period,
}
THICKNESS = {cv.Optional(CONF_THICKNESS, default=0.1): cv.positive_float}


async def spatial_effect_to_code(config, effect_id):
    var = cg.new_Pvariable(effect_id, config[CONF_NAME])
    cg.add(var.set_parent(await cg.get_variable(config[CONF_VOXEL_CLOUD_ID])))
    cg.add(var.set_period(config[CONF_PERIOD].total_milliseconds))
    return var


@register_addressable_effect(
    "voxel_cloud_gradient",
    GradientEffect,
    "Gradient",
    {**SPATIAL_SCHEMA, cv.Optional(CONF_BANDS, default=1.0): cv.positive_float},
)
async def gradient_effect_to_code(config, effect_id):
    var = await spatial_effect_to_code(config, effect_id)
    cg.add(var.set_bands(config[CONF_BANDS]))
    return var


@register_addressable_effect(
    "voxel_cloud_plane", PlaneEffect, "Plane", {**SPATIAL_SCHEMA, **THICKNESS}
)
async def plane_effect_to_code(config, effect_id):
    var = await spatial_effect_to_code(config, effect_id)
    cg.add(var.set_thickness(config[CONF_THICKNESS]))
    return var


@register_addressable_effect(
    "voxel_cloud_ripple", RippleEffect, "Ripple", {**SPATIAL_SCHEMA, **THICKNESS}
)
async def ripple_effect_to_code(config, effect_id):
    var = await spatial_effect_to_code(config, effect_id)
    cg.add(var.set_thickness(config[CONF_THICKNESS]))
    return var


PARTICLE_SCHEMA = {cv.GenerateID(CONF_VOXEL_CLOUD_ID): cv.use_id(VoxelCloud)}


async def particle_effect_to_code(config, effect_id):
    var = cg.new_Pvariable(effect_id, config[CONF_NAME])
    cg.add(var.set_parent(await cg.get_variable(config[CONF_VOXEL_CLOUD_ID])))
    return var


register_addressable_effect(
    "voxel_cloud_fireflies", FirefliesEffect, "Fireflies", PARTICLE_SCHEMA
)(particle_effect_to_code)
register_addressable_effect(
    "voxel_cloud_fireworks", FireworksEffect, "Fireworks", PARTICLE_SCHEMA
)(particle_effect_to_code)
register_addressable_effect(
    "voxel_cloud_lightning", LightningEffect, "Lightning", PARTICLE_SCHEMA
)(particle_effect_to_code)


@register_addressable_effect(
    "voxel_cloud_candles",
    CandleEffect,
    "Candles",
    {
        **PARTICLE_SCHEMA,
        cv.Optional(CONF_COUNT, default=24): cv.int_range(min=1, max=500),
        cv.Optional(CONF_SPACING, default="35cm"): cv.distance,
        cv.Optional(CONF_FIREFLIES, default=0): cv.int_range(min=0, max=200),
    },
)
async def candle_effect_to_code(config, effect_id):
    var = await particle_effect_to_code(config, effect_id)
    cg.add(var.set_count(config[CONF_COUNT]))
    cg.add(var.set_spacing(config[CONF_SPACING]))
    cg.add(var.set_fireflies(config[CONF_FIREFLIES]))
    return var
