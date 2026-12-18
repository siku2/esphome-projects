import re

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import output
from esphome.components.zephyr import zephyr_add_prj_conf
from esphome.const import CONF_ID
from esphome.types import ConfigType

from .const import DOMAIN

DEPENDENCIES = [DOMAIN]

CONF_PWM = "pwm"

ImxrtPwmOutput = cg.esphome_ns.namespace("imxrt").class_(
    "ImxrtPwmOutput", output.FloatOutput, cg.Component
)

NODE_LABEL = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")


def node_label(value: object) -> str:
    value = cv.string_strict(value)
    if not NODE_LABEL.fullmatch(value):
        raise cv.Invalid(
            "Use the devicetree node label with dashes written as underscores"
        )
    return value


CONFIG_SCHEMA = output.FLOAT_OUTPUT_SCHEMA.extend(
    {
        cv.Required(CONF_ID): cv.declare_id(ImxrtPwmOutput),
        cv.Required(CONF_PWM): node_label,
    }
).extend(cv.COMPONENT_SCHEMA)


def spec_expression(label: str) -> cg.RawExpression:
    return cg.RawExpression(f"PWM_DT_SPEC_GET(DT_NODELABEL({label}))")


async def to_code(config: ConfigType) -> None:
    zephyr_add_prj_conf("PWM", True)
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await output.register_output(var, config)
    cg.add(var.set_spec(spec_expression(config[CONF_PWM])))
