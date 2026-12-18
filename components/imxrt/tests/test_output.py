import esphome.config_validation as cv
import pytest


def test_node_label_accepts_identifier(pwm_output):
    assert pwm_output.node_label("led1_green") == "led1_green"


@pytest.mark.parametrize("label", ["led-1", "1led", "", "a b", "a)"])
def test_node_label_rejects_other_text(pwm_output, label):
    with pytest.raises(cv.Invalid):
        pwm_output.node_label(label)


def test_schema_requires_pwm(pwm_output):
    with pytest.raises(cv.Invalid):
        pwm_output.CONFIG_SCHEMA({"id": "led"})


def test_schema_keeps_label(pwm_output):
    config = pwm_output.CONFIG_SCHEMA({"id": "led", "pwm": "led1_red"})
    assert config["pwm"] == "led1_red"


def test_spec_expression_reads_devicetree_node(pwm_output):
    expression = pwm_output.spec_expression("led1_red")
    assert str(expression) == "PWM_DT_SPEC_GET(DT_NODELABEL(led1_red))"
