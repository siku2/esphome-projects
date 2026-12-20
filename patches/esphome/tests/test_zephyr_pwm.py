from unittest.mock import patch

import esphome.config_validation as cv
import pytest
from esphome.components.zephyr_pwm import output
from esphome.core import CORE


@pytest.fixture
def esp32():
    CORE.data["core"] = {"target_platform": "esp32"}


def validate(config: dict) -> dict:
    return output.CONFIG_SCHEMA({"id": "pwm_out", **config})


def test_pwm_label_is_accepted():
    config = validate({"pwm": "pwm_led0"})
    assert config["pwm"] == "pwm_led0"
    assert "frequency" not in config


def test_pwm_label_rejects_dashes():
    with pytest.raises(cv.Invalid, match="underscores"):
        validate({"pwm": "pwm-led0"})


def test_pin_and_pwm_are_exclusive():
    with (
        patch.object(
            output.pins,
            "internal_gpio_output_pin_schema",
            return_value={"number": 1, "inverted": False},
        ),
        pytest.raises(cv.Invalid, match="more than one"),
    ):
        validate({"pin": 1, "pwm": "pwm_led0"})


def test_pin_or_pwm_is_required():
    with pytest.raises(cv.Invalid, match="exactly one"):
        validate({})


def test_frequency_is_rejected_with_pwm():
    with pytest.raises(cv.Invalid, match="devicetree sets it"):
        validate({"pwm": "pwm_led0", "frequency": "1kHz"})


def test_pin_mode_requires_nrf52(esp32):
    with pytest.raises(cv.Invalid):
        output._validate_source({"pin": {"number": 1}})


def test_pin_mode_defaults_frequency():
    with patch.object(output.cv, "only_on_nrf52"):
        config = output._validate_source({"pin": {"number": 1}})
    assert config["frequency"] == 1000.0


def test_pin_mode_keeps_given_frequency():
    with patch.object(output.cv, "only_on_nrf52"):
        config = output._validate_source({"pin": {"number": 1}, "frequency": 500.0})
    assert config["frequency"] == 500.0
