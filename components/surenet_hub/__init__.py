import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components import (
    binary_sensor,
    button,
    datetime,
    event,
    select,
    sensor,
    switch,
    text,
    text_sensor,
    wifi,
)
from esphome.components import time as time_
from esphome.components.esp32 import (
    VARIANT_ESP32C5,
    VARIANT_ESP32C6,
    add_idf_sdkconfig_option,
    include_builtin_idf_component,
    only_on_variant,
)
from esphome.const import (
    CONF_CHANNEL,
    CONF_DEVICE_ID,
    CONF_ENTITY_CATEGORY,
    CONF_ID,
    CONF_NAME,
    CONF_TIME_ID,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_PRESENCE,
    DEVICE_CLASS_SIGNAL_STRENGTH,
    DEVICE_CLASS_TIMESTAMP,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_VOLT,
)
from esphome.core import CORE
from esphome.cpp_generator import LambdaExpression
from esphome.core.config import Device
from esphome.types import ConfigType

CODEOWNERS = ["@siku2"]
AUTO_LOAD = [
    "binary_sensor",
    "button",
    "datetime",
    "event",
    "select",
    "sensor",
    "switch",
    "task_util",
    "text",
    "text_sensor",
]
DEPENDENCIES = ["time"]

# Guess: the name that the i.MX RT platform component registers as target platform.
PLATFORM_IMXRT = "imxrt"

CONF_LOCK_MODE_OPTIONS = "lock_mode_options"
CONF_PROFILE_OPTIONS = "profile_options"
CONF_PET_LABELS = "pet_labels"
CONF_FLAP_DEVICE_ID = "flap_device_id"
CONF_PETS = "pets"
CONF_SLOT = "slot"
CONF_CHIP = "chip"
CONF_PROFILE = "profile"
CONF_LAST_ENTRY = "last_entry"
CONF_LAST_EXIT = "last_exit"
CONF_TOGGLE = "toggle"
CONF_TIME_INSIDE = "time_inside"
CONF_TIME_OUTSIDE = "time_outside"
CONF_ENTRIES = "entries"
CONF_EXITS = "exits"
CONF_TRIPS = "trips"
CONF_HESITATIONS = "hesitations"
CONF_PREY = "prey"
CONF_PROVISIONED = "provisioned"
CONF_FLAP_CONNECTED = "flap_connected"
CONF_LOCK_MODE = "lock_mode"
CONF_ACTIVE_LOCK_MODE = "active_lock_mode"
CONF_CURFEW_ENABLED = "curfew_enabled"
CONF_CURFEW_LOCK_TIME = "curfew_lock_time"
CONF_CURFEW_UNLOCK_TIME = "curfew_unlock_time"
CONF_BATTERY_VOLTAGE = "battery_voltage"
CONF_FLAP_SIGNAL = "flap_signal"
CONF_HUB_SIGNAL = "hub_signal"
CONF_UNKNOWN_ANIMAL = "unknown_animal"
CONF_UNKNOWN_VISITS = "unknown_visits"
CONF_PREY_DETECTED = "prey_detected"
CONF_PAIRING_MODE = "pairing_mode"
CONF_UNPAIR_FLAP = "unpair_flap"
CONF_FAST_POLLING = "fast_polling"

DEFAULT_LOCK_MODE_OPTIONS = ["unlocked", "keep in", "keep out", "locked"]
DEFAULT_PROFILE_OPTIONS = ["normal", "indoor only"]
MAX_SLOT = 32
UNKNOWN_ANIMAL_EVENT = "detected"

surenet_hub_ns = cg.esphome_ns.namespace("surenet_hub")
SurenetHub = surenet_hub_ns.class_("SurenetHub", cg.Component)
Pet = surenet_hub_ns.class_("Pet")
LockModeSelect = surenet_hub_ns.class_("LockModeSelect", select.Select)
PetProfileSelect = surenet_hub_ns.class_("PetProfileSelect", select.Select)
PetChipText = surenet_hub_ns.class_("PetChipText", text.Text)
UnpairButton = surenet_hub_ns.class_("UnpairButton", button.Button)
PetToggleButton = surenet_hub_ns.class_("PetToggleButton", button.Button)
CurfewSwitch = surenet_hub_ns.class_("CurfewSwitch", switch.Switch)
PairingSwitch = surenet_hub_ns.class_("PairingSwitch", switch.Switch)
FastPollingSwitch = surenet_hub_ns.class_("FastPollingSwitch", switch.Switch)
CurfewTime = surenet_hub_ns.class_("CurfewTime", datetime.TimeEntity)

CHIP_PATTERN = "^([0-9]{1,4}[.][0-9]{12})?$"


def _supported_target(config: ConfigType) -> ConfigType:
    if CORE.is_esp32:
        return only_on_variant(supported=[VARIANT_ESP32C5, VARIANT_ESP32C6])(config)
    if CORE.target_platform == PLATFORM_IMXRT:
        return config
    raise cv.Invalid(f"This component does not run on {CORE.target_platform}")


def _final_validate(config: ConfigType) -> ConfigType:
    if CORE.is_esp32 and "wifi" not in fv.full_config.get():
        raise cv.Invalid("The ESP32 build needs the wifi component")
    return config


def _curfew_times(config: ConfigType) -> ConfigType:
    if (CONF_CURFEW_LOCK_TIME in config) != (CONF_CURFEW_UNLOCK_TIME in config):
        raise cv.Invalid("The curfew needs both a lock time and an unlock time")
    return config


def _unique_slots(pets: list[ConfigType]) -> list[ConfigType]:
    slots = [pet[CONF_SLOT] for pet in pets]
    if len(slots) != len(set(slots)):
        raise cv.Invalid("Each pet needs its own slot")
    return pets


_PET_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(Pet),
        cv.Required(CONF_NAME): cv.string_strict,
        cv.Required(CONF_SLOT): cv.int_range(min=1, max=MAX_SLOT),
    }
)

_PET_LABELS_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_CHIP, default="Chip"): cv.string_strict,
        cv.Optional(CONF_PROFILE, default="Profile"): cv.string_strict,
        cv.Optional(CONF_LAST_ENTRY, default="Last Entry"): cv.string_strict,
        cv.Optional(CONF_LAST_EXIT, default="Last Exit"): cv.string_strict,
        cv.Optional(CONF_TOGGLE, default="Toggle Location"): cv.string_strict,
        cv.Optional(CONF_TIME_INSIDE, default="Time Inside"): cv.string_strict,
        cv.Optional(CONF_TIME_OUTSIDE, default="Time Outside"): cv.string_strict,
        cv.Optional(CONF_ENTRIES, default="Entries"): cv.string_strict,
        cv.Optional(CONF_EXITS, default="Exits"): cv.string_strict,
        cv.Optional(CONF_TRIPS, default="Trips Outside"): cv.string_strict,
        cv.Optional(CONF_HESITATIONS, default="Hesitations"): cv.string_strict,
        cv.Optional(CONF_PREY, default="Prey"): cv.string_strict,
    }
)

_PET_TIME_SCHEMA = sensor.sensor_schema(
    unit_of_measurement="h",
    accuracy_decimals=2,
    device_class=DEVICE_CLASS_DURATION,
    state_class=STATE_CLASS_TOTAL_INCREASING,
)

_PET_COUNT_ICONS = (
    (CONF_ENTRIES, "mdi:import", "set_entries"),
    (CONF_EXITS, "mdi:export", "set_exits"),
    (CONF_TRIPS, "mdi:map-marker-path", "set_trips"),
    (CONF_HESITATIONS, "mdi:help-circle-outline", "set_hesitations"),
    (CONF_PREY, "mdi:rodent", "set_prey"),
)

_UNKNOWN_VISITS_SCHEMA = sensor.sensor_schema(
    accuracy_decimals=0,
    icon="mdi:paw-off",
    state_class=STATE_CLASS_TOTAL_INCREASING,
)

_BATTERY_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_VOLT,
    accuracy_decimals=2,
    device_class=DEVICE_CLASS_VOLTAGE,
    state_class=STATE_CLASS_MEASUREMENT,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

_FLAP_SIGNAL_SCHEMA = sensor.sensor_schema(
    accuracy_decimals=0,
    icon="mdi:signal",
    state_class=STATE_CLASS_MEASUREMENT,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

_HUB_SIGNAL_SCHEMA = sensor.sensor_schema(
    unit_of_measurement="dBm",
    accuracy_decimals=0,
    device_class=DEVICE_CLASS_SIGNAL_STRENGTH,
    state_class=STATE_CLASS_MEASUREMENT,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

_CURFEW_TIME_SCHEMA = datetime.time_schema(CurfewTime).extend(
    {
        cv.Optional(
            CONF_ENTITY_CATEGORY, default=ENTITY_CATEGORY_CONFIG
        ): cv.entity_category
    }
)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(SurenetHub),
            cv.Required(CONF_TIME_ID): cv.use_id(time_.RealTimeClock),
            cv.Optional(CONF_CHANNEL, default=15): cv.int_range(min=11, max=26),
            cv.Optional(
                CONF_LOCK_MODE_OPTIONS, default=DEFAULT_LOCK_MODE_OPTIONS
            ): cv.All(cv.ensure_list(cv.string_strict), cv.Length(min=4, max=4)),
            cv.Optional(CONF_PROFILE_OPTIONS, default=DEFAULT_PROFILE_OPTIONS): cv.All(
                cv.ensure_list(cv.string_strict), cv.Length(min=2, max=2)
            ),
            cv.Optional(CONF_PET_LABELS, default={}): _PET_LABELS_SCHEMA,
            cv.Optional(CONF_FLAP_DEVICE_ID): cv.use_id(Device),
            cv.Optional(CONF_PETS, default=[]): cv.All(
                cv.ensure_list(_PET_SCHEMA), _unique_slots
            ),
            cv.Optional(CONF_PROVISIONED): binary_sensor.binary_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ),
            cv.Optional(CONF_FLAP_CONNECTED): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_CONNECTIVITY,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_LOCK_MODE): select.select_schema(LockModeSelect),
            cv.Optional(CONF_ACTIVE_LOCK_MODE): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ),
            cv.Optional(CONF_CURFEW_ENABLED): switch.switch_schema(
                CurfewSwitch,
                default_restore_mode="RESTORE_DEFAULT_OFF",
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
            cv.Optional(CONF_CURFEW_LOCK_TIME): _CURFEW_TIME_SCHEMA,
            cv.Optional(CONF_CURFEW_UNLOCK_TIME): _CURFEW_TIME_SCHEMA,
            cv.Optional(CONF_BATTERY_VOLTAGE): _BATTERY_SCHEMA,
            cv.Optional(CONF_FLAP_SIGNAL): _FLAP_SIGNAL_SCHEMA,
            cv.Optional(CONF_HUB_SIGNAL): _HUB_SIGNAL_SCHEMA,
            cv.Optional(CONF_UNKNOWN_ANIMAL): event.event_schema(event.Event),
            cv.Optional(CONF_UNKNOWN_VISITS): _UNKNOWN_VISITS_SCHEMA,
            cv.Optional(CONF_PREY_DETECTED): cv.use_id(binary_sensor.BinarySensor),
            cv.Optional(CONF_PAIRING_MODE): switch.switch_schema(
                PairingSwitch,
                default_restore_mode="ALWAYS_OFF",
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
            cv.Optional(CONF_UNPAIR_FLAP): button.button_schema(
                UnpairButton, entity_category=ENTITY_CATEGORY_CONFIG
            ),
            cv.Optional(CONF_FAST_POLLING): switch.switch_schema(
                FastPollingSwitch,
                default_restore_mode="ALWAYS_OFF",
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _curfew_times,
    _supported_target,
)

FINAL_VALIDATE_SCHEMA = _final_validate


def _set_device(conf: ConfigType, device_id) -> None:
    if device_id is not None:
        conf[CONF_DEVICE_ID] = device_id


async def _new_pet(
    hub,
    config: ConfigType,
    labels: ConfigType,
    options: list[str],
    device_id=None,
):
    pet = cg.new_Pvariable(config[CONF_ID])
    name = config[CONF_NAME]
    prefix = f"surenet_pet_{config[CONF_SLOT]}"
    cg.add(pet.set_hub(hub))
    cg.add(pet.set_name(name))
    cg.add(pet.set_slot(config[CONF_SLOT]))

    chip_conf = text.text_schema(
        PetChipText, mode="TEXT", entity_category=ENTITY_CATEGORY_CONFIG
    )({CONF_ID: f"{prefix}_chip", CONF_NAME: f"{name} {labels[CONF_CHIP]}"})
    _set_device(chip_conf, device_id)
    chip = await text.new_text(
        chip_conf, pattern=CHIP_PATTERN, min_length=0, max_length=16
    )
    cg.add(chip.set_parent(pet))
    cg.add(pet.set_chip(chip))

    profile_conf = select.select_schema(
        PetProfileSelect, entity_category=ENTITY_CATEGORY_CONFIG
    )({CONF_ID: f"{prefix}_profile", CONF_NAME: f"{name} {labels[CONF_PROFILE]}"})
    _set_device(profile_conf, device_id)
    profile = await select.new_select(profile_conf, options=options)
    cg.add(profile.set_parent(pet))
    cg.add(pet.set_profile(profile))

    inside_conf = binary_sensor.binary_sensor_schema(
        device_class=DEVICE_CLASS_PRESENCE
    )(
        {CONF_ID: f"{prefix}_inside", CONF_NAME: name}
    )
    _set_device(inside_conf, device_id)
    cg.add(pet.set_inside(await binary_sensor.new_binary_sensor(inside_conf)))

    for key, setter in ((CONF_LAST_ENTRY, pet.set_last_entry), (CONF_LAST_EXIT, pet.set_last_exit)):
        movement_conf = text_sensor.text_sensor_schema(device_class=DEVICE_CLASS_TIMESTAMP)(
            {CONF_ID: f"{prefix}_{key}", CONF_NAME: f"{name} {labels[key]}"}
        )
        _set_device(movement_conf, device_id)
        cg.add(setter(await text_sensor.new_text_sensor(movement_conf)))

    toggle_conf = button.button_schema(
        PetToggleButton,
        entity_category=ENTITY_CATEGORY_CONFIG,
        icon="mdi:swap-horizontal",
    )({CONF_ID: f"{prefix}_toggle", CONF_NAME: f"{name} {labels[CONF_TOGGLE]}"})
    _set_device(toggle_conf, device_id)
    toggle = await button.new_button(toggle_conf)
    cg.add(toggle.set_parent(pet))

    for key, setter in (
        (CONF_TIME_INSIDE, pet.set_time_inside),
        (CONF_TIME_OUTSIDE, pet.set_time_outside),
    ):
        time_conf = _PET_TIME_SCHEMA(
            {CONF_ID: f"{prefix}_{key}", CONF_NAME: f"{name} {labels[key]}"}
        )
        _set_device(time_conf, device_id)
        cg.add(setter(await sensor.new_sensor(time_conf)))
    for key, icon, setter in _PET_COUNT_ICONS:
        count_conf = sensor.sensor_schema(
            accuracy_decimals=0,
            icon=icon,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        )({CONF_ID: f"{prefix}_{key}", CONF_NAME: f"{name} {labels[key]}"})
        _set_device(count_conf, device_id)
        cg.add(getattr(pet, setter)(await sensor.new_sensor(count_conf)))
    return pet


def _zephyr_radio_options() -> None:
    from esphome.components.zephyr import zephyr_add_prj_conf

    # The radio node (SPI, reset, sleep and interrupt pins) comes from the board devicetree.
    zephyr_add_prj_conf("SPI", True)
    zephyr_add_prj_conf("GPIO", True)
    zephyr_add_prj_conf("ENTROPY_GENERATOR", True)
    zephyr_add_prj_conf("CSPRNG_NEEDED", True)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_time(await cg.get_variable(config[CONF_TIME_ID])))
    cg.add(var.set_channel(config[CONF_CHANNEL]))

    lock_options = config[CONF_LOCK_MODE_OPTIONS]
    for index, option in enumerate(lock_options):
        cg.add(var.set_lock_mode_option(index, option))

    if CORE.is_esp32:
        wifi.request_wifi_connect_state_listener()
        for name in ("ieee802154", "esp_hal_ieee802154", "esp_phy", "esp_coex"):
            include_builtin_idf_component(name)
        add_idf_sdkconfig_option("CONFIG_IEEE802154_ENABLED", True)
    else:
        _zephyr_radio_options()

    if conf := config.get(CONF_PROVISIONED):
        cg.add(var.set_provisioned_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_FLAP_CONNECTED):
        cg.add(
            var.set_flap_connected_sensor(await binary_sensor.new_binary_sensor(conf))
        )
    if conf := config.get(CONF_LOCK_MODE):
        lock_mode = await select.new_select(conf, options=lock_options)
        cg.add(lock_mode.set_parent(var))
        cg.add(var.set_lock_mode_select(lock_mode))
    if conf := config.get(CONF_ACTIVE_LOCK_MODE):
        cg.add(var.set_active_lock_mode_sensor(await text_sensor.new_text_sensor(conf)))
    if conf := config.get(CONF_CURFEW_ENABLED):
        curfew = await switch.new_switch(conf)
        cg.add(curfew.set_parent(var))
        cg.add(var.set_curfew_enabled_switch(curfew))
    for key, setter in (
        (CONF_CURFEW_LOCK_TIME, var.set_curfew_lock_time),
        (CONF_CURFEW_UNLOCK_TIME, var.set_curfew_unlock_time),
    ):
        if conf := config.get(key):
            time_entity = await datetime.new_datetime(conf)
            cg.add(time_entity.set_parent(var))
            cg.add(setter(time_entity))
    if conf := config.get(CONF_BATTERY_VOLTAGE):
        cg.add(var.set_battery_voltage_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_FLAP_SIGNAL):
        cg.add(var.set_flap_signal_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_HUB_SIGNAL):
        cg.add(var.set_hub_signal_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_UNKNOWN_ANIMAL):
        unknown = await event.new_event(conf, event_types=[UNKNOWN_ANIMAL_EVENT])
        cg.add(var.set_unknown_animal_event(unknown))
    if conf := config.get(CONF_UNKNOWN_VISITS):
        cg.add(var.set_unknown_visits_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_PREY_DETECTED):
        prey = await cg.get_variable(conf)
        cg.add(
            prey.add_on_state_callback(
                LambdaExpression(
                    f"{var}->on_prey_state(state);", [(bool, "state")], ""
                )
            )
        )
    if conf := config.get(CONF_PAIRING_MODE):
        pairing = await switch.new_switch(conf)
        cg.add(pairing.set_parent(var))
        cg.add(var.set_pairing_mode_switch(pairing))
    if conf := config.get(CONF_UNPAIR_FLAP):
        unpair = await button.new_button(conf)
        cg.add(unpair.set_parent(var))
    if conf := config.get(CONF_FAST_POLLING):
        fast = await switch.new_switch(conf)
        cg.add(fast.set_parent(var))
        cg.add(var.set_fast_polling_switch(fast))

    for pet_conf in config[CONF_PETS]:
        pet = await _new_pet(
            var,
            pet_conf,
            config[CONF_PET_LABELS],
            config[CONF_PROFILE_OPTIONS],
            config.get(CONF_FLAP_DEVICE_ID),
        )
        cg.add(var.add_pet(pet))
