import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    DEVICE_CLASS_BATTERY,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_PERCENT,
)
from . import CONF_TIMOTION_DESK_CONTROLLER_ID, TimotionDeskControllerComponent

DEPENDENCIES = ["timotion_desk_controller"]

CONF_HEIGHT = "height"
CONF_MIN_HEIGHT = "min_height"
CONF_MAX_HEIGHT = "max_height"
CONF_BATTERY = "battery"
CONF_SENSITIVITY = "sensitivity"
CONF_MEMORY_1 = "memory_1"
CONF_MEMORY_2 = "memory_2"
CONF_MEMORY_3 = "memory_3"
CONF_MEMORY_4 = "memory_4"

UNIT_CENTIMETER = "cm"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_TIMOTION_DESK_CONTROLLER_ID): cv.use_id(TimotionDeskControllerComponent),
        cv.Optional(CONF_HEIGHT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CENTIMETER,
            icon="mdi:arrow-up-down",
            accuracy_decimals=1,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_MIN_HEIGHT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CENTIMETER,
            icon="mdi:format-vertical-align-bottom",
            accuracy_decimals=1,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_MAX_HEIGHT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CENTIMETER,
            icon="mdi:format-vertical-align-top",
            accuracy_decimals=1,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_BATTERY): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_BATTERY,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_SENSITIVITY): sensor.sensor_schema(
            icon="mdi:vibrate",
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_MEMORY_1): sensor.sensor_schema(
            unit_of_measurement=UNIT_CENTIMETER,
            icon="mdi:numeric-1-box-outline",
            accuracy_decimals=1,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_MEMORY_2): sensor.sensor_schema(
            unit_of_measurement=UNIT_CENTIMETER,
            icon="mdi:numeric-2-box-outline",
            accuracy_decimals=1,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_MEMORY_3): sensor.sensor_schema(
            unit_of_measurement=UNIT_CENTIMETER,
            icon="mdi:numeric-3-box-outline",
            accuracy_decimals=1,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_MEMORY_4): sensor.sensor_schema(
            unit_of_measurement=UNIT_CENTIMETER,
            icon="mdi:numeric-4-box-outline",
            accuracy_decimals=1,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_TIMOTION_DESK_CONTROLLER_ID])

    if height_conf := config.get(CONF_HEIGHT):
        sens = await sensor.new_sensor(height_conf)
        cg.add(hub.set_height_sensor(sens))

    if min_height_conf := config.get(CONF_MIN_HEIGHT):
        sens = await sensor.new_sensor(min_height_conf)
        cg.add(hub.set_min_height_sensor(sens))

    if max_height_conf := config.get(CONF_MAX_HEIGHT):
        sens = await sensor.new_sensor(max_height_conf)
        cg.add(hub.set_max_height_sensor(sens))

    if battery_conf := config.get(CONF_BATTERY):
        sens = await sensor.new_sensor(battery_conf)
        cg.add(hub.set_battery_sensor(sens))

    if sensitivity_conf := config.get(CONF_SENSITIVITY):
        sens = await sensor.new_sensor(sensitivity_conf)
        cg.add(hub.set_sensitivity_sensor(sens))

    for idx, key in enumerate((CONF_MEMORY_1, CONF_MEMORY_2, CONF_MEMORY_3, CONF_MEMORY_4)):
        if mem_conf := config.get(key):
            sens = await sensor.new_sensor(mem_conf)
            cg.add(hub.set_memory_sensor(idx, sens))
