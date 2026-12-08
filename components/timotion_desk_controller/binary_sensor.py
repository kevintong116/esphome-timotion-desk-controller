import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.const import (
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_MOVING,
    DEVICE_CLASS_PROBLEM,
    ENTITY_CATEGORY_DIAGNOSTIC,
)
from . import CONF_TIMOTION_DESK_CONTROLLER_ID, TimotionDeskControllerComponent

DEPENDENCIES = ["timotion_desk_controller"]

CONF_MOVING = "moving"
CONF_HANDSET_PRESSING = "handset_pressing"
CONF_REACHED_UPPER_LIMIT = "reached_upper_limit"
CONF_REACHED_LOWER_LIMIT = "reached_lower_limit"
CONF_ERROR = "error"
CONF_CONNECTED = "connected"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_TIMOTION_DESK_CONTROLLER_ID): cv.use_id(TimotionDeskControllerComponent),
        cv.Optional(CONF_MOVING): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_MOVING,
            icon="mdi:engine",
        ),
        cv.Optional(CONF_HANDSET_PRESSING): binary_sensor.binary_sensor_schema(
            icon="mdi:gesture-tap-button",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_REACHED_UPPER_LIMIT): binary_sensor.binary_sensor_schema(
            icon="mdi:arrow-collapse-up",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_REACHED_LOWER_LIMIT): binary_sensor.binary_sensor_schema(
            icon="mdi:arrow-collapse-down",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_ERROR): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_CONNECTED): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            icon="mdi:bluetooth",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_TIMOTION_DESK_CONTROLLER_ID])

    if moving_conf := config.get(CONF_MOVING):
        sens = await binary_sensor.new_binary_sensor(moving_conf)
        cg.add(hub.set_moving_binary_sensor(sens))

    if handset_conf := config.get(CONF_HANDSET_PRESSING):
        sens = await binary_sensor.new_binary_sensor(handset_conf)
        cg.add(hub.set_handset_pressing_binary_sensor(sens))

    if upper_conf := config.get(CONF_REACHED_UPPER_LIMIT):
        sens = await binary_sensor.new_binary_sensor(upper_conf)
        cg.add(hub.set_reached_upper_limit_binary_sensor(sens))

    if lower_conf := config.get(CONF_REACHED_LOWER_LIMIT):
        sens = await binary_sensor.new_binary_sensor(lower_conf)
        cg.add(hub.set_reached_lower_limit_binary_sensor(sens))

    if error_conf := config.get(CONF_ERROR):
        sens = await binary_sensor.new_binary_sensor(error_conf)
        cg.add(hub.set_error_binary_sensor(sens))

    if connected_conf := config.get(CONF_CONNECTED):
        sens = await binary_sensor.new_binary_sensor(connected_conf)
        cg.add(hub.set_connected_binary_sensor(sens))
