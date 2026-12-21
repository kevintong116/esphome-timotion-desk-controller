import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import ENTITY_CATEGORY_CONFIG
from . import (
    CONF_TIMOTION_DESK_CONTROLLER_ID,
    TimotionDeskControllerComponent,
    timotion_desk_controller_ns,
)

DEPENDENCIES = ["timotion_desk_controller"]

CONF_SENSITIVITY = "sensitivity"

TimotionSensitivityNumber = timotion_desk_controller_ns.class_(
    "TimotionSensitivityNumber", number.Number
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_TIMOTION_DESK_CONTROLLER_ID): cv.use_id(
            TimotionDeskControllerComponent
        ),
        cv.Optional(CONF_SENSITIVITY): number.number_schema(
            TimotionSensitivityNumber,
            icon="mdi:vibrate",
            entity_category=ENTITY_CATEGORY_CONFIG,
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_TIMOTION_DESK_CONTROLLER_ID])

    if sensitivity_conf := config.get(CONF_SENSITIVITY):
        num = await number.new_number(sensitivity_conf, min_value=0, max_value=9, step=1)
        cg.add(num.set_parent(hub))
        cg.add(hub.set_sensitivity_number(num))
