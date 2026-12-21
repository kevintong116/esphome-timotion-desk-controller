import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import button
from esphome.const import DEVICE_CLASS_RESTART, ENTITY_CATEGORY_DIAGNOSTIC
from . import (
    CONF_TIMOTION_DESK_CONTROLLER_ID,
    TimotionDeskControllerComponent,
    timotion_desk_controller_ns,
)

DEPENDENCIES = ["timotion_desk_controller"]

CONF_RESET = "reset"

TimotionResetButton = timotion_desk_controller_ns.class_(
    "TimotionResetButton", button.Button
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_TIMOTION_DESK_CONTROLLER_ID): cv.use_id(
            TimotionDeskControllerComponent
        ),
        cv.Optional(CONF_RESET): button.button_schema(
            TimotionResetButton,
            icon="mdi:restart",
            device_class=DEVICE_CLASS_RESTART,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_TIMOTION_DESK_CONTROLLER_ID])

    if reset_conf := config.get(CONF_RESET):
        btn = await button.new_button(reset_conf)
        cg.add(btn.set_parent(hub))
        cg.add(hub.set_reset_button(btn))
