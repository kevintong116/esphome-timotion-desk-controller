import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import (
    CONF_MAX_VALUE,
    CONF_MIN_VALUE,
    CONF_STEP,
    ENTITY_CATEGORY_CONFIG,
)
from . import (
    CONF_TIMOTION_DESK_CONTROLLER_ID,
    TimotionDeskControllerComponent,
    timotion_desk_controller_ns,
)

DEPENDENCIES = ["timotion_desk_controller"]

CONF_SENSITIVITY = "sensitivity"
CONF_TARGET_HEIGHT = "target_height"

UNIT_CENTIMETER = "cm"

TimotionSensitivityNumber = timotion_desk_controller_ns.class_(
    "TimotionSensitivityNumber", number.Number
)
TimotionTargetHeightNumber = timotion_desk_controller_ns.class_(
    "TimotionTargetHeightNumber", number.Number
)


def _validate_target_height(config):
    if (
        CONF_MIN_VALUE in config
        and CONF_MAX_VALUE in config
        and config[CONF_MIN_VALUE] >= config[CONF_MAX_VALUE]
    ):
        raise cv.Invalid("min_value must be strictly less than max_value")
    return config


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
        cv.Optional(CONF_TARGET_HEIGHT): cv.All(
            number.number_schema(
                TimotionTargetHeightNumber,
                icon="mdi:arrow-up-down",
                unit_of_measurement=UNIT_CENTIMETER,
            ).extend(
                {
                    cv.Optional(CONF_MIN_VALUE): cv.float_range(min=30.0, max=200.0),
                    cv.Optional(CONF_MAX_VALUE): cv.float_range(min=30.0, max=200.0),
                    cv.Optional(CONF_STEP, default=0.1): cv.float_range(
                        min=0.1, max=10.0
                    ),
                }
            ),
            _validate_target_height,
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_TIMOTION_DESK_CONTROLLER_ID])

    if sensitivity_conf := config.get(CONF_SENSITIVITY):
        num = await number.new_number(sensitivity_conf, min_value=0, max_value=9, step=1)
        cg.add(num.set_parent(hub))
        cg.add(hub.set_sensitivity_number(num))

    if target_conf := config.get(CONF_TARGET_HEIGHT):
        min_val = target_conf.get(CONF_MIN_VALUE, 66.0)
        max_val = target_conf.get(CONF_MAX_VALUE, 130.0)
        num = await number.new_number(
            target_conf,
            min_value=min_val,
            max_value=max_val,
            step=target_conf[CONF_STEP],
        )
        cg.add(num.set_parent(hub))
        cg.add(hub.set_target_height_number(num))
        if CONF_MIN_VALUE in target_conf:
            cg.add(hub.set_target_height_custom_min(True))
        if CONF_MAX_VALUE in target_conf:
            cg.add(hub.set_target_height_custom_max(True))
