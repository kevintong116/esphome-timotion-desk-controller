import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import ble_client, cover
from esphome.const import CONF_ID

DEPENDENCIES = ["esp32", "ble_client"]

AUTO_LOAD = ["cover"]
MULTI_CONF = True

CONF_TIMOTION_DESK_CONTROLLER_ID = "timotion_desk_controller_id"
CONF_MIN_HEIGHT = "min_height"
CONF_MAX_HEIGHT = "max_height"
CONF_TOLERANCE = "tolerance"
CONF_PROTOCOL = "protocol"

timotion_desk_controller_ns = cg.esphome_ns.namespace("timotion_desk_controller")

TimotionDeskControllerComponent = timotion_desk_controller_ns.class_(
    "TimotionDeskControllerComponent", cg.Component, cover.Cover, ble_client.BLEClientNode
)

ProtocolMode = timotion_desk_controller_ns.enum("ProtocolMode", is_class=True)
PROTOCOL_MODES = {
    "auto": ProtocolMode.AUTO,
    "p1": ProtocolMode.PROTOCOL_1,
    "p2": ProtocolMode.PROTOCOL_2,
}


def _validate_height_range(config):
    if config[CONF_MIN_HEIGHT] >= config[CONF_MAX_HEIGHT]:
        raise cv.Invalid("min_height must be strictly less than max_height")
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(TimotionDeskControllerComponent),
            cv.Optional(CONF_MIN_HEIGHT, default=66.0): cv.float_range(min=30.0, max=200.0),
            cv.Optional(CONF_MAX_HEIGHT, default=130.0): cv.float_range(min=30.0, max=200.0),
            cv.Optional(CONF_TOLERANCE, default=0.3): cv.float_range(min=0.1, max=5.0),
            cv.Optional(CONF_PROTOCOL, default="auto"): cv.enum(PROTOCOL_MODES, lower=True),
        }
    ).extend(ble_client.BLE_CLIENT_SCHEMA),
    _validate_height_range,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await ble_client.register_ble_node(var, config)

    cg.add(var.set_default_min_height_cm(config[CONF_MIN_HEIGHT]))
    cg.add(var.set_default_max_height_cm(config[CONF_MAX_HEIGHT]))
    cg.add(var.set_tolerance_mm(int(round(config[CONF_TOLERANCE] * 10))))
    cg.add(var.set_protocol_mode(config[CONF_PROTOCOL]))
