import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_HEIGHT,
    DEVICE_CLASS_DISTANCE,
    ICON_ARROW_EXPAND_VERTICAL,
    STATE_CLASS_MEASUREMENT,
    UNIT_CENTIMETER,
)

from . import CONF_LOCTEK_DESK_ID, LoctekDesk

DEPENDENCIES = ["loctek_desk"]

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk),
        cv.Optional(CONF_HEIGHT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CENTIMETER,
            icon=ICON_ARROW_EXPAND_VERTICAL,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_DISTANCE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    }
)


async def to_code(config):
    desk = await cg.get_variable(config[CONF_LOCTEK_DESK_ID])
    if height := config.get(CONF_HEIGHT):
        cg.add(desk.set_height_sensor(await sensor.new_sensor(height)))
