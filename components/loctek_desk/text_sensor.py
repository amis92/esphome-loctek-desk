import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv

from . import CONF_LOCTEK_DESK_ID, LoctekDesk

DEPENDENCIES = ["loctek_desk"]

CONF_DISPLAY = "display"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk),
        cv.Optional(CONF_DISPLAY): text_sensor.text_sensor_schema(icon="mdi:numeric"),
    }
)


async def to_code(config):
    desk = await cg.get_variable(config[CONF_LOCTEK_DESK_ID])
    if display := config.get(CONF_DISPLAY):
        cg.add(desk.set_display_sensor(await text_sensor.new_text_sensor(display)))
