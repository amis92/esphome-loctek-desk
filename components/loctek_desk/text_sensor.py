import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import CONF_STATUS, ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_LOCTEK_DESK_ID, LoctekDesk

DEPENDENCIES = ["loctek_desk"]

CONF_DISPLAY = "display"
CONF_RESULT = "result"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk),
        # What the handset's display shows: a height, "LoC", "S-", an error code...
        cv.Optional(CONF_DISPLAY): text_sensor.text_sensor_schema(
            icon="mdi:numeric", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        # idle, moving_up, moving_down, to_target, keys, limits_suspect, error
        cv.Optional(CONF_STATUS): text_sensor.text_sensor_schema(icon="mdi:desk"),
        # How the last move ended: reached, near, stopped, limit, stalled,
        # no_height, timeout, guard, collision, duty_cycle, box_error
        cv.Optional(CONF_RESULT): text_sensor.text_sensor_schema(
            icon="mdi:flag-checkered", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
    }
)


async def to_code(config):
    desk = await cg.get_variable(config[CONF_LOCTEK_DESK_ID])
    if conf := config.get(CONF_DISPLAY):
        cg.add(desk.set_display_sensor(await text_sensor.new_text_sensor(conf)))
    if conf := config.get(CONF_STATUS):
        cg.add(desk.set_status_sensor(await text_sensor.new_text_sensor(conf)))
    if conf := config.get(CONF_RESULT):
        cg.add(desk.set_result_sensor(await text_sensor.new_text_sensor(conf)))
