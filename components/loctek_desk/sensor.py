import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_HEIGHT,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_DURATION,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_ARROW_EXPAND_VERTICAL,
    STATE_CLASS_MEASUREMENT,
    UNIT_CENTIMETER,
    UNIT_SECOND,
)

from . import CONF_LOCTEK_DESK_ID, LoctekDesk

DEPENDENCIES = ["loctek_desk"]

CONF_MOTOR_TIME = "motor_time"
CONF_COAST_UP = "coast_up"
CONF_COAST_DOWN = "coast_down"
CONF_PRESETS = [f"preset_{i}_height" for i in range(1, 5)]


def _height_schema(**kwargs):
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_CENTIMETER,
        accuracy_decimals=1,
        device_class=DEVICE_CLASS_DISTANCE,
        state_class=STATE_CLASS_MEASUREMENT,
        **kwargs,
    )


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk),
        cv.Optional(CONF_HEIGHT): _height_schema(icon=ICON_ARROW_EXPAND_VERTICAL),
        # Motor heat: stored running time against the duty-cycle budget.
        cv.Optional(CONF_MOTOR_TIME): sensor.sensor_schema(
            unit_of_measurement=UNIT_SECOND,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_DURATION,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:engine",
        ),
        # Learned coast factors: how far the desk rolls on after a key release,
        # relative to the built-in model.
        cv.Optional(CONF_COAST_UP): sensor.sensor_schema(
            accuracy_decimals=2, entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:arrow-up-bold"
        ),
        cv.Optional(CONF_COAST_DOWN): sensor.sensor_schema(
            accuracy_decimals=2, entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:arrow-down-bold"
        ),
        **{
            cv.Optional(key): _height_schema(icon="mdi:bookmark-outline", entity_category=ENTITY_CATEGORY_DIAGNOSTIC)
            for key in CONF_PRESETS
        },
    }
)


async def to_code(config):
    desk = await cg.get_variable(config[CONF_LOCTEK_DESK_ID])
    if conf := config.get(CONF_HEIGHT):
        cg.add(desk.set_height_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_MOTOR_TIME):
        cg.add(desk.set_motor_time_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_COAST_UP):
        cg.add(desk.set_coast_up_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_COAST_DOWN):
        cg.add(desk.set_coast_down_sensor(await sensor.new_sensor(conf)))
    for i, key in enumerate(CONF_PRESETS):
        if conf := config.get(key):
            cg.add(desk.set_preset_height_sensor(i, await sensor.new_sensor(conf)))
