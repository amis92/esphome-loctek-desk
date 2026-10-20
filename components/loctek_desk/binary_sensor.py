import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import (
    DEVICE_CLASS_LOCK,
    DEVICE_CLASS_MOVING,
    DEVICE_CLASS_PROBLEM,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

from . import CONF_LOCTEK_DESK_ID, LoctekDesk

DEPENDENCIES = ["loctek_desk"]

CONF_MOVING = "moving"
CONF_LIMITS_SUSPECT = "limits_suspect"
CONF_DUTY_CYCLE = "duty_cycle"
CONF_CHILD_LOCK = "child_lock"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk),
        cv.Optional(CONF_MOVING): binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_MOVING),
        # The control box's own height limits may be gone (the guard had to stop
        # the desk, the limits were cleared, or the box asked for a reset).
        cv.Optional(CONF_LIMITS_SUSPECT): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM, entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        # The motors ran more than the duty limit in the last 20 minutes.
        cv.Optional(CONF_DUTY_CYCLE): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM, entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        # On = locked (inverse of HA's lock device class, which is on = unlocked).
        cv.Optional(CONF_CHILD_LOCK): binary_sensor.binary_sensor_schema(icon="mdi:lock"),
    }
)


async def to_code(config):
    desk = await cg.get_variable(config[CONF_LOCTEK_DESK_ID])
    if conf := config.get(CONF_MOVING):
        cg.add(desk.set_moving_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_LIMITS_SUSPECT):
        cg.add(desk.set_limits_suspect_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_DUTY_CYCLE):
        cg.add(desk.set_duty_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
    if conf := config.get(CONF_CHILD_LOCK):
        cg.add(desk.set_child_lock_binary_sensor(await binary_sensor.new_binary_sensor(conf)))
