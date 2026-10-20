import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import (
    CONF_MAX_VALUE,
    CONF_MIN_VALUE,
    CONF_STEP,
    DEVICE_CLASS_DISTANCE,
    UNIT_CENTIMETER,
)

from . import CONF_LOCTEK_DESK_ID, LoctekDesk, hub_config, loctek_desk_ns

DEPENDENCIES = ["loctek_desk"]

TargetHeightNumber = loctek_desk_ns.class_("TargetHeightNumber", number.Number, cg.Component)

CONFIG_SCHEMA = (
    number.number_schema(
        TargetHeightNumber,
        icon="mdi:human-male-height-variant",
        device_class=DEVICE_CLASS_DISTANCE,
        unit_of_measurement=UNIT_CENTIMETER,
    )
    .extend(
        {
            cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk),
            cv.Optional(CONF_STEP, default=0.1): cv.positive_float,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    hub = hub_config(config[CONF_LOCTEK_DESK_ID])
    var = await number.new_number(
        config,
        min_value=hub[CONF_MIN_VALUE],
        max_value=hub[CONF_MAX_VALUE],
        step=config[CONF_STEP],
    )
    await cg.register_component(var, config)
    await cg.register_parented(var, config[CONF_LOCTEK_DESK_ID])
    cg.add_global(cg.RawStatement('#include "esphome/components/loctek_desk/desk_entities.h"'))
