import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_CONFIG

from . import CONF_LOCTEK_DESK_ID, LoctekDesk, loctek_desk_ns

DEPENDENCIES = ["loctek_desk"]

ChildLockSwitch = loctek_desk_ns.class_("ChildLockSwitch", switch.Switch, cg.Component)

CONF_CHILD_LOCK = "child_lock"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk),
        cv.Optional(CONF_CHILD_LOCK): switch.switch_schema(
            ChildLockSwitch, icon="mdi:account-lock", entity_category=ENTITY_CATEGORY_CONFIG
        ).extend(cv.COMPONENT_SCHEMA),
    }
)


async def to_code(config):
    cg.add_global(cg.RawStatement('#include "esphome/components/loctek_desk/desk_entities.h"'))
    if conf := config.get(CONF_CHILD_LOCK):
        var = await switch.new_switch(conf)
        await cg.register_component(var, conf)
        await cg.register_parented(var, config[CONF_LOCTEK_DESK_ID])
