import esphome.codegen as cg
from esphome.components import cover
import esphome.config_validation as cv

from . import CONF_LOCTEK_DESK_ID, LoctekDesk, loctek_desk_ns

DEPENDENCIES = ["loctek_desk"]

DeskCover = loctek_desk_ns.class_("DeskCover", cover.Cover, cg.Component)

CONFIG_SCHEMA = (
    cover.cover_schema(DeskCover, icon="mdi:desk")
    .extend({cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk)})
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = await cover.new_cover(config)
    await cg.register_component(var, config)
    await cg.register_parented(var, config[CONF_LOCTEK_DESK_ID])
    cg.add_global(cg.RawStatement('#include "esphome/components/loctek_desk/desk_entities.h"'))
