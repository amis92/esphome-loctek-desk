import esphome.codegen as cg
from esphome.components import button
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_CONFIG, ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_LOCTEK_DESK_ID, DeskAction, LoctekDesk, loctek_desk_ns

DEPENDENCIES = ["loctek_desk"]

DeskButton = loctek_desk_ns.class_("DeskButton", button.Button)

# key: (action, icon, entity category)
BUTTONS = {
    "stop": (DeskAction.ACTION_STOP, "mdi:stop", None),
    "preset_1": (DeskAction.ACTION_PRESET_1, "mdi:numeric-1-box", None),
    "preset_2": (DeskAction.ACTION_PRESET_2, "mdi:numeric-2-box", None),
    "preset_3": (DeskAction.ACTION_PRESET_3, "mdi:human-handsup", None),
    "preset_4": (DeskAction.ACTION_PRESET_4, "mdi:chair-rolling", None),
    "save_preset_1": (DeskAction.ACTION_SAVE_PRESET_1, "mdi:content-save", ENTITY_CATEGORY_CONFIG),
    "save_preset_2": (DeskAction.ACTION_SAVE_PRESET_2, "mdi:content-save", ENTITY_CATEGORY_CONFIG),
    "save_preset_3": (DeskAction.ACTION_SAVE_PRESET_3, "mdi:content-save", ENTITY_CATEGORY_CONFIG),
    "save_preset_4": (DeskAction.ACTION_SAVE_PRESET_4, "mdi:content-save", ENTITY_CATEGORY_CONFIG),
    "wake": (DeskAction.ACTION_WAKE, "mdi:gesture-tap", ENTITY_CATEGORY_DIAGNOSTIC),
    "set_lower_limit": (DeskAction.ACTION_SET_LOWER_LIMIT, "mdi:arrow-collapse-down", ENTITY_CATEGORY_CONFIG),
    "set_upper_limit": (DeskAction.ACTION_SET_UPPER_LIMIT, "mdi:arrow-collapse-up", ENTITY_CATEGORY_CONFIG),
    "clear_limits": (DeskAction.ACTION_CLEAR_LIMITS, "mdi:arrow-expand-vertical", ENTITY_CATEGORY_CONFIG),
    "trust_limits": (DeskAction.ACTION_CLEAR_LIMITS_SUSPECT, "mdi:shield-check", ENTITY_CATEGORY_CONFIG),
}


def _schema(icon, category):
    kwargs = {"icon": icon}
    if category is not None:
        kwargs["entity_category"] = category
    return button.button_schema(DeskButton, **kwargs)


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LOCTEK_DESK_ID): cv.use_id(LoctekDesk),
        **{cv.Optional(key): _schema(icon, cat) for key, (_, icon, cat) in BUTTONS.items()},
    }
)


async def to_code(config):
    cg.add_global(cg.RawStatement('#include "esphome/components/loctek_desk/desk_entities.h"'))
    for key, (action, _, _) in BUTTONS.items():
        if conf := config.get(key):
            b = await button.new_button(conf)
            await cg.register_parented(b, config[CONF_LOCTEK_DESK_ID])
            cg.add(b.set_action(action))
