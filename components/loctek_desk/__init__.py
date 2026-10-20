"""LoctekMotion standing desk control box over its RJ45 serial port."""

from esphome import pins
import esphome.codegen as cg
from esphome.components import time as time_, uart
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_MAX_VALUE, CONF_MIN_VALUE, CONF_TIME_ID

CODEOWNERS = ["@amis92"]
DEPENDENCIES = ["uart"]
MULTI_CONF = True

loctek_desk_ns = cg.esphome_ns.namespace("loctek_desk")
LoctekDesk = loctek_desk_ns.class_("LoctekDesk", cg.Component, uart.UARTDevice)
TxMode = loctek_desk_ns.enum("TxMode")
WakeMode = loctek_desk_ns.enum("WakeMode")
DeskAction = loctek_desk_ns.enum("DeskAction")

CONF_LOCTEK_DESK_ID = "loctek_desk_id"
CONF_WAKE_PIN = "wake_pin"
CONF_WAKE_MODE = "wake_mode"
CONF_SENSE_UART_ID = "sense_uart_id"
CONF_TX_MODE = "tx_mode"
CONF_TX_INTERVAL = "tx_interval"
CONF_RELEASE_FRAMES = "release_frames"
CONF_LOG_FRAMES = "log_frames"
CONF_DUTY_LIMIT = "duty_limit"
CONF_PRESET_TAP = "preset_tap"

TX_MODES = {"answer_polls": TxMode.TX_ON_POLL, "interval": TxMode.TX_INTERVAL}
WAKE_MODES = {"always": WakeMode.WAKE_ALWAYS, "on_demand": WakeMode.WAKE_ON_DEMAND}


def _validate_range(config):
    if config[CONF_MIN_VALUE] >= config[CONF_MAX_VALUE]:
        raise cv.Invalid("min_value must be below max_value")
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(LoctekDesk),
            # The firmware never drives the desk outside this range, whatever the
            # control box allows, and stops anyone else's motion that leaves it.
            cv.Required(CONF_MIN_VALUE): cv.float_range(min=50, max=130),
            cv.Required(CONF_MAX_VALUE): cv.float_range(min=50, max=130),
            cv.Optional(CONF_WAKE_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_WAKE_MODE, default="always"): cv.enum(WAKE_MODES, lower=True),
            cv.Optional(CONF_SENSE_UART_ID): cv.use_id(uart.UARTComponent),
            cv.Optional(CONF_TX_MODE, default="answer_polls"): cv.enum(TX_MODES, lower=True),
            cv.Optional(CONF_TX_INTERVAL, default="50ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=20), max=cv.TimePeriod(milliseconds=200)),
            ),
            cv.Optional(CONF_RELEASE_FRAMES, default=6): cv.int_range(min=1, max=50),
            # Motor heat budget: seconds of running the firmware allows before it
            # refuses new moves. It drains at the box's 2 min on / 18 min off rating.
            cv.Optional(CONF_DUTY_LIMIT, default="110s"): cv.All(
                cv.positive_time_period_seconds,
                cv.Range(max=cv.TimePeriod(seconds=1200)),
            ),
            cv.Optional(CONF_PRESET_TAP, default="250ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=50), max=cv.TimePeriod(milliseconds=1000)),
            ),
            cv.Optional(CONF_LOG_FRAMES, default=False): cv.boolean,
            # A wall clock lets the duty cycle count cooling while the ESP was off.
            cv.Optional(CONF_TIME_ID): cv.use_id(time_.RealTimeClock),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA),
    _validate_range,
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "loctek_desk",
    baud_rate=9600,
    require_tx=True,
    require_rx=True,
    data_bits=8,
    parity="NONE",
    stop_bits=1,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_min_height(config[CONF_MIN_VALUE]))
    cg.add(var.set_max_height(config[CONF_MAX_VALUE]))
    if wake_pin := config.get(CONF_WAKE_PIN):
        cg.add(var.set_wake_pin(await cg.gpio_pin_expression(wake_pin)))
    cg.add(var.set_wake_mode(config[CONF_WAKE_MODE]))
    if sense := config.get(CONF_SENSE_UART_ID):
        cg.add(var.set_sense_uart(await cg.get_variable(sense)))
    cg.add(var.set_tx_mode(config[CONF_TX_MODE]))
    cg.add(var.set_tx_interval(config[CONF_TX_INTERVAL]))
    cg.add(var.set_release_frames(config[CONF_RELEASE_FRAMES]))
    cg.add(var.set_duty_limit(config[CONF_DUTY_LIMIT].total_seconds))
    cg.add(var.set_preset_tap_ms(config[CONF_PRESET_TAP]))
    cg.add(var.set_log_frames(config[CONF_LOG_FRAMES]))
    if time_id := config.get(CONF_TIME_ID):
        cg.add(var.set_clock(await cg.get_variable(time_id)))


def hub_config(desk_id):
    """The validated config of the loctek_desk hub with this id."""
    from esphome.core import CORE

    for conf in CORE.config.get("loctek_desk", []):
        if conf[CONF_ID] == desk_id:
            return conf
    raise cv.Invalid(f"loctek_desk {desk_id} not found")
