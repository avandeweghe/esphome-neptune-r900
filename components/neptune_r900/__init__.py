from esphome import automation
import esphome.codegen as cg
from esphome.components import cc1101
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@avandeweghe"]
DEPENDENCIES = ["cc1101"]

CONF_CC1101_ID = "cc1101_id"
CONF_METER_ID = "meter_id"
CONF_HOP_FOLLOWING = "hop_following"
CONF_SEARCH_FREQUENCY = "search_frequency"
CONF_SEARCH_BANDWIDTH = "search_bandwidth"
CONF_TRACK_BANDWIDTH = "track_bandwidth"
CONF_ON_MESSAGE = "on_message"

ns = cg.esphome_ns.namespace("neptune_r900")
NeptuneR900 = ns.class_("NeptuneR900", cg.Component, cc1101.CC1101Listener)
R900Message = ns.struct("R900Message")

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(NeptuneR900),
        cv.GenerateID(CONF_CC1101_ID): cv.use_id(cc1101.CC1101Component),
        cv.Optional(CONF_METER_ID, default=0): cv.uint32_t,
        cv.Optional(CONF_HOP_FOLLOWING, default=True): cv.boolean,
        cv.Optional(CONF_SEARCH_FREQUENCY, default="912.38MHz"): cv.All(
            cv.frequency, cv.float_range(min=910e6, max=920e6)
        ),
        cv.Optional(CONF_SEARCH_BANDWIDTH, default="812kHz"): cv.All(
            cv.frequency, cv.float_range(min=58e3, max=812e3)
        ),
        cv.Optional(CONF_TRACK_BANDWIDTH, default="325kHz"): cv.All(
            cv.frequency, cv.float_range(min=58e3, max=812e3)
        ),
        cv.Optional(CONF_ON_MESSAGE): automation.validate_automation(single=True),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    radio = await cg.get_variable(config[CONF_CC1101_ID])
    cg.add(var.set_radio(radio))
    cg.add(var.set_meter_id(config[CONF_METER_ID]))
    cg.add(var.set_hop_following(config[CONF_HOP_FOLLOWING]))
    cg.add(var.set_search_frequency(config[CONF_SEARCH_FREQUENCY]))
    cg.add(var.set_search_bandwidth(config[CONF_SEARCH_BANDWIDTH]))
    cg.add(var.set_track_bandwidth(config[CONF_TRACK_BANDWIDTH]))
    if CONF_ON_MESSAGE in config:
        await automation.build_automation(
            var.get_message_trigger(),
            [(R900Message, "m"), (cg.float_, "rssi"), (cg.bool_, "mine")],
            config[CONF_ON_MESSAGE],
        )
