# © Copyright 2025 Stuart Parmenter
# SPDX-License-Identifier: MIT

from esphome import codegen as cg
import esphome.config_validation as cv
from esphome.components import light
from esphome.components.ddp import allocate_stream_id, register_stream_id
from esphome.const import CONF_ID, CONF_LIGHT_ID, CONF_TIMEOUT

CODEOWNERS = ["@stuartparmenter"]
DEPENDENCIES = ["ddp", "light"]
MULTI_CONF = True

ddp_ns = cg.esphome_ns.namespace("ddp")
DdpComponent = ddp_ns.class_("DdpComponent", cg.Component)
DdpLight = ddp_ns.class_("DdpLight", cg.Component)

# Configuration keys
CONF_DDP_ID = "ddp_id"
CONF_STREAM = "stream"

# Standalone DDP light renderer schema
CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(DdpLight),
        cv.GenerateID(CONF_DDP_ID): cv.use_id(DdpComponent),
        cv.Required(CONF_LIGHT_ID): cv.use_id(light.AddressableLightState),
        cv.Optional(CONF_STREAM): cv.int_range(min=1, max=249),
        cv.Optional(CONF_TIMEOUT, default="0s"): cv.positive_time_period_milliseconds,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    """Register a standalone DDP light renderer."""
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    parent = await cg.get_variable(config[CONF_DDP_ID])
    cg.add(var.set_parent(parent))

    light_state = await cg.get_variable(config[CONF_LIGHT_ID])
    cg.add(var.set_light(light_state))

    if CONF_STREAM in config:
        stream_id = config[CONF_STREAM]
        register_stream_id(stream_id)
    else:
        stream_id = allocate_stream_id()

    cg.add(var.set_stream_id(stream_id))
    cg.add(var.set_timeout(config[CONF_TIMEOUT]))

    # Register with parent DDP component at codegen time so mDNS has complete info
    cg.add(parent.register_renderer(var))

    return var
