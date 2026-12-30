# © Copyright 2025 Stuart Parmenter
# SPDX-License-Identifier: MIT

from esphome import codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_PORT

CODEOWNERS = ["@stuartparmenter"]
DEPENDENCIES = ["network"]

ddp_ns = cg.esphome_ns.namespace("ddp")
DdpComponent = ddp_ns.class_("DdpComponent", cg.Component)

# Configuration keys
CONF_METRICS = "metrics"

# Shared stream ID registry (used by ddp_canvas and ddp_light)
_used_stream_ids = set()
_next_auto_stream_id = 2


def register_stream_id(stream_id):
    """Register an explicitly specified stream ID."""
    if stream_id in _used_stream_ids:
        raise cv.Invalid(
            f"Duplicate DDP stream ID {stream_id}! Each stream ID must be unique across all ddp_canvas and ddp_light components."
        )
    _used_stream_ids.add(stream_id)


def allocate_stream_id():
    """Allocate the next available auto-generated stream ID."""
    global _next_auto_stream_id

    while _next_auto_stream_id in _used_stream_ids and _next_auto_stream_id < 250:
        _next_auto_stream_id += 1

    if _next_auto_stream_id > 249:
        raise cv.Invalid("Too many DDP streams: exceeded limit (2-249)")

    stream_id = _next_auto_stream_id
    _used_stream_ids.add(stream_id)
    _next_auto_stream_id += 1

    return stream_id


def _consume_ddp_sockets(config):
    """Register socket needs for DDP component (ESPHome 2025.11+)."""
    try:
        from esphome.components import socket

        # DDP needs 1 listening UDP socket
        socket.consume_sockets(1, "ddp")(config)
    except AttributeError:
        # Backwards compatibility: socket.consume_sockets not available in older ESPHome
        pass
    return config


# DDP component schema
CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(DdpComponent),
            cv.Optional(CONF_PORT, default=4048): cv.port,
            cv.Optional(CONF_METRICS, default=False): cv.boolean,
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _consume_ddp_sockets,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_port(config[CONF_PORT]))

    # Define DDP_METRICS build flag if metrics are enabled
    if config[CONF_METRICS]:
        cg.add_build_flag("-DDDP_METRICS")
