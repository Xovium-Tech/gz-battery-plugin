#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Forward one Gazebo pack to a local PX4 SITL instance over MAVLink."""

import argparse
import signal
import sys
import threading

from pymavlink import mavutil


def send_status(mav, state):
    fields = {item.key: item.value[0] for item in state.header.data if item.value}
    cells = int(fields["cells"])
    if not 1 <= cells <= 10:
        raise ValueError("PX4's MAVLink receiver reads up to 10 cell voltages")
    types = {
        "lipo": mavutil.mavlink.MAV_BATTERY_TYPE_LIPO,
        "li_ion": mavutil.mavlink.MAV_BATTERY_TYPE_LION,
    }
    # PX4 uses remaining charge for warnings. After a protection trip the
    # connected load has no usable charge, even if the cells retain energy.
    remaining = 0 if fields["cutoff"] != "none" else round(100 * state.percentage)
    cell_mv = round(1000 * state.voltage / cells)
    used_mah = round(1000 * (state.capacity - state.charge))
    current_ca = round(-100 * state.current)
    if not (0 <= remaining <= 100 and 0 <= cell_mv <= 4200
            and 0 <= used_mah <= 2147483647 and 0 <= current_ca <= 32767):
        raise ValueError("Battery reading outside MAVLink range")
    mav.battery_status_send(
        id=0,
        battery_function=mavutil.mavlink.MAV_BATTERY_FUNCTION_PROPULSION,
        type=types[fields["chemistry"]],
        temperature=32767,  # Unknown, in centidegrees Celsius.
        voltages=[cell_mv] * cells + [65535] * (10 - cells),
        current_battery=current_ca,
        current_consumed=used_mah,
        energy_consumed=-1,
        battery_remaining=remaining,
    )

