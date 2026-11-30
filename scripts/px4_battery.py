#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Forward one Gazebo pack to a local PX4 SITL instance over MAVLink."""

import argparse
import math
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
    if not (math.isfinite(state.current) and state.current <= 0
            and math.isfinite(state.capacity) and state.capacity > 0
            and 0 <= state.charge <= state.capacity and 0 <= state.percentage <= 1
            and 0 <= state.voltage <= 4.2 * cells):
        raise ValueError("Invalid Gazebo battery reading")
    # PX4 uses remaining charge for warnings. After a protection trip the
    # connected load has no usable charge, even if the cells retain energy.
    remaining = 0 if fields["cutoff"] != "none" else round(100 * state.percentage)
    cell_mv = round(1000 * state.voltage / cells)
    # A large draw can exceed MAVLink's signed 16-bit current field. Mark
    # just the unrepresentable measurement unknown and keep sending cutoffs.
    used_ah = state.capacity - state.charge
    used_mah = round(1000 * used_ah) if used_ah <= 2147483.647 else -1
    current_ca = round(-100 * state.current) if -state.current <= 327.67 else -1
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distro", required=True, choices=["harmonic", "jetty"])
    parser.add_argument("--model", required=True, help="Gazebo model instance name")
    parser.add_argument("--port", type=int, required=True, help="PX4 SITL local UDP port")
    parser.add_argument("--system-id", type=int, default=1, help="PX4 MAV_SYS_ID")
    args = parser.parse_args()
    if not (1 <= args.port <= 65535 and 1 <= args.system_id <= 255):
        parser.error("Use a valid UDP port and a system ID in [1, 255]")
    if args.distro == "harmonic":
        from gz.msgs10.battery_state_pb2 import BatteryState
        from gz.transport13 import Node
    else:
        from gz.msgs.battery_state_pb2 import BatteryState
        from gz.transport import Node

    topic = f"/model/{args.model}/battery/main/state"
    link = mavutil.mavlink_connection(
        f"udpout:127.0.0.1:{args.port}",
        source_system=args.system_id,
        source_component=mavutil.mavlink.MAV_COMP_ID_BATTERY,
    )
    stop = threading.Event()
    error = None

    def forward(state):
        nonlocal error
        try:
            send_status(link.mav, state)
        except (ValueError, KeyError, OverflowError, OSError) as exc:
            error = exc
            stop.set()

    node = Node()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    if not node.subscribe(BatteryState, topic, forward):
        parser.error(f"Cannot subscribe to {topic}")
    print(f"{topic} -> PX4 SITL 127.0.0.1:{args.port}, system {args.system_id}", flush=True)
    try:
        stop.wait()
    except KeyboardInterrupt:
        pass
    finally:
        node.unsubscribe(topic)
        link.close()
    if error is not None:
        sys.exit(f"Cannot forward battery state ({error})")


if __name__ == "__main__":
    main()
