# SPDX-License-Identifier: BSD-3-Clause
import io
import unittest
from types import SimpleNamespace

from pymavlink import mavutil
from scripts.px4_battery import send_status


def sample(cells=4, cutoff="none"):
    fields = {"cells": str(cells), "cutoff": cutoff, "chemistry": "lipo"}
    return SimpleNamespace(
        header=SimpleNamespace(data=[SimpleNamespace(key=k, value=[v]) for k, v in fields.items()]),
        voltage=15.2 if cutoff == "none" else 0,
        current=-12.34 if cutoff == "none" else 0,
        capacity=5.0,
        charge=3.1,
        percentage=0.62,
    )


class BridgeTest(unittest.TestCase):
    def decode(self, state):
        buffer = io.BytesIO()
        mav = mavutil.mavlink.MAVLink(buffer, srcSystem=23, srcComponent=180)
        send_status(mav, state)
        return mav.parse_char(buffer.getvalue())

    def test_wire_units(self):
        message = self.decode(sample())
        self.assertEqual(message.get_type(), "BATTERY_STATUS")
        self.assertEqual((message.get_srcSystem(), message.get_srcComponent()), (23, 180))
        self.assertEqual(message.voltages, [3800] * 4 + [65535] * 6)
        self.assertEqual(message.current_battery, 1234)
        self.assertEqual(message.current_consumed, 1900)
        self.assertEqual(message.battery_remaining, 62)
