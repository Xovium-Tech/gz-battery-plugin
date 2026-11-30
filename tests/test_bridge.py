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

    def test_open_circuit(self):
        for reason in ("undervoltage", "overcurrent", "overload"):
            with self.subTest(reason=reason):
                message = self.decode(sample(cutoff=reason))
                self.assertEqual(message.battery_remaining, 0)
                self.assertEqual(message.current_battery, 0)
                self.assertEqual(message.voltages[:4], [0] * 4)
                self.assertEqual(message.current_consumed, 1900)

    def test_out_of_range_measurements_keep_other_fields(self):
        state = sample()
        state.current = -327.67
        self.assertEqual(self.decode(state).current_battery, 32767)
        state.current = -330
        message = self.decode(state)
        self.assertEqual(message.current_battery, -1)
        self.assertEqual(message.battery_remaining, 62)
        self.assertEqual(message.current_consumed, 1900)
        self.assertEqual(message.voltages[0], 3800)
        state.capacity = 3_000_000
        self.assertEqual(self.decode(state).current_consumed, -1)

    def test_reject_invalid_readings_before_rounding(self):
        for field, value in (("current", float("-inf")), ("current", 0.001),
                             ("capacity", 0), ("charge", 5.0001),
                             ("percentage", float("nan")), ("voltage", -0.0001)):
            with self.subTest(field=field, value=value):
                state = sample()
                setattr(state, field, value)
                with self.assertRaises(ValueError):
                    self.decode(state)

    def test_reject_unsupported_pack(self):
        with self.assertRaises(ValueError):
            self.decode(sample(cells=12))
