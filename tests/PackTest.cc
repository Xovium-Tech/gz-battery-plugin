// SPDX-License-Identifier: BSD-3-Clause
#include "xovium/Battery.hh"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
using namespace xovium;

void Check(bool ok, const char *why)
{
  if (!ok)
    throw std::runtime_error(why);
}

void Near(double measured, double expected)
{
  Check(std::abs(measured - expected) < 1e-9, "Unexpected electrical reading");
}

void Electrical()
{
  Pack pack;
  pack.resistanceOhm = 0.08;
  Battery battery(pack);
  Near(battery.State().voltageV, 16.8);
  battery.Step(160, 1);
  Near(battery.State().voltageV, 16.0);
  Near(battery.State().currentA, 10.0);
  Near(battery.State().chargeAh, 5 - 10.0 / 3600.0);
  const double charge = battery.State().chargeAh;
  battery.Step(100, 0);
  battery.Step(100, -1);
  battery.Step(0, 100);
  Near(battery.State().chargeAh, charge);
  Check(battery.State().voltageV > 16.7, "Voltage did not recover after removing load");
  pack.resistanceOhm = 0;
  pack.cells = 6;
  pack.initialSoc = 0.4;
  pack.chemistry = Chemistry::LiIon;
  Battery ion(pack);
  ion.Step(6 * 3.63 * 5, 1);
  Near(ion.State().voltageV, 6 * 3.63);
  Near(ion.State().currentA, 5);
  Near(ion.State().chargeAh, 2 - 5.0 / 3600.0);
}

}  // namespace

int main()
{
  Electrical();
}
