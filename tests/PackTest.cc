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
  battery.Step(100, std::numeric_limits<double>::infinity());
  battery.Step(100, std::numeric_limits<double>::quiet_NaN());
  battery.Step(0, 100);
  Near(battery.State().chargeAh, charge);
  Check(battery.State().voltageV > 16.7, "Voltage did not recover after removing load");
  battery.Step(std::numeric_limits<double>::quiet_NaN(), 1);
  Check(battery.State().cutoff == Cutoff::Overload, "Invalid motor load was accepted");
  Near(battery.State().chargeAh, charge);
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

void Protection()
{
  Pack pack;
  pack.resistanceOhm = 0.1;
  pack.cutoffCellV = 3.8;
  pack.cutoffDelayS = 0.5;
  Battery battery(pack);
  battery.Step(300, 0.3);
  battery.Step(5, 0.1);
  battery.Step(300, 0.3);
  Check(battery.State().cutoff == Cutoff::None, "Transient sag latched undervoltage");
  battery.Step(300, 0.2);
  Check(battery.State().cutoff == Cutoff::Undervoltage, "Missed sustained sag");
  const auto charge = battery.State().chargeAh;
  Check(charge > 4.9, "Undervoltage erased residual charge");
  battery.Step(0, 1000);
  Near(battery.State().chargeAh, charge);
  Near(battery.State().voltageV, 0);
  Near(battery.State().currentA, 0);
  battery.Reset();
  Near(battery.Soc(), 1);
  battery.Step(800, 0.001);
  Check(battery.State().cutoff == Cutoff::Overload, "Impossible load was accepted");
  battery.Reset();
  battery.Step(50, 100000);
  Check(battery.State().cutoff == Cutoff::Undervoltage && battery.Soc() > 0.4,
        "Coarse step skipped the low voltage crossing");
  pack.cutoffCellV = 0;
  Battery unprotected(pack);
  unprotected.Step(50, 100000);
  Check(unprotected.State().cutoff == Cutoff::Empty, "Missed depletion");
  Near(unprotected.Soc(), 0);
  pack.initialSoc = 0;
  Check(Battery(pack).State().cutoff == Cutoff::Empty, "Empty pack started connected");
}

void CalibratedCurve()
{
  Pack pack;
  pack.cells = 6;
  pack.ocvCurve = {{0, 3.1}, {0.25, 3.5}, {0.75, 3.9}, {1, 4.1}};
  Near(Battery(pack).State().voltageV, 6 * 4.1);
  pack.initialSoc = 0.25;
  Near(Battery(pack).State().voltageV, 6 * 3.5);
  pack.initialSoc = 0.5;
  pack.resistanceOhm = 0.04;
  Battery battery(pack);
  Near(battery.State().voltageV, 6 * 3.7);
  battery.Step(218, 0.1);
  Near(battery.State().currentA, 10);
  Near(battery.State().voltageV, 21.8);
  battery.Reset();
  Near(battery.State().voltageV, 22.2);
}

void ProtectionTiming()
{
  Pack pack;
  pack.resistanceOhm = 0.08;
  pack.cutoffCellV = 4.1;
  pack.cutoffDelayS = 0;
  Battery instant(pack);
  instant.Step(160, 1);
  Check(instant.State().cutoff == Cutoff::Undervoltage, "Zero-delay cutoff missed");
  Near(instant.Soc(), 1);

  pack.cutoffDelayS = 0.5;
  Battery delayed(pack);
  delayed.Step(160, 1);
  Check(delayed.State().cutoff == Cutoff::Undervoltage, "Expected undervoltage");
  Near(delayed.State().chargeAh, 5 - 10 * 0.5 / 3600);

  // A flat voltage curve gives exactly 10 A at 160 W, independent of SOC.
  pack.ocvCurve = {{0, 4.2}, {1, 4.2}};
  pack.maxCurrentA = 9;
  pack.overcurrentDelayS = 0.3;
  Battery both(pack);
  both.Step(160, 0.2);
  both.Step(160, 0);  // Pausing cannot advance either timer.
  Check(both.State().cutoff == Cutoff::None, "Trip before either deadline");
  both.Step(160, 2);
  Check(both.State().cutoff == Cutoff::Overcurrent, "Earlier current trip lost");
  Near(both.State().chargeAh, 5 - 10 * 0.3 / 3600);
  both.Step(0, 1);
  Check(both.State().cutoff == Cutoff::Overcurrent, "Overcurrent was not latched");
  Near(both.State().voltageV, 0);
  Near(both.State().currentA, 0);

  both.Reset();
  both.Step(160, 0.2);
  both.Step(5, 0.1);
  both.Step(160, 0.2);
  Check(both.State().cutoff == Cutoff::None, "Recovery did not clear the timers");
  both.Step(160, 0.1);
  Check(both.State().cutoff == Cutoff::Overcurrent, "Continuous overcurrent missed");

  // Recover from overcurrent while still below the voltage threshold.
  both.Reset();
  both.Step(160, 0.2);
  both.Step(128, 0.3);
  Check(both.State().cutoff == Cutoff::Undervoltage, "Current recovery reset both timers");

  pack.cutoffCellV = 0;
  pack.maxCurrentA = 10;
  pack.overcurrentDelayS = 0;
  Battery limit(pack);
  limit.Step(160, 0.1);
  Check(limit.State().cutoff == Cutoff::None, "Tripped at the rated current");
  const auto charge = limit.State().chargeAh;
  limit.Step(161, 1);
  Check(limit.State().cutoff == Cutoff::Overcurrent, "Expected immediate current trip");
  Near(limit.State().chargeAh, charge);
  limit.Reset();
  limit.Step(1000, 1);
  Check(limit.State().cutoff == Cutoff::Overload, "Infeasible power must trip first");
}

double Endurance(const Pack &pack, double watts, double dt)
{
  Battery battery(pack);
  double time = 0;
  while (battery.State().cutoff == Cutoff::None && time < 10000)
  {
    battery.Step(watts, dt);
    time += dt;
  }
  Check(time < 10000, "Battery never ran out");
  return time;
}

void FlightLoads()
{
  Pack pack;
  pack.cutoffDelayS = 0;  // Compare capacity without a fixed protection delay.
  const double baseline = Endurance(pack, 320, 0.01);
  Check(std::abs(Endurance(pack, 320, 0.1) - baseline) < 0.2,
        "Integration depends too strongly on step size");
  const auto higherLoad = Endurance(pack, 500, 0.01);
  Check(higherLoad < 0.65 * baseline, "Higher power did not reduce endurance");
  pack.capacityMah = 10000;
  const auto larger = Endurance(pack, 320, 0.01);
  Check(std::abs(larger - baseline * 2) < 0.05, "Capacity scaling failed");
  pack.capacityMah = 5000;
  pack.cells = 6;
  Check(Endurance(pack, 320, 0.01) > 1.45 * baseline, "Series cell count ignored");
  std::cout << "4S at 320 W, 5 Ah = " << baseline << " s, 10 Ah = " << larger
            << " s. 5 Ah at 500 W = " << higherLoad << " s.\n";
}

void InvalidSettings()
{
  const auto reject = [](const Pack &config)
  {
    try { Battery candidate(config); }
    catch (const std::invalid_argument &) { return; }
    throw std::runtime_error("Invalid pack accepted");
  };
  Pack pack;
  pack.cells = 0;
  reject(pack);
  pack = {};
  pack.initialSoc = 1.1;
  reject(pack);
  pack = {};
  pack.capacityMah = 0;
  reject(pack);
  pack = {};
  pack.resistanceOhm = -1;
  reject(pack);
  pack = {};
  pack.cutoffDelayS = std::numeric_limits<double>::quiet_NaN();
  reject(pack);
  pack = {};
  pack.cutoffCellV = 4.2;
  reject(pack);
  pack = {};
  pack.cells = 256;
  reject(pack);
  pack = {};
  pack.maxCurrentA = -1;
  reject(pack);
  pack = {};
  pack.overcurrentDelayS = std::numeric_limits<double>::infinity();
  reject(pack);
  pack = {};
  pack.ocvCurve = {{0, 3.3}};
  reject(pack);
  pack.ocvCurve = {{0.1, 3.3}, {1, 4.2}};
  reject(pack);
  pack.ocvCurve = {{0, 3.3}, {0.9, 4.2}};
  reject(pack);
  pack.ocvCurve = {{0, 3.3}, {0.5, 3.6}, {0.5, 3.7}, {1, 4.2}};
  reject(pack);
  pack.ocvCurve = {{0, 3.3}, {0.5, 3.9}, {1, 3.8}};
  reject(pack);
  pack.ocvCurve = {{0, 3.3}, {1, 4.3}};
  reject(pack);
  pack.ocvCurve = {{0, 3.3}, {1, std::numeric_limits<double>::quiet_NaN()}};
  reject(pack);
}
}  // namespace

int main()
{
  Electrical();
  Protection();
  CalibratedCurve();
  ProtectionTiming();
  FlightLoads();
  InvalidSettings();
}
