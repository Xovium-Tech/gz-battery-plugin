// SPDX-License-Identifier: BSD-3-Clause
#include "xovium/Battery.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace xovium
{
Battery::Battery(const Pack &config) : pack(config)
{
  if (pack.cells == 0)
    throw std::invalid_argument("cells must be positive");
  if (!(CapacityAh() > 0) || !std::isfinite(CapacityAh()))
    throw std::invalid_argument("capacity_mah must be finite and positive");
  if (!(pack.initialSoc >= 0 && pack.initialSoc <= 1))
    throw std::invalid_argument("initial_soc must be in [0, 1]");
  if (!(pack.resistanceOhm >= 0) || !std::isfinite(pack.resistanceOhm))
    throw std::invalid_argument("resistance_ohm must be finite and nonnegative");
  if (!(pack.cutoffCellV >= 0 && pack.cutoffCellV < 4.2))
    throw std::invalid_argument("cutoff_cell_v must be in [0, 4.2)");
  if (!(pack.cutoffDelayS >= 0) || !std::isfinite(pack.cutoffDelayS))
    throw std::invalid_argument("cutoff_delay_s must be finite and nonnegative");
  Reset();
}

void Battery::Reset()
{
  lowVoltageS = 0;
  reading = {};
  reading.chargeAh = pack.initialSoc * CapacityAh();
  if (reading.chargeAh == 0)
    Disconnect(Cutoff::Empty);
  else
    reading.voltageV = OpenCircuitV();
}

double Battery::OpenCircuitV() const
{
  // Approximate resting cell voltages. These are generic curves, not a
  // characterization of a particular cell or temperature.
  static constexpr std::array<double, 9> charge{
      0.0, 0.05, 0.10, 0.20, 0.40, 0.60, 0.80, 0.90, 1.0};
  static constexpr std::array<double, 9> lipo{
      3.30, 3.55, 3.65, 3.73, 3.80, 3.87, 4.00, 4.10, 4.20};
  static constexpr std::array<double, 9> liIon{
      2.90, 3.20, 3.35, 3.50, 3.63, 3.76, 3.95, 4.07, 4.20};
  const auto &volts = pack.chemistry == Chemistry::LiPo ? lipo : liIon;
  const double soc = Soc();
  const auto upper = std::lower_bound(charge.begin() + 1, charge.end(), soc);
  const auto i = static_cast<std::size_t>(upper - charge.begin());
  const double t = (soc - charge[i-1]) / (charge[i] - charge[i-1]);
  return pack.cells * (volts[i-1] + t * (volts[i] - volts[i-1]));
}

void Battery::Disconnect(Cutoff reason)
{
  reading.cutoff = reason;
  reading.voltageV = 0;
  reading.currentA = 0;
}

void Battery::Step(double powerW, double dtS)
{
  if (reading.cutoff != Cutoff::None || !(dtS > 0) || !std::isfinite(dtS))
    return;

  // Solve P = I (Voc - I R) on the high-voltage branch. This form also
  // works at zero resistance and avoids cancellation at small loads.
  const double ocv = OpenCircuitV();
  const double discriminant = ocv * ocv - 4 * pack.resistanceOhm * powerW;
  if (!std::isfinite(powerW) || powerW < 0 || discriminant < 0)
  {
    Disconnect(Cutoff::Overload);
    return;
  }
  reading.voltageV = 0.5 * (ocv + std::sqrt(discriminant));
  reading.currentA = powerW / reading.voltageV;
  reading.chargeAh = std::max(0.0, reading.chargeAh - reading.currentA * dtS / 3600.0);
  if (reading.chargeAh == 0)
    Disconnect(Cutoff::Empty);
  else if (reading.voltageV <= pack.cutoffCellV * pack.cells)
  {
    lowVoltageS += dtS;
    if (lowVoltageS >= pack.cutoffDelayS)
      Disconnect(Cutoff::Undervoltage);
  }
  else
    lowVoltageS = 0;
}
}  // namespace xovium
