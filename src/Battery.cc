// SPDX-License-Identifier: BSD-3-Clause
#include "xovium/Battery.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace xovium
{
namespace
{
std::vector<OcvPoint> DefaultCurve(Chemistry chemistry)
{
  // Generic resting voltages per cell. Linear interpolation between samples.
  if (chemistry == Chemistry::LiIon)
    return {{0, 2.90}, {0.05, 3.20}, {0.10, 3.35}, {0.20, 3.50}, {0.40, 3.63},
            {0.60, 3.76}, {0.80, 3.95}, {0.90, 4.07}, {1, 4.20}};
  return {{0, 3.30}, {0.05, 3.55}, {0.10, 3.65}, {0.20, 3.73}, {0.40, 3.80},
          {0.60, 3.87}, {0.80, 4.00}, {0.90, 4.10}, {1, 4.20}};
}

void ValidateCurve(const std::vector<OcvPoint> &curve)
{
  if (curve.size() < 2 || curve.front().soc != 0 || curve.back().soc != 1)
    throw std::invalid_argument("ocv_curve must start at SOC 0 and end at SOC 1");
  double lastSoc = -1;
  double lastV = 0;
  for (const auto &point : curve)
  {
    if (!(point.soc > lastSoc && point.soc <= 1))
      throw std::invalid_argument("ocv_curve SOC must increase strictly from 0 to 1");
    if (!(point.cellV > 0 && point.cellV <= 4.2 && point.cellV >= lastV))
      throw std::invalid_argument("ocv_curve cell voltage must be nondecreasing in (0, 4.2]");
    lastSoc = point.soc;
    lastV = point.cellV;
  }
}
}  // namespace

Battery::Battery(const Pack &config) : pack(config)
{
  if (pack.cells == 0 || pack.cells > 255)
    throw std::invalid_argument("cells must be in [1, 255]");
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
  if (!(pack.maxCurrentA >= 0) || !std::isfinite(pack.maxCurrentA))
    throw std::invalid_argument("max_current_a must be finite and nonnegative");
  if (!(pack.overcurrentDelayS >= 0) || !std::isfinite(pack.overcurrentDelayS))
    throw std::invalid_argument("overcurrent_delay_s must be finite and nonnegative");
  if (pack.ocvCurve.empty())
    pack.ocvCurve = DefaultCurve(pack.chemistry);
  ValidateCurve(pack.ocvCurve);
  Reset();
}

void Battery::Reset()
{
  lowVoltageS = 0;
  overcurrentS = 0;
  reading = {};
  reading.chargeAh = pack.initialSoc * CapacityAh();
  if (reading.chargeAh == 0)
    Disconnect(Cutoff::Empty);
  else
    reading.voltageV = OpenCircuitV();
}

double Battery::OpenCircuitV() const
{
  const auto &curve = pack.ocvCurve;
  const double soc = Soc();
  const auto upper = std::lower_bound(curve.begin() + 1, curve.end(), soc,
      [](const OcvPoint &point, double value) { return point.soc < value; });
  const auto &lower = *(upper - 1);
  const double t = (soc - lower.soc) / (upper->soc - lower.soc);
  return pack.cells * (lower.cellV + t * (upper->cellV - lower.cellV));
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

  if (!std::isfinite(powerW) || powerW < 0)
  {
    Disconnect(Cutoff::Overload);
    return;
  }

  // Limit each integration slice to 0.1% of capacity on coarse steps.
  constexpr double never = std::numeric_limits<double>::infinity();
  const double maxDrawAh = std::max(0.001 * CapacityAh(),
      std::numeric_limits<double>::denorm_min());
  while (dtS > 0)
  {
    // Solve P = I (Voc - I R) on the high-voltage branch. This form also
    // works at zero resistance and avoids cancellation at small loads.
    const double ocv = OpenCircuitV();
    const double discriminant = ocv * ocv - 4 * (pack.resistanceOhm * powerW);
    if (discriminant < 0)
    {
      Disconnect(Cutoff::Overload);
      return;
    }
    reading.voltageV = 0.5 * (ocv + std::sqrt(discriminant));
    reading.currentA = powerW / reading.voltageV;
    if (!std::isfinite(reading.currentA))
    {
      Disconnect(Cutoff::Overload);
      return;
    }

    const bool lowVoltage = reading.voltageV <= pack.cutoffCellV * pack.cells;
    const bool overcurrent = pack.maxCurrentA > 0 && reading.currentA > pack.maxCurrentA;
    const double voltageTripS = lowVoltage ? pack.cutoffDelayS - lowVoltageS : never;
    const double currentTripS = overcurrent ? pack.overcurrentDelayS - overcurrentS : never;
    const double untilTrip = std::min(voltageTripS, currentTripS);

    // An active protection timer can expire inside a physics step. Draw only
    // up to that instant, including zero draw for an immediate trip.
    const double slice = reading.currentA > 0 ? maxDrawAh * 3600 / reading.currentA : never;
    const double elapsed = std::min({dtS, slice, untilTrip});
    // Subtract the slice directly to guarantee progress even if its duration
    // underflows for a tiny pack. A zero-delay trip always takes precedence.
    const double drawn = elapsed == slice && untilTrip > 0 ?
        maxDrawAh : reading.currentA * elapsed / 3600;
    reading.chargeAh = std::max(0.0, reading.chargeAh - drawn);
    if (reading.chargeAh == 0)
    {
      Disconnect(Cutoff::Empty);
      return;
    }
    if (elapsed + 1e-12 >= untilTrip)  // Ignore sub-picosecond timer roundoff.
    {
      Disconnect(voltageTripS <= currentTripS ? Cutoff::Undervoltage : Cutoff::Overcurrent);
      return;
    }
    lowVoltageS = lowVoltage ? lowVoltageS + elapsed : 0;
    overcurrentS = overcurrent ? overcurrentS + elapsed : 0;
    dtS -= elapsed;
  }
}
}  // namespace xovium
