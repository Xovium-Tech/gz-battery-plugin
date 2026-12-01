// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <vector>

namespace xovium
{
enum class Chemistry { LiPo, LiIon };
enum class Cutoff { None, Empty, Undervoltage, Overload, Overcurrent };

struct OcvPoint
{
  double soc;
  double cellV;
};

struct Pack
{
  Chemistry chemistry{Chemistry::LiPo};
  unsigned int cells{4};
  double capacityMah{5000};
  double initialSoc{1};
  double resistanceOhm{0.02};
  double cutoffCellV{3.2};
  double cutoffDelayS{0.5};
  double maxCurrentA{0};  // Zero disables the pack current limit.
  double overcurrentDelayS{0};
  std::vector<OcvPoint> ocvCurve;  // Empty selects the chemistry default.
};

struct Reading
{
  double chargeAh{0};
  double voltageV{0};
  double currentA{0};  // Positive draw inside the model.
  Cutoff cutoff{Cutoff::None};
};

/// One series pack with an open-circuit voltage curve and lumped resistance.
/// The caller provides electrical power and elapsed simulation time.
class Battery
{
  public: explicit Battery(const Pack &pack);
  public: void Reset();
  public: void Step(double powerW, double dtS);
  public: double CapacityAh() const { return pack.capacityMah / 1000.0; }
  public: double Soc() const { return reading.chargeAh / CapacityAh(); }
  public: const Reading &State() const { return reading; }

  private: double OpenCircuitV() const;
  private: void Disconnect(Cutoff reason);

  private: Pack pack;
  private: Reading reading;
  private: double lowVoltageS{0};
  private: double overcurrentS{0};
};
}  // namespace xovium
