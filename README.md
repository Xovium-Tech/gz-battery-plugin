# Gazebo Battery Plugin

[![Build and test](https://github.com/Xovium-Tech/gz-battery-plugin/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/Xovium-Tech/gz-battery-plugin/actions/workflows/build.yml)
[![Latest release](https://img.shields.io/badge/release-v0.2.0-blue)](https://github.com/Xovium-Tech/gz-battery-plugin/releases/latest)

Simulate a drone battery in **Gazebo Harmonic or Jetty**. The plugin measures
rotor speeds, estimates power draw and tracks the charge and loaded voltage of
each aircraft’s pack. You can supply a measured voltage curve and set a pack
current limit. Depletion, sustained low voltage, overcurrent or an impossible
power demand cuts propulsion even if the controller keeps requesting thrust.

[![Watch the measured flight traces for two battery capacities](https://github.com/Xovium-Tech/gz-battery-plugin/blob/main/docs/preview.gif?raw=true)](https://github.com/Xovium-Tech/gz-battery-plugin/blob/main/docs/flight.mp4)

The flight test starts two identical quads at **0.5% charge** to show cutoff
in seconds. The 5 Ah pack stopped the motors at 3.76 s and the 10 Ah pack at
7.50 s. Both quads descended under gravity. These are simulated results.

## Supported Gazebo versions

| Target | Simulator | Local test environment |
| --- | --- | --- |
| `harmonic` | Gazebo Harmonic, gz-sim8 | Ubuntu 24.04, 8.15.0 |
| `jetty` | Gazebo Jetty, gz-sim10 | Ubuntu 24.04, 10.6.0 |

Use a separate build for each release. The plugin supports the stock
`gz::sim::systems::MulticopterMotorModel` in velocity mode, including
single-propeller aircraft that use this system. It requires no ROS or autopilot.

## 1. Install dependencies

Follow the official installation instructions for
[Harmonic](https://gazebosim.org/docs/harmonic/install_ubuntu/) or
[Jetty](https://gazebosim.org/docs/jetty/install_ubuntu/). With the Gazebo
package repository configured, install the build tools and the matching set
of development packages.

```bash
sudo apt update
sudo apt install build-essential cmake git

# Harmonic
sudo apt install libgz-sim8-dev libgz-plugin2-dev libgz-transport13-dev libgz-msgs10-dev

# Jetty
sudo apt install libgz-sim10-dev libgz-plugin4-dev libgz-transport15-dev libgz-msgs12-dev
```

## 2. Get the source and build

Clone with an SSH key that has access to this private repository.

```bash
git clone --depth 1 git@github.com:Xovium-Tech/gz-battery-plugin.git
cd gz-battery-plugin
```

Alternatively, extract `gz-battery-plugin-v0.2.0.zip` from the
[latest release](https://github.com/Xovium-Tech/gz-battery-plugin/releases/latest)
and open a terminal in the extracted directory.

Run one pair of commands in Bash. Source the matching setup file in each new
terminal where you run Gazebo, PX4 or the topic commands.

```bash
# Harmonic
./build.sh harmonic
source build-harmonic/setup.bash

# Jetty
./build.sh jetty
source build-jetty/setup.bash
```

The helper builds `libDroneBatterySystem.so` in Release mode with two jobs.
Set `JOBS=4` to change parallelism. The setup file prepends its build directory
to `GZ_SIM_SYSTEM_PLUGIN_PATH`. If both Gazebo message versions share the
Ubuntu descriptor directory, it selects only the matching descriptors for that
shell. It leaves the system installation unchanged.

## 3. Add a pack to a drone

Paste the following block inside the `<model>` that declares the motor
plugins, alongside those plugins. You can also add it inside the world’s
`<include>` for an existing model such as `model://x500`. Keep the motor
topics and controller unchanged.

```xml
<plugin filename="libDroneBatterySystem.so" name="xovium::DroneBatterySystem">
  <chemistry>lipo</chemistry>
  <cells>4</cells>
  <capacity_mah>5000</capacity_mah>
  <initial_soc>1.0</initial_soc>
  <resistance_ohm>0.020</resistance_ohm>
  <cutoff_cell_v>3.2</cutoff_cell_v>
  <cutoff_delay_s>0.5</cutoff_delay_s>
  <avionics_w>5</avionics_w>
  <motor_efficiency>0.80</motor_efficiency>
  <motor_reference_voltage_v>14.8</motor_reference_voltage_v>
</plugin>
```

Start the world as usual. On a PC with both releases installed, select
`gz sim --force-version 8` for Harmonic or `gz sim --force-version 10` for
Jetty. Use `-v 3` to check the detected motor count and cutoff reason.

### Quick flight from a checkout

The [flight world](https://github.com/Xovium-Tech/gz-battery-plugin/blob/main/examples/flight.sdf)
contains a 2 kg quad and needs no external models. For Harmonic, run the three
commands in separate terminals after sourcing `build-harmonic/setup.bash`.

```bash
# Terminal 1. Add -s for a headless flight.
gz sim --force-version 8 -r -v 3 examples/flight.sdf

# Terminal 2. Watch the pack.
gz topic --force-version 13 -e -t /model/quad/battery/main/state

# Terminal 3. Request 770 rad/s from all four motors.
gz topic --force-version 13 -t /quad/command/motor_speed -m gz.msgs.Actuators -p 'velocity: [770, 770, 770, 770]'
```

For Jetty, source `build-jetty/setup.bash` and use `--force-version 10` for
`gz sim` and `--force-version 15` for `gz topic`. The quad climbs and falls
after about 3.8 seconds of motor operation. Reset the world for a fresh pack.

The [X500 world](https://github.com/Xovium-Tech/gz-battery-plugin/blob/main/examples/x500.sdf)
uses an existing `x500` and `x500_base` from your `GZ_SIM_RESOURCE_PATH`.
Use `examples/x500.sdf`, replace `quad` with `x500` in both topics and request
`[780, 780, 780, 780]`. Both demo worlds disable the avionics load so the
pack lasts while you prepare the commands.

## Configuration

Each aircraft gets its own pack. All fields are optional. For a pack wired in
parallel, enter the combined capacity and measured resistance of the complete
pack. Count only cells in series for `cells`.

| SDF field | Default | Meaning |
| --- | --- | --- |
| `chemistry` | `lipo` | Approximate resting voltage curve, `lipo` or `li_ion` |
| `cells` | `4` | Series cells, integer from 1 to 255 |
| `capacity_mah` | `5000` | Positive usable capacity in mAh |
| `initial_soc` | `1` | Initial fraction from 0 to 1. Use `0.5` for half charge |
| `ocv_curve` | Chemistry default | Optional resting cell voltage samples, described below |
| `resistance_ohm` | `0.020` | Total series resistance in Ω. Zero disables resistive sag |
| `cutoff_cell_v` | `3.2` LiPo, `2.8` Li-ion | Loaded voltage threshold per cell. Zero disables this check |
| `cutoff_delay_s` | `0.5` | Continuous time at or below threshold in simulation seconds |
| `max_current_a` | `0` | Maximum discharge current for the whole pack in A. Zero disables this check |
| `overcurrent_delay_s` | `0` | Continuous time above the current limit in simulation seconds. Zero trips immediately |
| `avionics_w` | `5` | Constant electronics and payload load, including when landed |
| `motor_efficiency` | `0.80` | Combined motor and ESC efficiency, greater than 0 and at most 1 |
| `motor_reference_voltage_v` | `0` | Voltage where the motor can reach `maxRotVelocity`. Zero disables speed limiting before cutoff |

For example, to simulate a 6S 8 Ah Li-ion pack, set `chemistry` to `li_ion`,
`cells` to `6` and `capacity_mah` to `8000`. Set the measured pack resistance
and select the motor reference voltage for that propulsion system. Omit
`cutoff_cell_v` to use the chemistry default. Adjust the aircraft’s mass and
inertia in the SDF if the replacement battery is heavier.

### Calibrate the pack

The built-in curves are estimates. To use your own measurements, add an
`ocv_curve` inside the battery plugin. Each point gives the fraction of charge
remaining followed by the **resting voltage of one cell**. For a pack voltage
measurement, divide by the number of cells in series. The plugin applies
resistive sag separately, so a curve recorded under load would count sag twice.

This example gives 3.70 V per cell at half charge, or 14.8 V for a 4S pack
at rest. It also disconnects the pack if total draw exceeds 25 A continuously
for 0.2 seconds. The curve and current limit can be used independently.

```xml
<ocv_curve>
  <point>0.00 3.20</point>
  <point>0.25 3.55</point>
  <point>0.75 3.85</point>
  <point>1.00 4.10</point>
</ocv_curve>
<max_current_a>25</max_current_a>
<overcurrent_delay_s>0.2</overcurrent_delay_s>
```

Provide at least two points. Charge fractions must increase strictly from 0
to 1. Cell voltages must be positive, no higher than 4.2 V and constant or
increasing with charge. The plugin interpolates linearly between points.
`chemistry` still selects the default cutoff voltage and the MAVLink battery type.

### How drain and cutoff work

The plugin reads each motor’s `jointName`, `rotorVelocitySlowdownSim`,
`motorConstant`, `momentConstant` and `maxRotVelocity` from the model SDF.
It recovers physical angular speed from the measured joint velocity. Shaft
power is torque times speed, so a change in RPM has a cubic effect on power.

```text
ω = |joint velocity| × rotorVelocitySlowdownSim
P = avionics_w + Σ(motorConstant × momentConstant × ω³) / motor_efficiency
V = open_circuit_voltage(charge) − I × resistance_ohm
P = V × I
charge_Ah = max(0, charge_Ah − I × dt_seconds / 3600)
```

The solver uses the high-voltage solution for the requested electrical power.
A positive reference voltage caps each motor’s speed at
`maxRotVelocity × min(1, V / reference_voltage)`. Lower commands pass through.
If the voltage equation has no real solution, the pack disconnects immediately
with `overload`. A feasible load can still exceed the configured current rating.
The overcurrent and undervoltage timers run independently. Returning to or
below the current limit clears the first timer. Rising above the voltage
threshold clears the second. The first timer to expire disconnects the pack.

If a timer expires partway through a physics step, discharge stops at that
instant. For large steps the solver recalculates voltage and current at least
every 0.1% of pack capacity, holding the requested power constant. Motor
commands and telemetry can only change on physics steps.

After cutoff the plugin holds the rotor velocity commands at zero on every
step. Gravity, collisions and control surfaces continue to operate. The pack
stays disconnected until a world reset or model reload. Paused time consumes
no energy. A reset restores `initial_soc`.

### Full-charge hover comparison

The hover test holds two 2 kg quads at 3 m, starting with full 4S LiPo packs.
Each draws about 302 W including 5 W for avionics. Both packs use 20 mΩ total
resistance and the same 3.2 V per-cell cutoff with a 0.5 s delay.

| Capacity | Harmonic cutoff | Jetty cutoff |
| --- | --- | --- |
| 2,200 mAh | 392.6 s | 392.6 s |
| 5,000 mAh | 891.6 s | 891.6 s |

These are simulation times for the test airframe. The battery mass stays
fixed to isolate the effect of capacity. Real pack resistance, weight and
motor efficiency can all change endurance.

### Telemetry

The plugin publishes on a 10 Hz simulation clock and immediately on cutoff.
When a sample falls between physics steps, it publishes on the next step
without shifting later deadlines. Steps longer than 100 ms skip missed samples.
For a model named `quad` the topics are

| Topic | Message | Contents |
| --- | --- | --- |
| `/model/quad/battery/main/state` | `gz.msgs.BatteryState` | Voltage in V, negative discharge current in A, charge and capacity in Ah, `percentage` from 0 to 1 |
| `/model/quad/battery/main/cutoff` | `gz.msgs.Boolean` | True while disconnected |

The state header carries simulation time, `cells`, `chemistry` and `cutoff`
(`none`, `empty`, `undervoltage`, `overcurrent` or `overload`). A disconnected pack reports
zero output voltage and current. Remaining charge is preserved after a
protection trip. Gazebo’s text output can omit zero-valued fields.

## Optional PX4 SITL telemetry

Propulsion cutoff works directly in Gazebo. To have PX4 use the same readings
for its battery warnings, run the included localhost-only MAVLink bridge.
It requires the matching Gazebo Python bindings and `pymavlink`. Use a
dedicated SITL instance and a free local UDP port.

```bash
sudo apt install python3-venv
# Harmonic
sudo apt install python3-gz-transport13 python3-gz-msgs10
# Jetty
sudo apt install python3-gz-transport15 python3-gz-msgs12

python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install pymavlink
```

For PX4 builds that accept environment parameter overrides, set
`PX4_PARAM_SIM_BAT_ENABLE=0` before launching SITL with the modified model.
This prevents PX4’s own battery simulator from publishing a second reading.
Restore `SIM_BAT_ENABLE=1` when returning to the built-in simulator.

In the PX4 shell, start a dedicated local MAVLink connection.

```text
mavlink start -u 14660 -o 14661 -t 127.0.0.1 -r 50000 -m onboard
```

In a terminal with the matching Gazebo environment and transport partition,
run the bridge. Use the actual spawned model name and PX4 `MAV_SYS_ID`.

```bash
.venv/bin/python scripts/px4_battery.py --distro harmonic --model x500_0 --port 14660 --system-id 1
```

Check `listener battery_status` in the PX4 shell. The bridge sends equal
cell voltages for packs up to 10S and reports zero usable charge after a
trip. PX4 may initiate a failsafe before cutoff according to its settings.
Temperature is unknown and uses the MAVLink sentinel `32767`. Above 327.67 A
the bridge sends `-1` for unknown current and continues to forward voltage,
remaining charge and cutoff. The Gazebo topic retains the full current reading.

## Tests

From a repository checkout, run either or both targets.

```bash
BUILD_TESTING=ON ./build.sh harmonic
BUILD_TESTING=ON ./build.sh jetty
# Optional bridge tests, with pymavlink installed
.venv/bin/python -m unittest discover -s tests -p 'test_*.py'
```

The tests cover electrical behavior, measured curve interpolation, capacity
and load scaling, voltage limiting, timed undervoltage and overcurrent trips,
telemetry timing, pause, independent packs, motor shutdown, descent and world
reset. All four simulator tests load the built library and DART
physics on isolated Gazebo Transport partitions. To repeat the full-charge
hover and export the short flight comparison shown in the preview, run

```bash
source build-jetty/setup.bash
ctest --test-dir build-jetty -V -R '^hover$'
BATTERY_TEST_CSV=flight.csv build-jetty/tests/flight_test examples/flight.sdf
```

## Limitations

- The default curves and efficiency are generic estimates. Calibrate them
  against measured voltage, current and RPM for your airframe. The model
  omits temperature, cell imbalance, ageing, regeneration and charging.
- Only stock velocity-controlled motor systems on the same model are detected.
  The battery runs at priority 1, after the default motor systems. Keep that
  order and avoid other systems writing the same rotor commands afterward.
- Use one battery plugin per model. The plugin leaves the original aircraft
  mass and inertia intact. Invalid settings or missing motors disable the
  plugin and log an error.

## License

[BSD 3-Clause](https://github.com/Xovium-Tech/gz-battery-plugin/blob/main/LICENSE),
Xovium Tech.
