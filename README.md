# Gazebo Battery Plugin

[![Build and test](https://github.com/Xovium-Tech/gz-battery-plugin/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/Xovium-Tech/gz-battery-plugin/actions/workflows/build.yml)
[![Latest release](https://img.shields.io/badge/release-v0.1.0-blue)](https://github.com/Xovium-Tech/gz-battery-plugin/releases/latest)

Simulate a drone battery in **Gazebo Harmonic or Jetty**. The plugin measures
rotor speeds, estimates power draw and tracks the charge and loaded voltage of
each aircraft’s pack. An empty pack, sustained low voltage or excessive power
demand cuts propulsion even if the controller keeps requesting thrust.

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

Alternatively, extract `gz-battery-plugin-v0.1.0.zip` from the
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

## License

[BSD 3-Clause](https://github.com/Xovium-Tech/gz-battery-plugin/blob/main/LICENSE),
Xovium Tech.
