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

## License

[BSD 3-Clause](https://github.com/Xovium-Tech/gz-battery-plugin/blob/main/LICENSE),
Xovium Tech.
