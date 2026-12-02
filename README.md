# ASU RISE Lab FURI — UAV Flight Stability and Rotor-Force Analysis

**Matthew Herdegen · Arizona State University · Spring 2025**

## Project Overview

This project investigates how flying near a surface affects quadcopter rotor loading and flight stability. The original research question was how large a surface below a multirotor needs to be before it produces ground effect comparable to that of a much larger surface. The simulation study also considered flight near walls, ceilings, and corners, where the vehicle can experience aerodynamic interactions from more than one surface.

The project uses a repeatable flight sequence to compare vehicle response across test conditions. Gazebo Harmonic provides the simulated environment, ArduCopter controls the vehicle, and a ROS 2 node sends mission commands and reads vehicle telemetry through MAVROS. MATLAB processes the recorded flight data to estimate rotor forces and evaluate how well the vehicle holds its attitude, altitude, and commanded position.

## ROS 2 Flight Node

The `furi_flight` package runs a takeoff, hover, waypoint, and landing sequence after an explicit start request. The node checks vehicle telemetry, confirms `GUIDED` mode and arming, and verifies the climb before it starts waypoint tracking. It advances only after the aircraft stays within the configured position tolerances for the required dwell time. ArduCopter handles descent in `LAND` mode, and the node reports completion after confirming touchdown and disarm from telemetry.

| Profile | Flight sequence | What it exercises |
| --- | --- | --- |
| `vertical.yaml` | Climb to 2 m, hover over the launch point, and land. | Takeoff altitude, hover stability, and landing confirmation. |
| `out_and_back.yaml` | Climb to 2 m, fly 2 m east and 2 m north, return over the launch point, and land. | Waypoint acquisition, tracking, and return to the launch area. |

The YAML profiles define the flight path, position tolerances, dwell time, and timeouts. Waypoints use east, north, and up offsets in metres from the launch position. Both profiles ship with flight commands disabled.

## Install and Run in Simulation

The reference setup uses **Ubuntu 22.04, ROS 2 Humble, MAVROS, ArduCopter SITL, and Gazebo Harmonic**. Install [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) and follow the [ArduPilot Gazebo setup](https://ardupilot.org/dev/docs/sitl-with-gazebo.html) to build the plugin and configure its resource paths.

### 1. Build the ROS 2 package

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions ros-humble-mavros unzip
sudo ros2 run mavros install_geographiclib_datasets.sh

mkdir -p ~/furi_ws/src
unzip /path/to/furi_flight_ros2.zip -d ~/furi_ws/src
cd ~/furi_ws
colcon build --symlink-install --packages-select furi_flight
source install/setup.bash
```

### 2. Start Gazebo, ArduCopter, and MAVROS

Run Gazebo and SITL in separate terminals.

```bash
# Gazebo terminal
gz sim -v4 -r iris_runway.sdf

# ArduPilot terminal
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console
```

At the MAVProxy prompt, enter `output add 127.0.0.1:14557` to forward MAVLink traffic to MAVROS. In a third terminal, start the bridge.

```bash
source /opt/ros/humble/setup.bash
ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14557@
```

Before starting a mission, check that `/mavros/state` reports a connected and disarmed vehicle, `/mavros/local_position/pose` is streaming, and `/mavros/extended_state` reports landed state `1` for on the ground.

### 3. Launch and start the vertical mission

```bash
source /opt/ros/humble/setup.bash
source ~/furi_ws/install/setup.bash

furi_share="$(ros2 pkg prefix --share furi_flight)"
ros2 run furi_flight takeoff_landing --ros-args \
  --params-file "$furi_share/config/vertical.yaml" \
  -p commands_enabled:=true
```

In a separate ROS 2 terminal, start the mission and monitor its status.

```bash
ros2 service call /furi_takeoff_landing/start std_srvs/srv/Trigger "{}"
ros2 topic echo /furi_takeoff_landing/status --qos-durability transient_local
```

The expected sequence is `GUIDED → ARM → TAKEOFF → TRACK → LAND → COMPLETE`. Restart the node between missions. Once the vertical run completes, repeat with `out_and_back.yaml`.

To request an abort during an active mission, call:

```bash
ros2 service call /furi_takeoff_landing/abort std_srvs/srv/Trigger "{}"
```

## MATLAB Flight Data Analysis

The MATLAB script, `rise_flight_analysis.m`, takes a CSV flight log and calculates rotor forces, attitude stability metrics, and tracking performance. Export the telemetry with a common time base before running the script. The ROS 2 flight node handles the mission and publishes its status. Preparing the CSV is a separate step.

### Required and optional data

| Analysis | CSV columns |
| --- | --- |
| Rotor RPM and thrust estimates | `time_s`, `rpm1`, `rpm2`, `rpm3`, `rpm4` |
| Position and phase classification | `x`, `y`, `z`, `vx`, `vy`, `vz` |
| Attitude and angular motion | `roll`, `pitch`, `yaw` or `qx`, `qy`, `qz`, `qw`. Add `p`, `q`, `r` for body-rate RMS. |
| Waypoint tracking | `x_cmd`, `y_cmd`, `z_cmd` in the same frame as the measured position |
| Independent force comparison, when available | `Fx_ext`, `Fy_ext`, `Fz_ext` |

Before running the analysis, set the aircraft mass, rotor thrust coefficient, and arm length in the MATLAB configuration. Verify the motor numbering against the simulated vehicle before interpreting individual rotor loads or estimated moments.

```matlab
results = rise_flight_analysis("data/flight_data.csv");
```

### From rotor RPM to estimated thrust

The script converts each rotor speed from RPM to rad/s and estimates its thrust using a quadratic model. It then sums the rotor estimates and uses roll and pitch to estimate the vertical component.

```text
omega_i = RPM_i * 2*pi/60
T_i = kT * omega_i^2
T_total = sum(T_i)
T_vertical = T_total * cos(roll) * cos(pitch)
Fz_net = T_vertical - m*g
az_est = Fz_net / m
```

Use a thrust coefficient from the simulated propulsion model or fit `kT` to several RPM and thrust measurements. A fixed `kT` provides a baseline force estimate. Changes in airflow near a surface can alter how much thrust the rotor produces at a given RPM, so the RPM model alone cannot quantify the aerodynamic force caused by the surface. An independent simulation force estimate can provide a comparison when available.

### Stability, tracking, and test comparisons

The analysis reports roll and pitch RMS, attitude variation, angular-rate RMS, and dominant frequencies in roll and pitch. It also estimates roll and pitch moments from individual rotor thrust and geometry. Motor RPM spread helps show when the controller is loading one rotor more than another. With commanded positions in the CSV, the script can quantify waypoint tracking error.

When altitude and velocity are available, the script classifies samples as `Ground`, `Climb`, `Hover`, `Transit`, or `Descent`. For near-surface comparisons, use `cfg.windows_s` and `cfg.windowNames` to select equivalent segments of each run. For example, compare equal-duration hover windows in free flight, near the ground, near a wall, and in a corner. Keep the vehicle configuration, controller gains, and sampling rate consistent across runs.

| Research comparison | Useful MATLAB outputs |
| --- | --- |
| Free hover vs. near-ground hover | Mean rotor RPM, estimated thrust, vertical position variation, and altitude tracking error. |
| Free hover vs. near-wall hover | Wall-side versus opposite-side RPM, estimated roll moment, lateral tracking error, and roll-rate RMS. |
| Single surface vs. corner | Motor RPM spread, roll and pitch RMS, tracking error, and dominant oscillation frequencies. |

The analysis writes summaries and plots to `rise_analysis_results/`. Depending on the CSV inputs, these include `flight_summary.csv`, `window_metrics.csv`, `phase_metrics.csv`, and plots of the trajectory, rotor RPM, estimated thrust, attitude, tracking error, and estimated moments.

## Package Scope and Verification

The flight ZIP contains the ROS 2 node, two mission profiles, and unit tests. The MATLAB script, flight logs, and custom near-surface simulation environment are separate research assets. The standard Gazebo Iris setup above is the reference configuration for exercising the flight node.

All 11 mission-logic tests passed, including waypoint dwell, stale telemetry, operator mode changes, and touchdown confirmation. End-to-end ROS 2, MAVROS, and Gazebo testing and physical flight validation are pending.
