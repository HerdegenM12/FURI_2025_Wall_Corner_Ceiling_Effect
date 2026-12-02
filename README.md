# ASU RISE Lab FURI takeoff and landing

Matthew Herdegen · Spring 2025

A ROS 2 node for a repeatable ArduCopter takeoff, hover, waypoint and landing sequence. The package targets Ubuntu 22.04, ROS 2 Humble, MAVROS for ROS 2, and ArduPilot SITL with Gazebo Harmonic. The quick start uses the upstream Iris quadcopter so a new user can reproduce the sequence without the original lab vehicle or motion-capture system.

## 1. Install and build

Install [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), then follow the [ArduPilot SITL and Gazebo setup](https://ardupilot.org/dev/docs/sitl-with-gazebo.html) for Harmonic. Complete the plugin build and configure its Gazebo resource and plugin paths. In a Bash terminal:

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

## 2. Run the SITL baseline

**Gazebo terminal**

```bash
gz sim -v4 -r iris_runway.sdf
```

**ArduPilot terminal**. Run from the ArduPilot checkout or put its `Tools/autotest` directory on your PATH first.

```bash
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console
```

At the MAVProxy prompt, enter `output add 127.0.0.1:14557` to forward MAVLink to MAVROS. Leave any other clients in a monitoring role for this run. Wait for the estimator to become ready to arm.

**MAVROS terminal**

```bash
source /opt/ros/humble/setup.bash
ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14557@
```

**ROS 2 terminal**. Source both setups in each new ROS 2 terminal. The following should show a connected, disarmed vehicle, a regular local pose stream, and landed state `1` (on ground).

```bash
source /opt/ros/humble/setup.bash
source ~/furi_ws/install/setup.bash
ros2 topic echo /mavros/state --once
ros2 topic hz /mavros/local_position/pose
ros2 topic echo /mavros/extended_state --once
```

The `hz` command runs until Ctrl+C. If a stream is missing, verify the MAVROS endpoint and the autopilot's message rates. A setup using `/mavros/set_message_interval` can request message 245 (`EXTENDED_SYS_STATE`) at 2 Hz and message 32 (`LOCAL_POSITION_NED`) at 10 Hz:

```bash
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 245, message_rate: 2.0}"
ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 32, message_rate: 10.0}"
```

**Mission terminal**. The supplied profiles start in monitor-only mode by default. The explicit override enables commands for the SITL run. Launching the node still requires a separate start request.

```bash
source /opt/ros/humble/setup.bash
source ~/furi_ws/install/setup.bash
furi_share="$(ros2 pkg prefix --share furi_flight)"
ros2 run furi_flight takeoff_landing --ros-args \
  --params-file "$furi_share/config/vertical.yaml" -p commands_enabled:=true
```

**Operator terminal**. With the ROS setups sourced, start the mission:

```bash
ros2 service call /furi_takeoff_landing/start std_srvs/srv/Trigger "{}"
ros2 topic echo /furi_takeoff_landing/status --qos-durability transient_local
```

Expect `GUIDED → ARM → TAKEOFF → TRACK → LAND → COMPLETE`. The first profile climbs to 2 m above launch, holds over the pad and lands. Restart the node for each run. After the vertical profile completes in SITL, switch the params file to `out_and_back.yaml` to reproduce the original 2 m east, 2 m north leg and return to the pad before landing.

To abort an active mission, call:

```bash
ros2 service call /furi_takeoff_landing/abort std_srvs/srv/Trigger "{}"
```

## Coordinate frame and mission settings

| Setting | How it works |
| --- | --- |
| `mavros_prefix` and `pose_frame` | Defaults are `/mavros` and `map`. Use the bridge's local ENU pose and adjust the settings for its namespace and frame label. A label change alone cannot transform coordinates. Keep the MAVROS position-setpoint plugin in `LOCAL_NED` so the bridge converts ROS ENU to MAVLink NED. |
| `takeoff_height_m` | ArduCopter interprets the takeoff command as altitude above its home. The climb check assumes home altitude and the launch pad altitude coincide. |
| `waypoints_enu_m` | Flat list of `[east, north, up]` offsets in metres from the pose captured just before arming. Include a final waypoint over the desired landing area. The last waypoint always hands off to LAND. |
| `xy_tolerance_m`, `z_tolerance_m`, `dwell_s` | Both position tolerances must hold continuously through the configured dwell to advance. Leaving either tolerance resets the dwell. |
| `flight_radius_m` and `flight_ceiling_m` | Validate commanded points and monitor measured local position during climb and tracking. These limits depend on valid local telemetry and complement the autopilot's own fence. |
| `pose_timeout_s`, `state_timeout_s` | Receipt-age limits for local pose, heartbeat and landed state. Timing uses a steady clock. Pausing Gazebo mid-mission can trip these limits. |

## Control authority and verification

The mission uses MAVROS `CommandTOL` for takeoff, `PoseStamped` on `setpoint_position/local` for waypoint tracking, and ArduCopter `LAND` for descent. It checks observed mode and arm state before climb, requires a takeoff acknowledgement and altitude dwell before tracking, and confirms LAND, ground contact and disarm from telemetry. The node never issues a disarm command.

An abort during controlled flight stops waypoint output and requests LAND at the current location if the vehicle is still armed in GUIDED with a fresh heartbeat. A missing heartbeat, critical autopilot status or external mode change ends the mission and leaves control with ArduCopter and the operator. Stopping the process cannot issue or confirm LAND. Keep ArduCopter pre-arm checks and failsafes enabled. Use a clear landing area throughout the route, including under locations where an abort could occur.

To adapt this to motion capture or physical hardware, first verify the estimator's local ENU reference from MAVROS, the active vehicle/system ID, the autopilot home, and the operator's mode override. Repeat the vertical, abort and takeover cases in SITL before any powered flight. The controller does not model aerodynamic interactions or avoid obstacles. The original lab world and flight-controller parameter export are separate from this package.

Run the transport-independent tests from the extracted package directory:

```bash
python3 -m unittest discover -s tests -v
```

The mission-logic tests pass. A live ROS 2/MAVROS/Gazebo flight and physical hardware validation are pending. Before public redistribution, replace the example maintainer email and add the project license chosen by the owner or lab.

- [MAVROS install and connection options](https://github.com/mavlink/mavros/tree/ros2)
- [ArduCopter GUIDED commands](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)
- [ArduCopter LAND mode](https://ardupilot.org/copter/docs/land-mode.html)
