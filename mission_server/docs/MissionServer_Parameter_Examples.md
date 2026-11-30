# QDrone 2 Parameter Examples: mission server (`qdrone2_mission_server`)

Worked examples for changing the parameters of the ground station nodes in the `qdrone2_mission_server` package: `circle_trajectory.py`, `vrpn_server.py`, `vrpn_probe.py` and `joytsick_node.py`. The drone nodes (`qdrone2_flight_stack`, `qdrone2_io_check`) are covered in [QDrone2_Drone_Parameter_Examples.md](../../qdrone_2/docs/QDrone2_Drone_Parameter_Examples.md). For how the system fits together, see [QDrone2_ROS2_System_Guide.md](../../QDrone2_ROS2_System_Guide.md).

---

## 1. Ways to set parameters

| Method | When it applies | Example |
|---|---|---|
| YAML file | At start-up | `ros2 run qdrone2_mission_server circle_trajectory.py --ros-args --params-file $HOME/circle.yaml` |
| Launch argument | At start-up | `ros2 launch qdrone2_mission_server mission_server_launch.py tracker_name:=QDrone2` |
| Command line | At start-up | `ros2 run qdrone2_mission_server circle_trajectory.py --ros-args -p radius:=0.8` |
| `ros2 param set` | While running (live parameters only) | `ros2 param set /circle_trajectory radius 0.8` |

Rules that save time:

* **Use a decimal point for real-valued parameters**: `1.0`, not `1`. On Eloquent an integer value sent to a double parameter can be rejected or misread.
* **Arrays are written as YAML lists in quotes**: `"[0.5, 0.0]"`. The length must match (for example 2 values for `center`).
* **Start-up parameters**: every `vrpn_server.py` and `joytsick_node.py` parameter, and the topics and `rate_hz` of `circle_trajectory.py`, are read once; change them with launch arguments or `--ros-args -p` and restart the node.
* Inspect a node: `ros2 param list /circle_trajectory`, `ros2 param get /circle_trajectory radius`, `ros2 param describe /circle_trajectory radius`.
* Save the current values to a file: `ros2 param dump /circle_trajectory` (writes `circle_trajectory.yaml` in the current folder); start with it using `--ros-args --params-file circle_trajectory.yaml`.

---

---

## 2. `circle_trajectory.py`

Node name `/circle_trajectory`. All geometry and motion parameters are live; topics and `rate_hz` are read at start-up.

```bash
C=/circle_trajectory
ros2 run qdrone2_mission_server circle_trajectory.py
```

### 2.1 Start, stop, size, speed

```bash
ros2 param set $C motion true                 # start (drone must be in FLIGHT, state 5)
ros2 param set $C motion false                # slow down, return to the centre, hover

ros2 param set $C radius 0.8                  # m, grows at 0.2 m/s while circling
ros2 param set $C period 15.0                 # s per revolution (slower)
ros2 param set $C height 1.3                  # m
ros2 param set $C center "[0.5, -0.5]"        # m, moves at 0.2 m/s
ros2 param set $C direction -1                # clockwise seen from above
```

Speed and acceleration of a circle: `v = 2 pi r / period`, `a = v^2 / r`.

| radius | period | speed | centripetal acceleration |
|---|---|---|---|
| 0.5 m | 15 s | 0.21 m/s | 0.09 m/s^2 |
| 0.5 m | 10 s (default) | 0.31 m/s | 0.20 m/s^2 |
| 0.8 m | 10 s | 0.50 m/s | 0.32 m/s^2 |
| 1.0 m | 8 s | 0.79 m/s | 0.62 m/s^2 |

Start with the default or slower and increase gradually. The circle is kept inside +/-1.8 m (`max_extent`); a radius that does not fit is reduced with a warning.

### 2.2 Yaw

```bash
ros2 param set $C yaw_mode hold        # default: keep the heading the drone had on the ground
ros2 param set $C yaw_mode tangent     # nose along the path
ros2 param set $C yaw_mode center      # nose to the centre (camera on the centre)
ros2 param set $C yaw_mode fixed       # use the 'yaw' parameter
ros2 param set $C yaw 1.5708           # rad, for yaw_mode fixed
ros2 param set $C max_yaw_rate 0.5     # rad/s limit on yaw setpoint changes
```

With a tracker other than `RigidBody`, set the pose topic for `hold` at start-up:

```bash
ros2 run qdrone2_mission_server circle_trajectory.py --ros-args -p pose_topic:=/mission/mocap/QDrone2/pose_6dof
```

### 2.3 Smoothness of the start and stop

```bash
ros2 param set $C ramp_time 5.0        # s to reach full speed and to stop
ros2 param set $C entry_speed 0.15     # m/s average speed of the move onto / off the circle
ros2 param set $C start_angle 3.1416   # enter the circle on the -x side
ros2 param set $C max_shift_speed 0.1  # m/s for radius / centre / height changes
```

### 2.4 A complete start-up example

Circle of 0.7 m radius at 1.2 m, 12 s per revolution, clockwise, nose along the path, around (0.3, 0):

```bash
ros2 run qdrone2_mission_server circle_trajectory.py --ros-args \
    -p radius:=0.7 -p height:=1.2 -p period:=12.0 -p direction:=-1 \
    -p yaw_mode:=tangent -p center:="[0.3, 0.0]"
# after takeoff (state 5):
ros2 param set /circle_trajectory motion true
```

### 2.5 Testing without flying

`require_flight_state:=false` lets the node move without the flight stack in FLIGHT. Use it only to look at the published setpoints, never with the drone armed:

```bash
ros2 run qdrone2_mission_server circle_trajectory.py --ros-args -p require_flight_state:=false
ros2 param set /circle_trajectory motion true
ros2 topic echo /mission/desired_pose
ros2 topic echo /mission/desired_feedforward
```

---

---

## 3. `vrpn_server.py`

All parameters are read at start-up. Through the launch file:

```bash
ros2 launch qdrone2_mission_server mission_server_launch.py \
    vrpn_server_address:=192.168.2.10:3883 motion_capture_system:=optitrack tracker_name:=QDrone2
```

Directly, with more options:

```bash
ros2 run qdrone2_mission_server vrpn_server.py --ros-args -r __ns:=/mission/mocap \
    -p server_address:=192.168.2.10:3883 \
    -p motion_capture_system:=optitrack \
    -p tracker_names:="['QDrone2', 'Target']" \
    -p rate_hz:=120.0 \
    -p tracker_discovery_timeout:=5.0 \
    -p status_period:=10.0
```

| Example | Parameter |
|---|---|
| Read at the Motive frame rate (less jitter for the controller) | `rate_hz:=120.0` (or 240.0) |
| VICON system | `motion_capture_system:=vicon` |
| Larger flight area (also raise `reference.position_safety_threshold` in the flight stack, see the drone examples) | `position_lower_limits:="[-3.0, -3.0, 0.0]"`, `position_upper_limits:="[3.0, 3.0, 5.0]"` |
| Rigid body pivot at the ground | `height_offset:=0.0` |
| Raw data, no conditioning | `apply_conditioning:=false` |
| Tolerate short occlusions before reporting LOST | `tracking_timeout:=0.2` |
| Server sends JPL quaternions | `quaternion_order:=xyzw` |

`vrpn_probe.py` (no parameters, command-line arguments):

```bash
ros2 run qdrone2_mission_server vrpn_probe.py 192.168.2.10:3883 QDrone2 --time 5
```

---

---

## 4. `joytsick_node.py`

All parameters are read at start-up.

```bash
# accept Quanser stream clients from other machines, second game controller
ros2 launch qdrone2_mission_server mission_server_launch.py joystick_uri:=tcpip://0.0.0.0:18999 controller_number:=2

# directly, with mapping thresholds
ros2 run qdrone2_mission_server joytsick_node.py --ros-args -r __ns:=/mission \
    -p estop_hold_time:=0.1 -p takeoff_threshold:=-0.3 -p deadzone:=0.02 -p serve_stream:=false
```

Check the signals: `ros2 topic echo /mission/joystick/signals` (`[arm, takeoff, estop, issue, issue, forward, turn]`).

---
