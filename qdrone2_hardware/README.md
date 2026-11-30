# qdrone2_hardware

ROS 2 node for the QDrone 2 that takes the place of the Simulink mission server (`QD2_MissionCtrl_2021a`) on the stream link of the QUARC flight model `QD2_DroneStack_PID_2021a`. It runs **on the drone**, next to the model, and the launch file starts and stops the model locally with `quarc_run`.

```mermaid
flowchart LR
  MOCAP[("Motion capture<br/>system")]

  subgraph GS["Ground station: qdrone2_mission_server"]
    JOY["joytsick_node.py<br/>game controller"]
    VRPN["vrpn_server.py<br/>motion capture client"]
    TRAJ["circle_trajectory.py<br/>or any planner"]
  end

  subgraph DR["QDrone 2"]
    LAUNCH["hardware.launch.py"]
    NODE["qdrone2_hardware_node<br/>stream server"]
    RT["QD2_DroneStack_PID_2021a<br/>QUARC model, 1 kHz"]
    HW[("HIL board, ESCs,<br/>IMU, sensors")]
  end

  MOCAP -- "VRPN" --> VRPN
  JOY -- "/mission/joystick/signals" --> NODE
  VRPN -- "/mission/mocap/{tracker}/pose_6dof<br/>/mission/mocap/{tracker}/is_tracking" --> NODE
  TRAJ -- "/mission/desired_pose" --> NODE
  NODE == "16 doubles: triggers, isTracking,<br/>pose, desired pose, timestamp" ==> RT
  RT -. "timestamp echo" .-> NODE
  RT <--> HW
  LAUNCH -. "starts" .-> NODE
  LAUNCH -. "quarc_run -r / -q" .-> RT
```

The ROS topics travel over the network between the ground station and the drone. The stream between the node and the model stays on the drone (`tcpip://localhost:18001`).

Per packet (16 doubles): arm, takeoff/land, E-stop, joystick issue, isTracking, measured pose `[x y z roll pitch yaw]`, desired pose `[x y z yaw]`, timestamp. The model echoes the timestamp back; the node publishes the loopback latency. Packet layout and model behaviour: [docs/stream_protocol.md](docs/stream_protocol.md). Topics and parameters: [docs/ros_interfaces.md](docs/ros_interfaces.md).

## Requirements

* QDrone 2 image: Ubuntu 18.04, ROS 2 Eloquent (the code also builds on newer distros), Quanser SDK (`/usr/include/quanser`, `libquanser_communications`), QUARC runtime with `quarc_target_manager` running.
* The built model `rt/QD2_DroneStack_PID_2021a.rt-linux_qdrone2` (not included, see [rt/README.md](rt/README.md)).
* `qdrone2_mission_server` on the ground station (same `ROS_DOMAIN_ID`).

## Build (on the drone)

```bash
cd ~/ros2_ws/src && cp -r <this folder> .
cd ~/ros2_ws && colcon build --packages-select qdrone2_hardware && source install/setup.bash
colcon test --packages-select qdrone2_hardware && colcon test-result --verbose
```

## Run

1. Ground station, first (the model stops itself in IDLE without tracking):
   ```bash
   ros2 launch qdrone2_mission_server mission_server_launch.py tracker_name:=RigidBody
   ```
   Optional, to fly a trajectory:
   ```bash
   ros2 run qdrone2_mission_server circle_trajectory.py --ros-args -p require_flight_state:=false
   ```
   Leave `motion` false until the drone hovers (the model does not report its FSM state to ROS). Without any desired-pose publisher the drone takes off to and hovers 1 m above the point where it was armed (`default_hover.*`).
2. Drone:
   ```bash
   ros2 launch qdrone2_hardware hardware.launch.py tracker_name:=RigidBody
   ros2 topic echo /qdrone2_hardware/status
   ```
3. Fly with the joystick as with the Simulink mission server: arm switch, then takeoff switch. Land, disarm, then Ctrl-C (stops the model).

Launch arguments: `uri`, `start_model`, `model_file`, `target_uri`, `model_start_delay`, `stop_model_on_exit`, `tracker_name`, `params_file`.

## Troubleshooting

### Model console: "Commander: Optitrack isn't tracking"

The model received isTracking = 0 from the node. The node sends 1 only when `vrpn_server.py` reports `is_tracking = true` and both `pose_6dof` and `is_tracking` have arrived within `watchdog.pose_timeout` (0.2 s). `pose_6dof` keeps being published with the last pose while the tracker is lost, so seeing data on it does not mean the tracker is tracking.

The node logs the reason every 5 s while isTracking is 0. To check by hand, on the drone:

```bash
ros2 topic echo /qdrone2_hardware/status          # is_tracking_msg, pose_age, is_tracking_age (-1 = never received)
ros2 topic list | grep mocap                      # the tracker name in the topics
ros2 topic hz /mission/mocap/RigidBody/pose_6dof  # use your tracker name
ros2 topic echo /mission/mocap/RigidBody/status   # TRACKING, LOST, NOT_FOUND, ...
```

| What you see | Cause | Fix |
|---|---|---|
| `pose_age=-1` or `is_tracking_age=-1` | the node is subscribed to a different tracker name, or the topics do not reach the drone | launch with `tracker_name:=<name used by vrpn_server>`; same `ROS_DOMAIN_ID` on both machines; `ros2 topic hz` must work on the drone |
| `is_tracking_msg=0` | `vrpn_server.py` is not receiving new samples (LOST / NOT_FOUND) | make the rigid body visible and streamed in the mocap software; check the tracker status topic |
| ages above 0.2 s | messages arrive late (Wi-Fi) | improve the link, or raise `watchdog.pose_timeout` slightly |

The model checks tracking from about 1 s after start, once the ESCs are ready. Start `vrpn_server.py` and make sure it reports TRACKING before launching.

## Safety

* Arming is withheld until the joystick is fresh and reports no issue, no E-stop has been seen, and a desired pose exists (published, or the default hover setpoint, which needs tracking); after any block the arm switch must be turned off and on again. Takeoff passes only with arm.
* Stale joystick data is reported to the model as a joystick issue; stale pose or `is_tracking` false clears isTracking. The model's own state machine decides what to do (it goes to EMERGENCY STOP in flight).
* E-stop latches in the node and in the model; restart both.
* Stopping the model (Ctrl-C with `stop_model_on_exit:=true`, the default) cuts the motors. If the node exits while the model keeps running, the model loses its link and goes to EMERGENCY STOP on its own.
* Desired poses outside `safety.desired_pose_min/max` or not finite are rejected (last valid kept).
