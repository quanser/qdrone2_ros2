# ROS interfaces: qdrone2_hardware_node (node name `qdrone2_hardware`)

All subscriptions use the default QoS (reliable, keep last 10), compatible with the mission server publishers. Topic names are parameters (`topics.*`); the launch file sets the pose topics from `tracker_name`.

## Flow inside the node

Subscription callbacks only check and store the latest value of each topic with its arrival time. A timer at `rate_hz` (default 200 Hz) does everything else in `step()`. Both run on one thread, so they never overlap.

```mermaid
flowchart TB
  subgraph SUBS["Subscription callbacks"]
    J["on_joystick<br/>needs 4 finite values"]
    P["on_pose<br/>needs 6 finite values"]
    T["is_tracking callback"]
    D["on_desired<br/>needs 4 finite values,<br/>x y z inside the safety box"]
  end

  BAD["message ignored with a warning;<br/>last valid value kept"]
  IN[("Latest inputs<br/>value + arrival time")]

  J & P & T & D --> IN
  J & P & D -. "invalid" .-> BAD

  subgraph STEP["step(), every 1 / rate_hz s"]
    AGE["1. age of each input"]
    TS["2. timestamp =<br/>1 s + time since start"]
    GATE["3. TriggerGate:<br/>watchdogs, E-stop latch,<br/>arm interlock"]
    PACK["pack 16 doubles"]
    SEND["4a. pstream_send"]
    RECV["4b. pstream_receive"]
    LINK["4c. pstream_get_state"]
    DIAG["5. diagnostics"]
    AGE --> TS --> GATE --> PACK --> SEND --> RECV --> LINK --> DIAG
  end

  IN --> AGE
  SEND == "16 doubles" ==> MODEL["QD2_DroneStack_PID_2021a"]
  MODEL == "timestamp echo" ==> RECV

  RECV --> LAT["~/loopback_latency"]
  DIAG --> PKT["~/packet (every cycle)"]
  DIAG --> ST["~/status, ~/connected (2 Hz)"]
```

How `TriggerGate` decides the arm and takeoff bits sent to the model:

```mermaid
flowchart TD
  A{"Joystick data<br/>ever received?"}
  B{"Younger than<br/>joystick_timeout?"}
  C{"Joystick issue reported<br/>or E-stop latched?"}
  D{"Desired pose received?<br/>(when required)"}
  E{"Arm switch seen OFF<br/>since the last block?"}
  Z0["arm 0, takeoff 0<br/>joystick issue 0"]
  Z1["arm 0, takeoff 0<br/>joystick issue 1"]
  Z2["arm 0, takeoff 0"]
  Z4["arm 0 until the switch<br/>is turned off and on"]
  OK["arm = arm switch<br/>takeoff = takeoff switch AND arm"]

  A -- no --> Z0
  A -- yes --> B
  B -- no --> Z1
  B -- yes --> C
  C -- yes --> Z2
  C -- no --> D
  D -- no --> Z2
  D -- yes --> E
  E -- no --> Z4
  E -- yes --> OK
```

The E-stop bit is separate: once a joystick message carries E-stop, the node sends 1 until it restarts. The isTracking bit is 1 only while `is_tracking` is true and both the pose and `is_tracking` are younger than `watchdog.pose_timeout`.

## Subscriptions

| Topic (default) | Type | Content | Publisher in `qdrone2_mission_server` |
|---|---|---|---|
| `/mission/joystick/signals` | `std_msgs/Float64MultiArray` | `[arm, takeoff, estop, issue, issue, forward, turn]`; the node uses the first 4 | `joytsick_node.py` (`host_joystick`, namespace `/mission`), 200 Hz |
| `/mission/mocap/RigidBody/pose_6dof` | `std_msgs/Float64MultiArray` | `[x, y, z, roll, pitch, yaw]` m, rad, RSF | `vrpn_server.py` (namespace `/mission/mocap`), 62.5 Hz default |
| `/mission/mocap/RigidBody/is_tracking` | `std_msgs/Bool` | tracker status | `vrpn_server.py` |
| `/mission/desired_pose` | `std_msgs/Float64MultiArray` | `[x, y, z, yaw]` m, rad, RSF | `circle_trajectory.py`, or any planner |

Notes:
* `pose_6dof` is republished with the last pose while the tracker is LOST; the node relies on `is_tracking` for the tracking flag, as `vrpn_server.py` asks consumers to do.
* `circle_trajectory.py` waits for FLIGHT on `/qdrone2_flight_stack/fsm_state` before it moves (`require_flight_state`). This model does not send its FSM state back over the stream, so the node cannot publish it. The trajectory node still publishes its hover setpoint (the takeoff target); to fly the circle, run it with `require_flight_state:=false` and set `motion:=true` only after the drone is airborne.

## Publications

| Topic | Type | Rate | Content |
|---|---|---|---|
| `~/packet` | `std_msgs/Float64MultiArray` | `rate_hz` | the exact 16 values sent to the model (label lists the fields) |
| `~/loopback_latency` | `std_msgs/Float64` | when a new echo arrives | `timestamp_now - echoed_timestamp` (s) |
| `~/connected` | `std_msgs/Bool` | 2 Hz | persistent stream state is CONNECTED |
| `~/status` | `std_msgs/String` | 2 Hz | link state, echo age, the five flags, arm-gate reason, mocap inputs (`is_tracking_msg`, `pose_age`, `is_tracking_age`, -1 = never received), desired pose |

While isTracking is 0 the node also logs a warning every 5 s with the reason: no message received on the mocap topics, `vrpn_server` reporting `is_tracking = false`, or messages older than `watchdog.pose_timeout`.

## Parameters

| Name | Default | Notes |
|---|---|---|
| `uri` | `tcpip://localhost:18001` | listen URI; same string goes to the model as `-URI_Host` |
| `rate_hz` | 200.0 | 10..1000 |
| `watchdog.joystick_timeout` | 0.5 | s |
| `watchdog.pose_timeout` | 0.2 | s |
| `default_hover.enabled` | true | until a desired pose is published, use the default hover setpoint (below) |
| `default_hover.height` | 1.0 | m above the ground; must be inside the z range of the safety box |
| `safety.require_desired_pose_to_arm` | true | the default hover setpoint counts as a desired pose |
| `safety.desired_pose_min` / `max` | `[-2, -2, 0]` / `[2, 2, 2.5]` | m; yaw is not limited (it is unwrapped upstream) |
| `topics.joystick`, `topics.pose`, `topics.is_tracking`, `topics.desired_pose` | see above | |

All parameters are read at start-up.

## Default hover setpoint

Until the first valid message arrives on `topics.desired_pose`, the node sends a hover setpoint so the drone can take off and hold position without a planner:

```mermaid
flowchart TD
  A{"Valid desired pose<br/>ever published?"}
  B{"default_hover.enabled?"}
  C{"Arm sent to the model?"}
  D{"Tracking?"}
  TOPIC["send the published pose<br/>(last valid one is held)"]
  FOLLOW["hover point = measured x, y, yaw<br/>and z = default_hover.height"]
  FREEZE["keep the hover point frozen<br/>(take off straight up and hold)"]
  KEEP["keep the last hover point"]
  NONE["no desired pose:<br/>arming blocked"]

  A -- yes --> TOPIC
  A -- no --> B
  B -- no --> NONE
  B -- yes --> C
  C -- yes --> FREEZE
  C -- no --> D
  D -- yes --> FOLLOW
  D -- no --> KEEP
```

* While disarmed, the hover point follows the drone, so it is always above where the drone sits. It is frozen the moment arm is sent.
* Without tracking since start-up there is no hover point, and arming stays blocked.
* The first published desired pose replaces the hover setpoint for the rest of the run. If it is far from the hover point, the drone flies there, so publish a setpoint close to the drone or start the planner before takeoff.
* `~/status` shows the source as `desired=topic`, `desired=hover` or `desired=none`.

## Frames and timing

* All poses are in the Research Studio Frame (RSF) produced by `vrpn_server.py`; no TF is published.
* Watchdog ages use the node's steady clock (message arrival time), not header stamps (`Float64MultiArray` has no header).
* One single-threaded executor: subscription callbacks and the send timer never run at the same time.
