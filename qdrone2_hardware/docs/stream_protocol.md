# Stream protocol: qdrone2_hardware_node <-> QD2_DroneStack_PID_2021a

## Model

| Item | Value |
|---|---|
| Flight model | `QD2_DroneStack_PID_2021a.slx` |
| Mission server model it pairs with in Simulink | `QD2_MissionCtrl_2021a` |
| Active config set | `Linux64 Configuration`: `quarc_linux_qdrone2.tlc`, fixed step 1/1000 s |
| External mode args in the model | `-w -d /tmp -uri %u -URI_Host tcpip://192.168.2.12:18001` |

## Endpoint

| Field | Value | Source in the model |
|---|---|---|
| Model role | **Stream Client** | `Communication/Stream Client` (`quarc_library/Communications/Basic/Stream Client`) |
| Model URI source | External input port fed by Model Argument `URI_Host` (char, max 80) | `Communication/Model Argument` |
| Node role | **Persistent stream server** (`pstream_listen`) | follows from the model role |
| Node URI (default) | `tcpip://localhost:18001`; the launch passes the same string as `-URI_Host` | same port as the model's external-mode arguments; localhost because both run on the drone |
| Byte order | little endian | Stream Client `byte_order` |
| Framing | raw fixed-size units, no dimension header | `send_dimensions = off`, `receive_dimensions = off` |
| Model options | minimum latency, send most recent, receive most recent, blocking I/O in a separate thread, buffers 1460 B, FIFO 1000 | Stream Client parameters |
| Model period | 1 ms (`sample_time = qc_get_step_size`) | config set |
| Node period | `rate_hz` (default 200 Hz) | node parameter |

## ROS -> RT (16 doubles, 128 bytes)

| Index (0-based) | Model index | Field | Units | Model consumer | Model blocks |
|---|---|---|---|---|---|
| 0 | 1 | Arm / disarm | 0/1 | `SM_logic` `trigger_1` | root Demux `[4 1 6 4]` port 1 "Triggers" -> COMMANDER `Triggers (0,1) [4]` -> STATE MACHINE SIGNALS Demux1 out 1 -> `Arm` |
| 1 | 2 | Takeoff / land | 0/1 | `trigger_2` | Demux1 out 2 -> `Takeoff` |
| 2 | 3 | Emergency stop | 0/1 | `E_abort` (latched in model) | Demux1 out 3 -> `Latch E-Stop` (triggered subsystem) -> `Emergency Stop`; also root Selector `[3]` -> QDrone 2 DAQ in 1 |
| 3 | 4 | Joystick issue | 0/1 | `joystick_issue` | Demux1 out 4 -> `Joystick Issue` |
| 4 | 5 | isTracking | 0/1 | `Tracking_Issue` (inverted) | root Demux port 2 "isTracking" |
| 5..10 | 6..11 | Measured pose x, y, z, roll, pitch, yaw | m, rad (RSF) | HORIZON FRAME CONVERSION | root Demux port 3 (6) |
| 11..14 | 12..15 | Desired pose x, y, z, yaw | m, rad (RSF) | Pose Switchbox | root Demux port 4 (4) |
| 15 | 16 | Mission server timestamp | s | Detect Communication Loss; echoed back | `Select Timestamp ... Indices = [16]`, `Grab mission server time ... Indices = [16]` |

The same order is used by `QD2_MissionCtrl_2021a`, whose Stream Server sends `Triggers (0,1) [4]`, `isTracking (0,1)`, `Measured Pose (m, rad) [6]`, `Desired Pose (m, rad) [4]` and `Timestamp to send (s)`. Booleans are sent as 0.0 / 1.0 doubles.

## RT -> ROS (1 double, 8 bytes)

| Index | Field | Units | Model blocks |
|---|---|---|---|
| 0 | Echo of the received timestamp, delayed one model step | s | `Data Type Conversion` -> `Select Timestamp received and send back immediately (for calculating loopback time)` -> `Memory` -> Stream Client `snd` |

The node publishes `timestamp_now - echo` on `~/loopback_latency`.

## Start-up, data exchange and shutdown

```mermaid
sequenceDiagram
  participant L as hardware.launch.py
  participant N as qdrone2_hardware_node
  participant Q as quarc_run / target manager
  participant M as QD2_DroneStack_PID_2021a

  L->>N: start the node
  N->>N: pstream_listen(uri)
  Note over L: wait model_start_delay (2 s)
  L->>Q: quarc_run -q (stop any old copy)
  L->>Q: quarc_run -r ... -URI_Host uri
  Q->>M: load and run at 1 kHz
  M->>N: Stream Client connects to uri
  loop every 1 / rate_hz s (node)
    N->>M: 16 doubles (triggers, isTracking, pose, desired pose, timestamp)
  end
  loop every 1 ms (model)
    M->>N: 1 double (last received timestamp)
  end
  Note over N,M: If the node stops or the link breaks, the model sees a<br/>communication issue, goes to EMERGENCY STOP and stops itself
  L->>Q: on Ctrl-C, quarc_run -q (when stop_model_on_exit is true)
  Q->>M: stop the model (motors off)
```

## Inside the model

Where each part of the packet goes in `QD2_DroneStack_PID_2021a`:

```mermaid
flowchart TB
  RX["Stream Client<br/>receives 16 doubles"]
  DMX["Demux 4 / 1 / 6 / 4"]
  SEL["Selector index 16<br/>timestamp"]

  subgraph COMM["Communication"]
    CL["Detect Communication Loss<br/>no link, or timestamp<br/>not changing"]
    MEM["Memory, 1 step"]
    TX["Stream Client<br/>sends 1 double"]
  end

  subgraph CMDR["COMMANDER (ANGLE MODE)"]
    SIG["STATE MACHINE SIGNALS<br/>arm, takeoff, E-stop latch,<br/>joystick issue, tracking loss"]
    FSM["STATE MACHINE<br/>LOGIC / TRANSITION<br/>states 1 to 9"]
    PID["Position PID<br/>and throttle"]
  end

  HF["HORIZON FRAME CONVERSION<br/>AND ESTIMATION<br/>pose switchbox"]
  STAB["STABILIZER"]
  DAQ["QDrone 2 DAQ<br/>ESCs, IMU, sensors"]

  RX --> DMX
  RX --> SEL
  DMX -- "triggers [4]" --> SIG
  DMX -- "isTracking" --> SIG
  DMX -- "triggers [4]" --> HF
  DMX -- "E-stop (trigger 3)" --> DAQ
  DMX -- "measured pose [6]" --> HF
  DMX -- "desired pose [4]" --> HF
  SEL --> CL
  CL -- "communication issue" --> SIG
  SEL --> MEM --> TX
  SIG --> FSM
  FSM -- "FSM state" --> HF
  HF -- "pose error and rate" --> PID
  FSM --> PID
  PID -- "throttle, attitude commands" --> STAB
  STAB -- "motor commands" --> DAQ
  DAQ -- "attitude, height" --> HF
  DAQ -- "low battery, sensor failure,<br/>ESC ready" --> SIG
```

## Model behaviour that depends on this link

From `Communication/Detect Communication Loss/MATLAB Function` and `COMMANDER (ANGLE MODE)/STATE MACHINE LOGIC`:

* After 3 s of model time, `state != connected && error < 0` (held 0.1 s) or a **timestamp that does not change** while > 0 (held 0.5 s) sets *Communication Issue*. The node therefore sends a strictly increasing timestamp starting at 1.0 s.
* In IDLE, any of communication issue, joystick issue, tracking issue, low battery, sensor failure, arming while initializing, **takeoff trigger set**, or controller throttle not near zero raises *Error*: the FSM goes to EMERGENCY STOP (7), then DISABLE (9), and `stop_model` stops the model after 1 s. Consequences:
  * The node must be listening before the model has run for ~3 s (the launch starts it first).
  * Mocap must be streaming before the model starts: *Tracking Loss* = `NOT isTracking AND t > 1 s AND ESC ready`, held 0.2 s.
* E-stop (index 2) is latched by the model on its rising edge; the model then goes EMERGENCY ABORT (8) -> DISABLE (9) and stops. A restart of the model is needed.
* The desired pose is followed in TAKEOFF_HEIGHT (4), FLIGHT (5) and AUTOLAND (6, x y yaw; z goes to 0); yaw also in TAKEOFF_THROTTLE (3). In IDLE / ARMED the model holds the measured x, y. The desired pose is therefore the takeoff target.

The model's flight state machine (`STATE MACHINE TRANSITION`). *Error* is raised by `STATE MACHINE LOGIC` from the conditions above (and, in flight, from flying too low or too high or the arm switch turned off). E-stop takes priority over *Error* in every state except DISABLE:

```mermaid
stateDiagram-v2
  state "1 IDLE" as S1
  state "2 ARMED" as S2
  state "3 TAKEOFF_THROTTLE" as S3
  state "4 TAKEOFF_HEIGHT" as S4
  state "5 FLIGHT" as S5
  state "6 AUTOLAND" as S6
  state "7 EMERGENCY STOP" as S7
  state "8 EMERGENCY ABORT" as S8
  state "9 DISABLE (model stops)" as S9

  state "Normal operation (states 1 to 6)" as NORMAL {
    [*] --> S1
    S1 --> S2: arm
    S2 --> S1: disarm
    S2 --> S3: arm and takeoff
    S3 --> S4: net throttle at trim
    S4 --> S5: takeoff successful
    S4 --> S6: takeoff off or low battery
    S5 --> S6: takeoff off or low battery
  }

  [*] --> NORMAL
  NORMAL --> S7: Error (any of states 1 to 6)
  NORMAL --> S8: E-stop (any of states 1 to 6)
  S6 --> S9: close to ground
  S7 --> S8: E-stop
  S7 --> S9: throttle near zero
  S8 --> S9
  S9 --> [*]: stop_model after 1 s
```

## Node-side rules (safety)

| Condition | Sent to the model |
|---|---|
| No joystick message yet | all triggers 0, issue 0 (as `joytsick_node.py` before its first valid sample): model idles, cannot arm |
| Joystick message older than `watchdog.joystick_timeout` (0.5 s) | issue 1, arm 0, takeoff 0 |
| E-stop seen once | E-stop 1 until the node restarts |
| Arm blocked (no/stale joystick, issue, E-stop, no desired pose) | arm 0; once unblocked, arm passes only after the arm switch has been seen off |
| Takeoff | passes only while arm passes |
| Pose or is_tracking older than `watchdog.pose_timeout` (0.2 s), or is_tracking false | isTracking 0 (pose values hold the last sample) |
| Desired pose not finite or outside `safety.desired_pose_min/max` | message rejected, last valid desired pose kept |
| No desired pose published yet | default hover setpoint (`default_hover.*`): measured x, y, yaw with z = 1.0 m, following the drone while disarmed and frozen on arm (see docs/ros_interfaces.md) |
| No desired pose published and no hover point (no tracking yet, or `default_hover.enabled` false) | zeros sent; arming blocked while `safety.require_desired_pose_to_arm` |

## Out of scope

`QDrone 2 DAQ/Stream Server` (`tcpip://localhost:18491?nagle='off'`) is a second, model-internal stream server inside the DAQ subsystem. This node does not connect to it.
