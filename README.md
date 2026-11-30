# qdrone2_ros2

ROS 2 packages for the Quanser QDrone 2. The drone flies with the QUARC flight model `QD2_DroneStack_PID_2021a`. For more information regarding this simulink model please refer to the [Quanser Academic Resources](https://github.com/quanser/Quanser_Academic_Resources/tree/dev-windows/5_research/autonomous_vehicles/qdrone2).


| Package | Runs on | Purpose |
|---|---|---|
| [qdrone2_hardware](qdrone2_hardware) | QDrone 2 | Stream server between ROS 2 topics and the QUARC flight model. It sends joystick triggers, measured and desired pose to the model, and starts / stops the model with `quarc_run`. |
| [mission_server](mission_server) (`qdrone2_mission_server`) | Ground station | Game controller node, VRPN motion capture client and an example circle trajectory. |
| [qdrone2_vision](qdrone2_vision) | QDrone 2 (offline solve also on a PC) | AprilTag 36h11 mapping example: builds a map of the tags in the room from the drone's cameras, as a starting point for a tag based localization. |

The mission server package can also be deployed directly on the QDrone 2 instead of a ground station, as long as:
- the VRPN server address points to the motion capture computer, as seen from the drone's network (`vrpn_server_address:=<host>:<port>`, default `192.168.2.227:3883`), and
- the game controller is connected directly to the QDrone 2 through a USB hub.

All nodes then run on the drone, so no ROS 2 traffic has to cross the Wi-Fi. Build `qdrone2_mission_server` in the drone's workspace together with the other packages, and make sure the ground station software listed under Required software (in particular the Quanser Python API) is installed on the drone.

```bash
# on the QDrone 2
ros2 launch qdrone2_mission_server mission_server_launch.py vrpn_server_address:=<mocap host>:3883 tracker_name:=RigidBody
```

```mermaid
flowchart LR
  MOCAP[("Motion capture")] -- VRPN --> MS
  subgraph GS["Ground station"]
    MS["qdrone2_mission_server<br/>joystick, VRPN, trajectory"]
  end
  subgraph DR["QDrone 2"]
    HWN["qdrone2_hardware"]
    RT["QUARC model<br/>QD2_DroneStack_PID_2021a"]
    VIS["qdrone2_vision<br/>tag mapping"]
    CAM[("Cameras")]
  end
  MS -- "ROS 2 topics (Wi-Fi)" --> HWN
  HWN -- "Quanser stream (localhost)" --> RT
  CAM --> VIS
  VIS -- "debug image (ROS 2)" --> GS
```

## Compatibility

| | QDrone 2 | Ground station |
|---|---|---|
| OS | Ubuntu 18.04 (QDrone 2 image, NVIDIA Jetson, JetPack 4.x) | Ubuntu with a ROS 2 distribution |
| ROS 2 | Eloquent. `qdrone2_hardware` and `qdrone2_vision` also build on newer distributions (Foxy and later). | Eloquent or newer. The launch files support both the Eloquent (`node_executable`, `node_name`) and the Foxy+ (`executable`, `name`) launch APIs. |
| Build tools | colcon, CMake 3.10, GCC 7 (C++14 for `qdrone2_hardware`, C++17 for `qdrone2_vision`) | colcon, CMake 3.8 or later |
| Python | 3.6 | The Python 3 of the ROS 2 distribution |

Notes:
- The drone and the ground station talk over ROS 2 topics. Both need the same `ROS_DOMAIN_ID` and must be able to discover each other (same network, multicast allowed).
- Mixing ROS 2 distributions between machines (Eloquent on the drone, a newer one on the ground station) is not officially supported by ROS 2. The packages only use standard message types (`std_msgs`, `geometry_msgs`, `sensor_msgs`), which usually work across distributions. If topics do not get through, use the same distribution on both machines.
- On Eloquent, give real-valued parameters with a decimal point (`1.0`, not `1`). An integer value sent to a double parameter can be rejected.

## Required software

### QDrone 2

| Software | Needed by | Notes |
|---|---|---|
| ROS 2 Eloquent (`rclcpp`, `std_msgs`, `sensor_msgs`, `rcl_interfaces`, `launch`, `launch_ros`) | all drone packages | Installed on the QDrone 2 image |
| Quanser SDK: headers in `/usr/include/quanser`, `libquanser_communications`, `libquanser_runtime`, `libquanser_common` | `qdrone2_hardware` | Not a rosdep key. `QUANSER_INCLUDE_DIR` / `QUANSER_LIBRARY_DIR` override the paths for other installs. |
| Quanser SDK Media API: `libquanser_media` | `qdrone2_vision` | Reads the CSI cameras and the RealSense directly. |
| QUARC runtime with `quarc_target_manager` running | `qdrone2_hardware` | Runs the flight model. |
| Built flight model `QD2_DroneStack_PID_2021a.rt-linux_qdrone2` | `qdrone2_hardware` | Initial Release is included. If changes are made to the source file, build it with MATLAB R2021a + QUARC: see [qdrone2_hardware/rt/README.md](qdrone2_hardware/rt/README.md). |
| OpenCV 3.3 or later (`core imgproc imgcodecs calib3d highgui`) | `qdrone2_vision` | JetPack 4.2 / 4.3 ship 3.3.1, JetPack 4.4 and later ship 4.1.1; both work. |
| yaml-cpp (`libyaml-cpp-dev`) | `qdrone2_vision` | `sudo apt install libyaml-cpp-dev` |
| AprilRobotics apriltag C library, v3.1 to v3.3 | `qdrone2_vision` | Built from source; v3.4 and later need CMake 3.16. See below. |
| `python3-yaml`, `python3-numpy` | `qdrone2_hardware` launch file, `transform_tag_map.py` | |

apriltag on Ubuntu 18.04:

```bash
cd ~ && git clone -b v3.3.0 https://github.com/AprilRobotics/apriltag.git
cd apriltag
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_PYTHON_WRAPPER=OFF
sudo cmake --build build --target install -- -j4
sudo ldconfig
```

### Ground station

| Software | Needed by | Notes |
|---|---|---|
| ROS 2 (`rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `rcl_interfaces`, `launch`, `launch_ros`) | `qdrone2_mission_server` | |
| Quanser Python API (`quanser.devices`, `quanser.communications`) | joystick and VRPN nodes | Installed with the Quanser SDK (pip packages). Not a rosdep key. |
| `python3-numpy` | `circle_trajectory.py` | |
| A game controller supported by `quanser.devices.GameController` | `joytsick_node.py` | |
| A motion capture system that streams VRPN (for example OptiTrack Motive) | `vrpn_server.py` | Needed to fly with `qdrone2_hardware`: the model only arms while the drone is tracked. |
| `rqt_image_view` (optional) | viewing the `qdrone2_vision` debug image | `ros2 run rqt_image_view rqt_image_view /qdrone2_tag_mapping/debug_image/compressed` |

## Build

Clone the repository into the `src` folder of a colcon workspace on each machine and build only the packages that machine runs:

```bash
# QDrone 2
cd ~/ros2_ws && colcon build --packages-select qdrone2_hardware qdrone2_vision
source install/setup.bash

# ground station
cd ~/ros2_ws && colcon build --packages-select qdrone2_mission_server
source install/setup.bash
```

`qdrone2_vision` stops the build with an error when OpenCV, apriltag or yaml-cpp is missing. If you only need flight, build `qdrone2_hardware` alone.

## Documentation

- [qdrone2_hardware/README.md](qdrone2_hardware/README.md): running a flight, safety, troubleshooting. Topics and parameters: [docs/ros_interfaces.md](qdrone2_hardware/docs/ros_interfaces.md); stream packet layout: [docs/stream_protocol.md](qdrone2_hardware/docs/stream_protocol.md).
- [mission_server/docs/MissionServer_Parameter_Examples.md](mission_server/docs/MissionServer_Parameter_Examples.md): mission server parameters.
- [qdrone2_vision/README.md](qdrone2_vision/README.md) and [qdrone2_vision/docs/QDrone2_Tag_Mapping.md](qdrone2_vision/docs/QDrone2_Tag_Mapping.md): tag mapping workflow, camera configuration, parameters.

## License

Apache-2.0, as declared in each package's `package.xml`.
