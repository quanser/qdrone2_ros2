# qdrone2_vision

AprilTag mapping example for the Quanser QDrone 2 (ROS 2, Eloquent and later).

`qdrone2_tag_mapping` builds a map of the AprilTags (36h11) in a room from the drone's own cameras (four CSI cameras and the RealSense) by bundle adjustment, without motion capture. The map gives the pose and uncertainty of every tag, and is the starting point for developing a tag based localization.

```bash
colcon build --packages-select qdrone2_vision
ros2 launch qdrone2_vision qdrone2_tag_mapping_launch.py
# carry the drone slowly through the room, then
ros2 param set /qdrone2_tag_mapping solve true
```

Also included: `qdrone2_tag_print` (printable tags) and `transform_tag_map.py` (moves the map into the studio frame).

Installation, the full workflow, parameters and troubleshooting: [docs/QDrone2_Tag_Mapping.md](docs/QDrone2_Tag_Mapping.md).
