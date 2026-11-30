# QDrone 2 AprilTag Mapping (AprilTag 36h11)

The `qdrone2_vision` package is an example of building a map of the AprilTags in a room with the QDrone 2's own cameras. It is meant as a starting point for research on vision based localization: before you develop a localization structure (a PnP solve against the map, a filter that fuses it with the IMU, and so on), you need to know where every tag is. This package gives you that map, without motion capture, together with an uncertainty for every tag.

| Executable | Purpose |
|---|---|
| `qdrone2_tag_mapping` | Builds the tag map by bundle adjustment from keyframes of all cameras. Runs online on the drone, or offline from a saved detections log (also on a PC). |
| `qdrone2_tag_print` | Printable PNGs of single tags or of every tag in a map. No ROS needed. |
| `transform_tag_map.py` | Moves a map into the studio frame (x, y on the floor, z up): from one measured tag, a known transform, or by levelling on the floor and wall tags. |

| File | Purpose |
|---|---|
| `launch/qdrone2_tag_mapping_launch.py` | Starts the mapping node with the configuration below |
| `config/cameras.yaml` | Cameras: type, device, capture mode, intrinsics file, `T_body_camera`, exposure |
| `config/calibration/*.yaml` | Nominal intrinsics of every camera (ROS `camera_info` format) |
| `config/tag_list.yaml` | Placeholder list of the printed tags: ids, sizes, optional fixed anchors |
| `config/qdrone2_tag_mapping.yaml` | Mapping node parameters |

The mapping node reads the cameras directly through the Quanser Media API. Do not run another node on the same cameras at the same time.

## 1. How it works

```mermaid
flowchart LR
  subgraph cams[Cameras]
    D[downward CSI 0]
    L[left CSI 1]
    B[back CSI 2]
    R[right CSI 3]
    RS[RealSense]
  end
  D & L & B & R & RS --> DET[tag detection per camera thread]
  DET --> KF[keyframe selection + rig grouping]
  KF --> LOG[tag_map_detections.txt]
  KF --> BA[bundle adjustment on request]
  LOG -. offline .-> BA
  BA --> MAP[tag_map_ba.yaml]
  MAP --> TR[transform_tag_map.py]
  TR --> STUDIO[map in the studio frame]
```

1. One thread per camera grabs frames and detects the 36h11 tags (AprilRobotics detector).
2. A frame becomes a **keyframe** when the camera sees new tags or a clearly different view of them (`keyframe_px`), and it is not blurred (`max_motion_px`). Every keyframe is appended to `detections_file` (tag corners only, no images).
3. **Camera rig.** When one camera takes a keyframe, the frames the other cameras took at the same moment (within `rig.window`, 40 ms) are added with it, and all of them share one body pose through their `T_body_camera`. A floor tag seen only by the downward camera is then connected to the wall tags the RealSense sees at that moment. Frames are only grouped while the drone is still (`rig.max_motion_px`).
4. On request (`solve true`), the poses of all tags and all keyframes are solved together by minimising the reprojection error of every tag corner (Levenberg-Marquardt with a Huber loss). Tag views above `outlier_px` are dropped after the first solve and the problem is solved again.
5. The map is written to `map_output` with the number of views and a 1-sigma position uncertainty for every tag.

What defines the result:

- **The world frame** is set by an *anchor*: one tag with a fixed pose (`anchor.id`). By default the world frame is that tag's frame: for a floor tag the origin is the tag centre, z is up and +y points to the tag's top edge. Pick a large tag on the floor near the middle of the room. `anchor.position` / `anchor.rpy_deg` put it elsewhere. More anchors (tags marked `fixed: true` in `tag_map_file`, with measured poses) tie the frame down better: with a single small anchor the whole map can be rotated by a fraction of a degree about it, about 1 cm at the far walls. The map stays consistent with itself either way.
- **The scale** comes from the printed tag sizes, so they must be right: give every size in `tag_map_file` or one `default_tag_size` for all.
- **How tags get connected.** The anchor does not have to stay in view: the map grows from it. A keyframe with a mapped tag in it gets a pose, and every other tag in it gets a pose from that. A tag is mapped when it has at least `min_tag_observations` (3) keyframes connected this way to the anchor.

Lens models: `pinhole` (plumb_bob with 4 or 5 coefficients, or rational_polynomial with 8) and `fisheye` (equidistant, 4 coefficients) for the 160 degree side cameras.

### Frames

| Frame | Definition |
|---|---|
| world | The frame of the map: the anchor's frame, or the studio frame after `transform_tag_map.py` (x and y on the floor, z up). |
| body | Drone centroid, x forward, y left, z up (same as the flight stack). |
| camera | OpenCV optical frame: x right and y down in the image, z along the optical axis. |
| tag | Origin at the tag centre, x right and y up when looking at the tag, z out of the tag. `size` is the edge of the black square. |

Poses in YAML are `position: [x, y, z]` (m) plus `rpy_deg: [roll, pitch, yaw]` (Z-Y-X Euler angles, degrees, R = Rz(yaw) Ry(pitch) Rx(roll)), or `quaternion: [w, x, y, z]`. `T_body_camera` is the pose of the camera in the body frame.

## 2. Installation on the QDrone 2

```bash
# yaml-cpp
sudo apt install libyaml-cpp-dev

# AprilRobotics apriltag C library. v3.3.0 is the last release that builds with
# the CMake 3.10 of Ubuntu 18.04 (v3.4 needs CMake 3.16).
cd ~ && git clone -b v3.3.0 https://github.com/AprilRobotics/apriltag.git
cd apriltag
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_PYTHON_WRAPPER=OFF
sudo cmake --build build --target install -- -j4
sudo ldconfig

# build
cd ~/ros2 && colcon build --packages-select qdrone2_vision
source install/setup.bash
```

The build stops with an error when OpenCV, apriltag or yaml-cpp is missing. Any OpenCV from 3.3 on works (JetPack 4.2 and later); the planar tag pose and the lens undistortion are implemented in the package, so the results do not depend on the OpenCV version. Check the build output for `-- qdrone2_vision: OpenCV <version>, apriltag: ..., yaml-cpp: ...`.

### Calibration folder

Keep your configuration outside the package so that a change never needs a rebuild:

```bash
mkdir -p ~/qdrone2_calibration
cp -r $(ros2 pkg prefix qdrone2_vision)/share/qdrone2_vision/config/{cameras.yaml,tag_list.yaml,calibration} ~/qdrone2_calibration/
```

The launch file uses `~/qdrone2_calibration/cameras.yaml` and `~/qdrone2_calibration/tag_list.yaml` when they exist, and the files in the package otherwise. It writes its output to `~/qdrone2_calibration` (`output_dir`). Paths inside `cameras.yaml` are relative to that file. All path parameters accept `~/`.

The package versions of `cameras.yaml` and `calibration/*.yaml` are **nominal** (mounting directions, CAD positions and typical lens values): they let the node start, but a map built with them is only as good as these values. See step 2.

## 3. Mapping workflow

| Step | Tool | Result |
|---|---|---|
| 1 | `qdrone2_tag_print` | Tags printed, measured and placed; `tag_list.yaml` |
| 2 | your intrinsics and extrinsics | `calibration/<camera>.yaml` and `T_body_camera` for every camera |
| 3 | `qdrone2_tag_mapping` | `tag_map_ba.yaml`: pose and uncertainty of every tag |
| 4 | `transform_tag_map.py` | The map in the studio frame |

### Step 1: tags

Print the tags at the size you need:

```bash
mkdir -p ~/tags
# ids 0 to 19, 0.16 m black square, 300 dpi
ros2 run qdrone2_vision qdrone2_tag_print tags 0 19 0.16 300 ~/tags
# or every tag listed in a tag file, each at its own size
ros2 run qdrone2_vision qdrone2_tag_print map ~/qdrone2_calibration/tag_list.yaml 300 ~/tags
```

Print at 100 % scale (no "fit to page"), then measure the black square of a few prints and use the measured size. Mount the tags flat (foam board or a rigid backing), keep the white border, and use matte paper on the floor to avoid reflections of the room lights.

Then list them in `~/qdrone2_calibration/tag_list.yaml` (ids and sizes are enough; see the comments in the file). The tags can be placed irregularly; what matters is that neighbouring tags are seen together, so that the views chain every tag to the anchor. Place one large tag on the floor near the middle of the room as the anchor.

Choosing sizes: a tag is reliably detected when its edge is at least about 15 pixels in the image (`min_tag_px`). The edge in pixels is roughly `focal_px * size / distance`:

| Camera | Focal (px) | 0.16 m tag at 1 m | 0.25 m tag at 3 m |
|---|---|---|---|
| downward 640x480 | 453 across, 905 along (pixels not square) | 72 x 145 px | |
| side 820x616, 160 deg | about 255 at the centre | 41 px | 21 px |
| RealSense 640x480 | about 615 | 98 px | 51 px |

At 1 m height the downward camera (640x480 mode) sees roughly a 1.4 x 0.53 m patch of the floor.

### Step 2: camera intrinsics and extrinsics

The node reads the ROS `camera_info` YAML format. Write one file per camera in `~/qdrone2_calibration/calibration/<camera>.yaml`:

```yaml
camera_name: left
image_width: 820
image_height: 616
camera_matrix:
  rows: 3
  cols: 3
  data: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
distortion_model: equidistant        # fisheye: k1 k2 k3 k4
distortion_coefficients:
  rows: 1
  cols: 4
  data: [k1, k2, k3, k4]
```

For the pinhole cameras use `distortion_model: plumb_bob` with `[k1, k2, p1, p2, k3]` (or `rational_polynomial` with 8 values), which is the OpenCV order. A MATLAB `cameraParameters` calibration converts as `fx = K(1,1)`, `cx = K(1,3) - 1` (MATLAB pixel centres start at 1, OpenCV at 0), `[k1 k2 p1 p2 k3] = [RadialDistortion(1:2) TangentialDistortion RadialDistortion(3)]`. A MATLAB fisheye (Scaramuzza) model is a different lens model and cannot be converted. Any calibration tool that writes the ROS `camera_info` format (for example the ROS `camera_calibration` package) works.

The image size in the file must be the size it was calibrated at. When `cameras.yaml` captures at another size with the same aspect ratio (for example 1640x1232 calibrated, 820x616 captured), the intrinsics are scaled automatically and a warning is printed.

`T_body_camera` in `cameras.yaml` is used by the camera rig. The nominal values come from the CAD drawings. An extrinsic error shows up as a higher reprojection RMS on that camera after a solve; measure the camera positions to a few mm and the mounting angles to within a degree. Cameras without `T_body_camera` keep one pose per image.

### Step 3: build the map (`qdrone2_tag_mapping`)

```bash
ros2 launch qdrone2_vision qdrone2_tag_mapping_launch.py
# without a tag list: all tags 0.16 m, world frame on tag 12
ros2 launch qdrone2_vision qdrone2_tag_mapping_launch.py tag_map_file:="" default_tag_size:=0.16 anchor_id:=12
```

Or without the launch file:

```bash
ros2 run qdrone2_vision qdrone2_tag_mapping --ros-args \
    -p cameras_file:=~/qdrone2_calibration/cameras.yaml \
    -p default_tag_size:=0.16 -p anchor.id:=12 \
    -p map_output:=~/qdrone2_calibration/tag_map_ba.yaml
```

| Launch argument | Default | Meaning |
|---|---|---|
| `cameras_file` | `~/qdrone2_calibration/cameras.yaml`, else the package's | Cameras and intrinsics |
| `tag_map_file` | `~/qdrone2_calibration/tag_list.yaml`, else the package's | Tag ids and sizes, fixed anchors (`""` = none) |
| `default_tag_size` | 0 | Size of tags not in `tag_map_file` (0 = the `default_tag_size` of `tag_map_file`; if that is missing too, the tags are ignored) |
| `anchor_id` | -1 | Tag that defines the world frame (-1 = the `fixed` tags of `tag_map_file`) |
| `output_dir` | `~/qdrone2_calibration` | Where `tag_map_ba.yaml` and `tag_map_detections.txt` are written |
| `detections_input` | | Offline solve from this log (no cameras) |
| `params_file` | `config/qdrone2_tag_mapping.yaml` | Other node parameters |

Carry the drone (motors off) slowly through the room. Every tag should be seen in several keyframes and, just as important, together with other tags; walk loops rather than a single pass, and pause for half a second at each spot so the rig can group the cameras. The log every 2 s shows the keyframes per camera and how many tags have enough views. Then:

```bash
ros2 param set /qdrone2_tag_mapping solve true
```

The solve runs in the background (a few seconds to a minute on the Jetson) and can be repeated as more keyframes come in. The log shows the reprojection RMS per camera, tags with a high RMS (bent, moved or misprinted tags), tags that could not be mapped (too few views, or never seen together with mapped tags), the number of poses shared by 2 or more cameras, and the least certain tag.

#### Debug view

While it runs, the node publishes a debug image with every camera and what it detects:

```bash
# on the ground station (same ROS_DOMAIN_ID)
ros2 run rqt_image_view rqt_image_view /qdrone2_tag_mapping/debug_image/compressed
```

(`/qdrone2_tag_mapping/debug_image` is the uncompressed version, sent only while something subscribes; `-p viz.window:=true` opens an OpenCV window on the drone when it has a display, and `-p viz.snapshot_dir:=/tmp/viz` writes `tag_mapping_debug.png` there.)

Each camera image has a top bar with the camera, its frame rate, its keyframe count and what happened to the latest frame (`KEYFRAME`, `KEYFRAME (n tags) + realsense, left` when other cameras were grouped with it, `skipped: moving`, `skipped: 1 small tag`, `same view as the last keyframe`, `waiting`, `no usable tags`), and a bottom bar with the number of tags per quality and the image brightness. Every detected tag is outlined in the colour of its quality, with its id, the quality and reason, and `size px`, `m` decision margin, `e` corner fit error (px), distance and viewing angle (crowded tags only show their id):

| Quality | Meaning |
|---|---|
| GOOD (green) | Usable as is |
| MARGINAL (orange) | Usable, but: `small` (the only tag and under 40 px, no pose by itself), `margin` (decision margin under 60), `bits` (bit errors corrected), `fit` (corner fit error above 0.8 px), `angle` (seen at more than 65 deg), `ambig` (the two possible orientations fit almost equally well: small, far or head-on tag) |
| BAD (red) | `tiny` (under `min_tag_px`), `margin` (under 30), `fit` (corner fit error above 1.5 px: blur, bent tag, wrong intrinsics or wrong tag size), `weak` (dropped by the detector) |
| IGNORED (grey) | Size unknown: not in `tag_map_file` and no `default_tag_size` |

Under the cameras, a table lists every tag seen: keyframe views (dim until it has `min_tag_observations`), the largest size seen, the mean decision margin, the quality and reason at the last check, and after a solve its residual (px) and 1-sigma uncertainty (mm). The anchor is marked `*`.

#### Exposure and gain

`exposure` and `gain` in `cameras.yaml` are applied when a camera opens, and can be changed at run time while watching the debug image. The downward camera's driver starts at maximum exposure, so it uses a manual exposure of 0.15 (15 % of its range) by default, also when `cameras.yaml` does not list one. Some CSI drivers ignore a value they already received, so after a CSI camera opens with a manual exposure, the node sends the exposure again on every frame for 0.5 s, each time offset by a tiny random amount (0.02 to 0.1 % of the range), then once more at the exact value:

```bash
ros2 param set /qdrone2_tag_mapping camera.downward.exposure 0.1
ros2 param set /qdrone2_tag_mapping camera.downward.gain 0.0
ros2 param set /qdrone2_tag_mapping camera.realsense.exposure auto
```

Aim for a brightness of about 80 to 150 with the tags clearly black and white and no glare on the floor, then write the value into `~/qdrone2_calibration/cameras.yaml`. Values are fractions (0..1) of each camera's own range. A shorter exposure also reduces motion blur.

The same parameters can be given at start (`--ros-args -p camera.downward.exposure:=0.1`); they override `cameras.yaml` when the camera opens. `""` means the driver default: it can be given at start, but not at run time once a control has been set (the driver cannot go back to its default on an open camera), so use `auto` or restart the node.

#### Offline solve

Every keyframe is appended to `detections_file`, so the solve can be repeated with other settings or another anchor, also on a PC with the package built (no cameras are opened, the node exits when done):

```bash
ros2 launch qdrone2_vision qdrone2_tag_mapping_launch.py detections_input:=~/qdrone2_calibration/tag_map_detections.txt
# or
ros2 run qdrone2_vision qdrone2_tag_mapping --ros-args -p detections_input:=tag_map_detections.txt \
    -p cameras_file:=~/qdrone2_calibration/cameras.yaml -p default_tag_size:=0.16 -p anchor.id:=12
```

#### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `cameras_file`, `cameras` | , all enabled | Cameras and their intrinsics; optionally only these cameras |
| `tag_map_file` | | Optional: ids and sizes, anchors (`fixed: true`), reference poses for `frame:=map` |
| `default_tag_size` | 0 | Size of tags not in `tag_map_file` (0 = the `default_tag_size` of `tag_map_file`; if that is missing too, the tags are ignored) |
| `anchor.id` | -1 | Tag that defines the world frame (-1 = only the `fixed` tags of the map) |
| `anchor.position`, `anchor.rpy_deg` | map pose or 0, 0 | World pose of the anchor |
| `frame` | anchor | `anchor`, or `map` (best fit to the poses in `tag_map_file`) |
| `min_tag_px`, `single_tag_min_px` | 15, 40 | Smallest usable tag; a keyframe with one tag needs it this big |
| `min_tag_observations` | 3 | Keyframes needed to map a tag |
| `keyframe_px`, `min_interval` | 30, 0.25 | New keyframe when the tags moved this much (px), at most every 0.25 s per camera |
| `max_motion_px` | 8 | Skip blurred frames (tags moved more than this since the previous frame) |
| `max_keyframes_per_camera` | 1500 | Stop collecting after this many |
| `pixel_sigma`, `huber_px`, `outlier_px`, `max_iterations` | 1.0, 1.5, 4.0, 50 | Solver settings; tag views above `outlier_px` RMS are dropped after the first solve |
| `detections_file`, `detections_input` | `tag_map_detections.txt`, | Keyframe log; offline solve from a log |
| `map_output` | `tag_map_ba.yaml` | Output map |
| `solve` | false | Set true at run time to solve now |
| `rig.enable` | true | Tie simultaneous images of different cameras together with `T_body_camera` |
| `rig.window` | 0.04 | Frames of different cameras this close in time form one rig frame (s) |
| `rig.max_motion_px` | 3.0 | Only group frames whose tags moved less than this per frame (px): drone still |
| `rig.group_by_time` | false | Offline logs written without rig groups: group their keyframes by time |
| `camera.<name>.exposure`, `camera.<name>.gain` | `cameras.yaml` | Image controls, settable at run time |
| `cpu.nice`, `cpu.cores` | 10, any | Camera threads run at a lower priority, optionally only on these cores |
| `viz.enable`, `viz.rate` | true, 2.0 | Publish the debug image, at this rate (Hz) |
| `viz.tile_width`, `viz.columns` | 480, 3 | Size of each camera image, cameras per row |
| `viz.jpeg_quality` | 80 | Compression of `~/debug_image/compressed` |
| `viz.window`, `viz.snapshot_dir` | false, | OpenCV window on the drone, PNG output folder |

#### Output

`tag_map_ba.yaml` has one line per tag:

```yaml
tag_family: tag36h11
room:
  size: [5.200, 6.100, 2.400]
  origin: [-2.600, -3.050, -0.300]
tags:
  - {id: 12, size: 0.2400, position: [0.0000, 0.0000, 0.0000], rpy_deg: [0.000, 0.000, 0.000], observations: 41, position_std: 0.0000}
  - {id: 20, size: 0.2500, position: [1.8312, -2.9471, 1.2105], rpy_deg: [90.412, 0.233, 0.871], observations: 17, position_std: 0.0031}
```

`position_std` is the 1-sigma position uncertainty relative to the anchor (conservative). Without `room` in `tag_map_file`, the room is set to the box around the tags. The node also publishes `~/status` (`std_msgs/String`, every 2 s).

### Step 4: studio frame (`transform_tag_map.py`)

A map from `qdrone2_tag_mapping` is in the frame of its anchor tag. With a floor anchor it is already level (only the origin and heading may differ from the studio); with a wall anchor the map's z points out of the wall. `transform_tag_map.py` applies one rigid transform to the whole map (positions and orientations; sizes and statistics are kept), relabels the surfaces and recomputes the room box. Pick one of:

```bash
# A. measure the anchor tag in the studio: centre position (m) and the direction its face looks.
#    Example: tag 16 on the wall at the -y end of the room, centre 1.20 m high:
ros2 run qdrone2_vision transform_tag_map.py ~/qdrone2_calibration/tag_map_ba.yaml \
    --anchor 16 --position 0.0 -2.95 1.20 --facing=+y --level --align-walls \
    --out ~/qdrone2_calibration/tag_map.yaml

# B. a known pose of the map frame in the studio frame: position (m) and rpy_deg
ros2 run qdrone2_vision transform_tag_map.py tag_map_ba.yaml --transform X Y Z ROLL PITCH YAW --level \
    --out ~/qdrone2_calibration/tag_map.yaml

# C. a floor-anchored map that only needs to be made exactly level, floor at z = 0
ros2 run qdrone2_vision transform_tag_map.py tag_map_ba.yaml --level --floor-z 0.0
```

| Option | Meaning |
|---|---|
| `--anchor ID --position X Y Z` | Studio position of the centre of tag ID (tape measure from the studio origin) |
| `--facing=up` / `--facing=+x` / `-x` / `+y` / `-y` | Direction the printed face looks into the room. A tag on the wall at the -y end faces +y. Wall tags are assumed upright (top edge up); write it with `=` (or `px nx py ny`) because `-y` looks like an option. `--yaw DEG` turns a floor anchor's top edge away from +y. |
| `--rpy R P Y` | Full studio orientation of the anchor instead of `--facing` (deg, `rpy_deg` convention) |
| `--transform X Y Z R P Y` | Pose of the map frame in the studio frame (m, deg) |
| `--level` | Turns the map (about the anchor) so the floor tags face straight up and the upright wall tags have their top edge straight up. A wall tag mounted 2 deg off would otherwise tilt the whole map by 2 deg (10 cm at 3 m). Alone, it treats the tags within 45 deg of the current z as the floor, so a wall-anchored map needs `--anchor ... --facing` first. |
| `--align-walls` | Turns the map about z so the wall tags face exactly +-x / +-y. Use it when the walls are parallel to the studio axes. |
| `--floor-z Z` | Moves the map vertically so the floor tags sit at height Z |
| `--room SX SY SZ OX OY OZ`, `--keep-room`, `--margin` | Room box: given, kept (only when the transform does not move the map), or (default) the box around the tags plus 0.3 m |
| `--keep-surfaces` | Do not relabel `surface` |

The tool prints the total transform, the remaining tilt of every floor and wall tag (more than 3 deg means a tag that is not flat or not upright, or poorly mapped), the height spread of the floor tags and the new room.

Instead of transforming afterwards, the bundle adjustment can be solved again offline directly in the studio frame by giving the anchor's studio pose:

```bash
ros2 run qdrone2_vision qdrone2_tag_mapping --ros-args -p detections_input:=tag_map_detections.txt \
    -p cameras_file:=~/qdrone2_calibration/cameras.yaml -p default_tag_size:=0.16 \
    -p anchor.id:=16 -p anchor.position:="[0.0, -2.95, 1.20]" -p anchor.rpy_deg:="[90.0, 0.0, 180.0]"
```

(`rpy_deg` for an upright wall tag facing +x, -y, -x, +y: `[90, 0, 90]`, `[90, 0, 0]`, `[90, 0, -90]`, `[90, 0, 180]`.) Run `transform_tag_map.py --level --align-walls` on the result anyway, for the reason above.

## 4. Building a localization on the map

The map gives every tag corner a world position. A tag based localization can be built on top of it with the same building blocks the mapping node uses, all in the headers of this package:

| Header | Contents |
|---|---|
| `qd2_vision.hpp` | `Pose`, `CameraModel` (pinhole and fisheye intrinsics, projection, undistortion), `TagMap` (load / save the map YAML), the AprilTag detector wrapper, `solve_camera_pose` (multi-tag PnP against the map, with a 6x6 covariance), `camera_to_body` (camera pose and covariance moved to the drone centroid) |
| `qd2_camera_source.hpp` | `load_cameras_yaml`, and `CameraSource`: CSI and RealSense capture through the Quanser Media API, with exposure and gain controls |
| `qd2_camera_params.hpp` | Run-time `camera.<name>.exposure` / `gain` parameters |
| `qd2_tag_mapping.hpp` | Keyframes, the detections log and the bundle adjustment (`build_tag_map`) |
| `qd2_tag_viz.hpp` | Detection quality grading and the debug image |

A typical next step: for every camera frame, detect the tags, look up their corners in the map, solve the camera pose by PnP, move it to the body with `T_body_camera`, and then combine the cameras and fuse with the IMU. `position_std` tells you which tags to trust. With motion capture available, compare the vision pose against it to measure the accuracy of the map and of the localization.

## 5. Troubleshooting

| Symptom | What to check |
|---|---|
| A camera shows 0 fps | Another node holds the camera, wrong `device`, or an unsupported `width`/`height`/`rate` combination. The error is in the log. |
| `no usable tags` on a camera that sees tags | Tags too small (`tiny`), not in `tag_map_file` and no `default_tag_size` (grey, IGNORED), or a single tag under `single_tag_min_px`. |
| Many `BAD fit` tags | Wrong intrinsics (nominal files, wrong lens model, calibration size), wrong tag size, motion blur or bent tags. |
| Log: `not mapped (too few views, or never seen together with mapped tags or with the rig)` | The `kf` column of the debug table gives the keyframe count of each tag: below 3, collect more views of it. At 3 or more, its keyframes were never connected to the anchor: check that the debug image shows `+ <other cameras>` on keyframes (hold the drone still), that the camera has `T_body_camera`, and that `rig.enable` is true. |
| Log: `0 of them shared by 2+ cameras` | No rig frames: the drone was moving whenever a keyframe was taken (`KEYFRAME ..., moving: not grouped`), or the other cameras saw no tags at that moment. Pause at each spot. |
| One camera has a much higher RMS than the others after a solve with the rig | Its `T_body_camera` does not match the real mounting (or its intrinsics). Check the CAD values (axes and signs), or solve with `rig.enable:=false` to compare. |
| Log: `tag N: RMS 1.0 px over M views` | Mildly high for that tag: not flat (curled paper), printed at a slightly different size, or seen mostly at the image edge of a camera with weaker intrinsics. Up to about 1.5 px is harmless; above that, check the tag. |
| Map scale off (distances too long or short) | Tag sizes: measure the printed black squares. |
| Map tilted, floor tags at `rpy_deg` near +-90 deg | The anchor is a wall tag: step 4. |
| Image washed out or too dark | `exposure` / `gain`; watch the brightness in the debug image. |
| Flight stack slow while mapping on a flying drone | CPU: lower `process_rate` in `cameras.yaml`, disable cameras that see no tags (`enabled: false`), raise `cpu.nice`, or keep the camera threads off the flight stack's core with `cpu.cores`. |

## 6. Validation

The mapping was tested on synthetic images rendered with the QDrone 2 camera layout (pinhole downward and RealSense, 160 degree fisheye side cameras), with apriltag 3.3.0:

| Test | Result |
|---|---|
| Irregular room (79 tags moved by up to 15 cm / 10 deg, 6 on tilted boxes), 60 drone poses = 266 images, one 0.16 m anchor | All 79 tags mapped, reprojection RMS 0.20 px, solve 4 to 30 s (cloud CPU). Map shape 1.2 mm from the truth after alignment; 11 mm mean without alignment (rotation about the single anchor); 1.5 mm with three anchors. |
| Camera rig: floor tags seen only by the downward camera, wall tags only by the RealSense, anchor on a wall tag, 80 drone poses | Without the rig: floor tags mean 17 mm, max 160 mm. With the rig: 16 floor tags, mean 1.0 mm, max 2.3 mm; wall tags 0.9 mm. With the second camera's image 25 ms late while the drone moves (0.3 m/s, 20 deg/s): floor 11 mm mean, 20 mm max, which is why frames are only grouped while the drone is still. |
| `transform_tag_map.py`, map anchored on a wall tag mounted 2 / 1 / 1.5 deg off, 3 mm mapping noise | Anchor only: 134 mm RMS tag error; `--level`: 45 mm; `--level --align-walls`: 5 mm |

Real images will be somewhat worse (blur, rolling shutter, printing and mounting errors).
