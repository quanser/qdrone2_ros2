// =============================================================================
// qdrone2_tag_mapping.cpp
//
// AprilTag map from the drone's own cameras, without motion capture (bundle
// adjustment). Use it when the tags are placed irregularly and no mocap is
// available to survey them. The resulting map is the starting point for a tag
// based localization: every tag has a pose and a 1-sigma uncertainty.
//
// Camera rig (rig.enable, default on): when a camera takes a keyframe, the frames
// of the other cameras taken at the same moment (within rig.window, drone still)
// are added with it, and the bundle adjustment ties them together with the
// T_body_camera of cameras.yaml: one body pose for all of them. Tags seen only by
// one camera (floor tags in the downward camera) are then connected to tags seen
// by another (walls in the RealSense). Hold the drone still for a moment at each
// spot: frames taken while it moves are not grouped (rig.max_motion_px).
// With rig.enable:=false only the intrinsics are used and every image has its
// own pose (a tag is connected only through images that also show mapped tags).
//
// Exposure and gain per camera: cameras.yaml (exposure: / gain:) or at run time
//   ros2 param set /qdrone2_tag_mapping camera.downward.exposure 0.1
//
//   1. Choose an anchor: one tag whose pose defines the world frame, ideally a
//      large tag on the floor near the middle of the room (anchor.id). Its pose is
//      anchor.position / anchor.rpy_deg (default: world = tag frame, so z is up for
//      a floor tag and +y points to the tag's top edge). More anchors can be given
//      in tag_map_file with `fixed: true`, which also removes the small rigid error
//      a single anchor leaves.
//   2. Carry the drone (or fly it on another source) slowly through the room so
//      that every tag is seen several times, and together with its neighbours.
//      The node keeps a keyframe whenever a camera sees new tags or a clearly
//      different view, and appends every keyframe to detections_file.
//   3. ros2 param set /qdrone2_tag_mapping solve true    (can be repeated)
//      The map is written to map_output with the 1-sigma uncertainty of every tag.
//
// Offline (no cameras, also on another computer):
//   ros2 run qdrone2_vision qdrone2_tag_mapping --ros-args -p detections_input:=tag_map_detections.txt
//       -p cameras_file:=... -p anchor.id:=12 -p default_tag_size:=0.16
//
// Visualization (viz.*): every camera image with its detections, colour coded by
// detection quality (GOOD / MARGINAL / BAD / IGNORED, see qd2_tag_viz.hpp), the
// keyframe decision of each camera, and a table of all tags (views, size, margin,
// quality, and the bundle adjustment residual after a solve):
//   ~/debug_image/compressed   sensor_msgs/CompressedImage (JPEG): rqt_image_view on the ground station
//   ~/debug_image              sensor_msgs/Image (bgr8, only while someone subscribes)
//   viz.window:=true           OpenCV window on the drone (needs a display / ssh -X)
//   viz.snapshot_dir:=<dir>    writes tag_mapping_debug.png there
//
// frame:=map aligns the result to the poses in tag_map_file (best fit over all
// common tags) instead of the anchor, e.g. to keep the frame of a nominal map.
//
// Threads and locking (online mode):
//   one thread per camera   grab, detect, keyframe decision (loop, consider_keyframe)
//   ROS executor            2 s status timer (tick, which also starts a solve), debug image
//                           timer (publish_viz), parameter callback
//   worker_                 one bundle adjustment at a time (solve), on a copy of the keyframes
//   rig_mtx_    Cam::recent of all cameras, next_group_ (keyframe decision and rig companions)
//   kf_mtx_     kfs_, views_, det_log_
//   stats_mtx_  tag_stats_, last_solve_ (debug table)
//   Cam::ctl_mtx / Cam::viz_mtx   that camera's control string / debug tile
// Lock order when nested: rig_mtx_ before kf_mtx_, stats_mtx_ before kf_mtx_.
// Configuration members are written in the constructor only and read-only afterwards.
// In offline mode (detections_input) no camera thread runs: worker_ reads the log, solves
// once and shuts ROS down.
//
// Data flow (online mode), one frame of one camera:
//   grab (gray) -> TagDetector::detect -> `all` detections (4 corners each, px, raw image)
//     -> `dets` = all with a known tag size and side >= min_tag_px (usable for the map)
//     -> consider_keyframe(): blur / content / novelty tests, rig companions from the other
//        cameras' recent frames, append to kfs_ and to the detections log
//     -> render_tile() at viz.rate: the debug tile of this camera
//   The pixel corners are stored as detected (distorted); the lens model is applied inside the
//   bundle adjustment (build_tag_map in qd2_tag_mapping.hpp), never here.
//
// Debug image pipeline (what you see in rqt_image_view):
//   1. Camera thread, render_tile(): grades every detection with tag_quality() (single-tag pose
//      through the real lens model, see qd2_tag_viz.hpp), draws the tile with draw_camera_tile()
//      and stores it in Cam::tile under Cam::viz_mtx. The tile is only redrawn every
//      1 / viz.rate s, so rendering costs little on the camera thread.
//   2. Executor thread, publish_viz() (timer at viz.rate): copies the latest tile of every camera,
//      arranges them with mosaic() in rows of viz.columns, appends render_table() (one row per
//      tag) below, then JPEG-encodes / publishes / writes / shows the result. Tiles and table can
//      therefore be up to one viz period apart in time.
// =============================================================================
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <sys/stat.h>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

#include "qdrone2_vision/qd2_camera_params.hpp"
#include "qdrone2_vision/qd2_camera_source.hpp"
#include "qdrone2_vision/qd2_ros_compat.hpp"
#include "qdrone2_vision/qd2_tag_mapping.hpp"
#include "qdrone2_vision/qd2_tag_viz.hpp"
#include "qdrone2_vision/qd2_vision.hpp"

using namespace std::chrono_literals;

// ROS 2 node "qdrone2_tag_mapping". Collects keyframes (tag corner detections) from all
// configured cameras and builds a tag map with qd2v::build_tag_map() on request.
// Publishes ~/status (std_msgs/String, every 2 s) and the debug images described above.
class TagMapping : public rclcpp::Node {
 public:
  // Reads parameters (all read-only except `solve` and the camera.<name>.* controls), loads
  // the cameras and the optional tag map, then either starts the offline solve or the camera
  // threads and timers. Throws std::runtime_error on a configuration error (main() prints usage).
  TagMapping() : Node("qdrone2_tag_mapping") {
    cams_file_ = qd2v::expand_user(declare("cameras_file", std::string(""), "cameras YAML (intrinsics)"));
    const auto only = declare("cameras", std::vector<std::string>{}, "Cameras to use (empty = all enabled)");
    map_file_ = qd2v::expand_user(declare("tag_map_file", std::string(""),
                                          "Optional: tag ids and sizes, anchors (fixed: true), reference poses for frame:=map"));
    default_size_ = declare("default_tag_size", 0.0, "Size of tags not in tag_map_file (0 = default_tag_size of the file, else ignore them)");
    anchor_id_ = static_cast<int>(declare("anchor.id", int64_t(-1), "Tag that defines the world frame (-1 = fixed tags of the map)"));
    anchor_pos_ = declare("anchor.position", std::vector<double>{},
                          "World position of the anchor (empty = its pose in tag_map_file, else 0 0 0)");
    anchor_rpy_ = declare("anchor.rpy_deg", std::vector<double>{0.0, 0.0, 0.0}, "World orientation of the anchor (deg)");
    frame_ = declare("frame", std::string("anchor"), "anchor | map (best fit to the poses in tag_map_file)");

    opt_.min_tag_px = declare("min_tag_px", 15.0, "Ignore smaller detections (px edge)");
    opt_.single_tag_min_px = declare("single_tag_min_px", 40.0, "A view of a single tag counts when it is at least this big");
    opt_.min_tag_observations = static_cast<int>(declare("min_tag_observations", int64_t(3), "Views needed to map a tag"));
    opt_.pixel_sigma = declare("pixel_sigma", 1.0, "Corner noise (px)");
    opt_.huber_px = declare("huber_px", 1.5, "Huber threshold of the robust loss (px)");
    opt_.outlier_px = declare("outlier_px", 4.0, "Drop a tag view above this RMS after the first solve (px)");
    opt_.max_iterations = static_cast<int>(declare("max_iterations", int64_t(50), "Levenberg-Marquardt iterations"));
    keyframe_px_ = declare("keyframe_px", 30.0, "New keyframe when the tags moved this much in the image (px) ...");
    min_interval_ = declare("min_interval", 0.25, "... and at least this long after the last one (s)");
    max_blur_px_ = declare("max_motion_px", 8.0, "Skip frames whose tags moved more than this since the previous frame (blur)");
    max_keyframes_ = static_cast<int>(declare("max_keyframes_per_camera", int64_t(1500), "Stop adding keyframes after this many"));
    rig_.enabled = declare("rig.enable", true, "Tie simultaneous images of different cameras together with T_body_camera");
    rig_.window = declare("rig.window", 0.04, "Images of different cameras this close in time belong to one rig frame (s)");
    rig_motion_px_ = declare("rig.max_motion_px", 3.0, "Only group frames whose tags moved less than this per frame (px)");
    rig_by_time_ = declare("rig.group_by_time", false,
                           "detections_input without rig groups (older logs): group keyframes by time (rig.window)");
    cpu_cores_ = declare("cpu.cores", std::vector<int64_t>{}, "Cores for the camera threads (empty = any)");
    cpu_nice_ = static_cast<int>(declare("cpu.nice", int64_t(10), "Nice value of the camera threads (0 = unchanged)"));
    det_input_ = qd2v::expand_user(declare("detections_input", std::string(""), "Offline: solve from this detections file"));
    viz_enabled_ = declare("viz.enable", true, "Publish the debug image (~/debug_image, ~/debug_image/compressed)");
    viz_rate_ = std::max(0.2, declare("viz.rate", 2.0, "Debug image rate (Hz)"));
    viz_tile_w_ = static_cast<int>(declare("viz.tile_width", int64_t(480), "Width of each camera image in the debug image (px)"));
    viz_cols_ = static_cast<int>(declare("viz.columns", int64_t(3), "Camera images per row"));
    viz_window_ = declare("viz.window", false, "Also show an OpenCV window (needs a display)");
    viz_dir_ = qd2v::expand_user(declare("viz.snapshot_dir", std::string(""), "If set: write tag_mapping_debug.png here"));
    viz_jpeg_ = static_cast<int>(declare("viz.jpeg_quality", int64_t(80), "JPEG quality of ~/debug_image/compressed"));
    // quality grading of the debug image uses the same size limits as the solver
    // (so a tag graded "tiny" or "small" in the tile is exactly one the solver would not use)
    qlim_.min_tag_px = opt_.min_tag_px;
    qlim_.single_tag_min_px = opt_.single_tag_min_px;
    {
      const char* disp = std::getenv("DISPLAY");
      if (viz_window_ && !(disp && disp[0])) {
        RCLCPP_WARN(get_logger(), "viz.window: no DISPLAY, window disabled (use rqt_image_view on ~/debug_image/compressed)");
        viz_window_ = false;
      }
      if (!viz_dir_.empty()) mkdir(viz_dir_.c_str(), 0775);
    }
    det_output_ = qd2v::expand_user(declare("detections_file", std::string("tag_map_detections.txt"),
                                            "Append every keyframe here (empty = off)"));
    map_out_ = qd2v::expand_user(declare("map_output", std::string("tag_map_ba.yaml"), "Output tag map"));
    {
      rcl_interfaces::msg::ParameterDescriptor d;
      d.description = "Set true to run the bundle adjustment now and write map_output";
      declare_parameter("solve", false, d);
    }
    // Runs in the executor thread. `solve true` only sets a flag (tick() starts the worker);
    // camera.<name>.exposure / gain are validated and queued in cam_params_, picked up by the
    // camera thread with cam_params_.take().
    param_cb_ = qd2::add_parameters_callback(*this, [this](const std::vector<rclcpp::Parameter>& ps) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto& p : ps) {
        if (p.get_name() == "solve" && p.as_bool()) solve_request_ = true;
        bool ok = true;
        std::string why;
        if (cam_params_.on_set(p, ok, why) && !ok) {
          r.successful = false;
          r.reason = why;
        }
      }
      return r;
    });
    pub_status_ = create_publisher<std_msgs::msg::String>("~/status", 10);
    pub_img_ = create_publisher<sensor_msgs::msg::Image>("~/debug_image", 1);
    pub_jpg_ = create_publisher<sensor_msgs::msg::CompressedImage>("~/debug_image/compressed", 1);

    // ------------------------------------------------ cameras (intrinsics)
    // Enabled cameras (optionally filtered by `cameras`) with loadable intrinsics; the
    // calibration is rescaled to the configured capture resolution. Cam::index is the index
    // used in MapKeyframe::camera and in rig_.
    std::string err;
    auto cfgs = qd2v::load_cameras_yaml(cams_file_, &err);
    if (cfgs.empty()) throw std::runtime_error("cannot load cameras '" + cams_file_ + "': " + err);
    for (const auto& c : cfgs) {
      if (!c.enabled) continue;
      if (!only.empty() && std::find(only.begin(), only.end(), c.name) == only.end()) continue;
      auto cam = std::make_shared<Cam>();
      cam->cfg = c;
      if (!cam->model.load_yaml(c.calibration, &err)) {
        RCLCPP_ERROR(get_logger(), "camera %s: no intrinsics (%s), skipped", c.name.c_str(), err.c_str());
        continue;
      }
      // fx, fy, cx, cy scale linearly with the image size (distortion coefficients are
      // dimensionless and do not change), so a calibration at another resolution of the same
      // sensor mode can be reused. This is wrong if the capture mode crops instead of scaling.
      cam->model = cam->model.scaled_to(c.width, c.height);
      cam->index = static_cast<int>(cams_.size());
      cams_.push_back(cam);
    }
    if (cams_.empty()) throw std::runtime_error("no cameras with intrinsics");
    {
      std::vector<qd2v::CameraConfig> used;
      std::string rig_cams, no_ext;
      // rig_.T_body_cam[i] maps points from camera i's optical frame (x right, y down, z forward)
      // to the body frame: p_body = R_body_cam * p_cam + t_body_cam. With a rig group the BA
      // solves one T_world_body and composes T_world_cam = T_world_body * T_body_cam per image.
      for (auto& c : cams_) {
        used.push_back(c->cfg);
        rig_.T_body_cam.push_back(c->cfg.T_body_camera);
        rig_.in_rig.push_back(c->cfg.has_extrinsics);
        (c->cfg.has_extrinsics ? rig_cams : no_ext) += " " + c->cfg.name;
      }
      cam_params_.declare(*this, used);
      if (rig_.enabled)
        RCLCPP_INFO(get_logger(), "camera rig: %s tied together by T_body_camera%s%s", rig_cams.empty() ? "no cameras" : rig_cams.c_str(),
                    no_ext.empty() ? "" : "; without T_body_camera (one pose per image):", no_ext.c_str());
    }
    // Rig group ids start from a time-derived value so that runs appended to the same detections
    // file are unlikely to reuse ids (build_tag_map also separates equal ids far apart in time).
    next_group_ = static_cast<int>(std::fmod(qd2v::system_time_now(), 1e5)) * 1000;

    // ------------------------------------------------ tag sizes, anchors
    // tag_map_file gives sizes and reference poses; tags marked `fixed: true` become extra
    // anchors (the flag is read from the raw YAML since TagMap does not keep it).
    if (!map_file_.empty()) {
      if (!ref_map_.load_yaml(map_file_, &err)) throw std::runtime_error("cannot load tag map: " + err);
      try {
        YAML::Node y = YAML::LoadFile(map_file_);
        map_has_room_ = static_cast<bool>(y["room"]);
        for (const auto& t : y["tags"])
          if (t["fixed"] && t["fixed"].as<bool>()) fixed_ids_.insert(t["id"].as<int>());
      } catch (const std::exception&) {
      }
      // default_tag_size in the file applies to unlisted tags unless the parameter overrides it
      if (default_size_ <= 0 && ref_map_.default_size > 0) default_size_ = ref_map_.default_size;
    }
    if (ref_map_.tags.empty() && default_size_ <= 0)
      throw std::runtime_error("give tag_map_file (ids and sizes) or default_tag_size");
    // At least one anchor is required: tag poses and camera poses can only be recovered up to a
    // common rigid transform (6 DOF gauge freedom), and the BA normal equations are singular
    // until that freedom is removed by holding some tag pose fixed. Metric scale is not a free
    // gauge here because every tag's physical size is known.
    if (anchor_id_ < 0 && fixed_ids_.empty())
      throw std::runtime_error("set anchor.id (or mark tags `fixed: true` in tag_map_file)");
    if (frame_ != "anchor" && frame_ != "map") throw std::runtime_error("frame must be anchor or map");
    if (frame_ == "map" && ref_map_.tags.empty()) throw std::runtime_error("frame:=map needs tag_map_file with poses");

    // Offline mode: solve a saved detections log in worker_ and exit; no cameras are opened.
    if (!det_input_.empty()) {
      RCLCPP_INFO(get_logger(), "offline mode (detections_input is set): solving from %s, the node exits when done", det_input_.c_str());
      worker_ = std::thread([this] {
        std::vector<std::string> names;
        for (auto& c : cams_) names.push_back(c->cfg.name);
        std::string e;
        std::vector<qd2v::MapKeyframe> kfs;
        if (!qd2v::read_keyframes(det_input_, names, kfs, &e)) {
          RCLCPP_ERROR(get_logger(), "%s", e.c_str());
        } else {
          {
            std::lock_guard<std::mutex> lk(kf_mtx_);
            kfs_ = kfs;
          }
          try {
            solve();
          } catch (const std::exception& ex) {
            RCLCPP_ERROR(get_logger(), "mapping failed: %s", ex.what());
          }
        }
        rclcpp::shutdown();
      });
      return;
    }

    // Online mode. The detections log is opened in append mode so several sessions can be
    // collected into one file and solved together later.
    if (!det_output_.empty()) {
      det_log_.open(det_output_, std::ios::app);
      if (!det_log_) RCLCPP_WARN(get_logger(), "cannot write %s", det_output_.c_str());
      else det_log_ << "# qdrone2_tag_mapping detections (F <camera> <stamp> <n>, then <id> 4 corners)\n";
    }
    RCLCPP_INFO(get_logger(), "mapping with %zu cameras; anchor %s; keyframes logged to %s", cams_.size(),
                anchor_id_ >= 0 ? std::to_string(anchor_id_).c_str() : "fixed tags of the map",
                det_output_.empty() ? "(off)" : det_output_.c_str());
    RCLCPP_INFO(get_logger(), "move the drone slowly through the room; build the map with "
                              "'ros2 param set /qdrone2_tag_mapping solve true' (repeatable); Ctrl-C to stop");
    running_ = true;
    // One capture thread per camera; the thread holds its own shared_ptr to the Cam.
    for (auto& c : cams_) {
      auto cp = c;
      c->thread = std::thread([this, cp] {
        // an exception must not end the node (an uncaught exception in a thread aborts the process)
        while (running_ && rclcpp::ok()) {
          try {
            loop(*cp);
            return;
          } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "camera %s: %s (restarting the camera in 1 s)", cp->cfg.name.c_str(), e.what());
          } catch (...) {
            RCLCPP_ERROR(get_logger(), "camera %s: unknown error (restarting the camera in 1 s)", cp->cfg.name.c_str());
          }
          std::this_thread::sleep_for(1s);
        }
      });
    }
    timer_ = create_wall_timer(2s, [this] { tick(); });
    if (viz_enabled_) {
      viz_timer_ = create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / viz_rate_)), [this] {
        try {
          publish_viz();
        } catch (const std::exception& e) {
          RCLCPP_WARN(get_logger(), "debug image: %s", e.what());
        }
      });
      RCLCPP_INFO(get_logger(), "debug image: /qdrone2_tag_mapping/debug_image/compressed (view it with rqt_image_view)");
    }
  }

  // Stops the camera threads (they check running_ at least once per grab timeout of 1 s) and
  // waits for a running solve to finish.
  ~TagMapping() override {
    running_ = false;
    for (auto& c : cams_)
      if (c->thread.joinable()) c->thread.join();
    if (worker_.joinable()) worker_.join();
  }

 private:
  // One camera: configuration, intrinsics, its capture thread and shared state.
  struct Cam {
    qd2v::CameraConfig cfg;
    qd2v::CameraModel model;   // intrinsics scaled to cfg.width x cfg.height
    int index = 0;             // index in cams_ (MapKeyframe::camera)
    std::thread thread;
    // counters: frames and blurred are reset by tick() every 2 s; keyframes counts own and rig
    // keyframes, rig_keyframes only those taken as companion of another camera
    std::atomic<int> frames{0}, keyframes{0}, blurred{0}, rig_keyframes{0};
    // recent frames for the rig (guarded by rig_mtx_)
    // Last 0.5 s of frames with usable detections, so that another camera that takes a
    // keyframe can pick the simultaneous frame of this camera as a rig companion.
    struct Recent {
      double stamp;
      std::vector<qd2v::Detection> dets;
      double motion;  // px per frame (-1 = unknown)
      bool used = false;  // already part of a keyframe (own or rig companion)
    };
    std::deque<Recent> recent;
    std::mutex ctl_mtx;  // guards controls
    std::string controls = "exposure default, gain default";  // current exposure / gain, for status and tile
    // visualization
    std::mutex viz_mtx;    // guards tile
    cv::Mat tile;          // last rendered debug tile of this camera
    double next_viz = 0;   // camera thread only: stamp of the next frame to render
    std::atomic<int> fps_shown{0};  // written by tick() (executor), read for the tile header (camera thread)
  };
  // per-camera keyframe selection state
  // Owned by the camera thread (local in loop()), so no lock: prev = detections of the
  // previous frame (motion estimate), last_kf / last_ids / last_kf_t = the last keyframe.
  struct KfState {
    std::vector<qd2v::Detection> prev, last_kf;
    std::set<int> last_ids;
    double last_kf_t = -1e9;
  };
  // per-tag statistics for the table
  // (guarded by stats_mtx_; frames / margin_sum / best_px over all cameras, grade / issue /
  // camera from the last quality check in a rendered tile)
  struct TagStat {
    int frames = 0;
    double margin_sum = 0, best_px = 0;
    qd2v::TagGrade grade = qd2v::TagGrade::IGNORED;
    std::string issue, camera;
    bool checked = false;
  };

  // Declares a read-only parameter with a description and returns its value.
  template <typename T>
  T declare(const std::string& n, const T& def, const std::string& desc) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = desc;
    d.read_only = true;
    return declare_parameter<T>(n, def, d);
  }

  // Tag edge (m) from tag_map_file, else default_tag_size; 0 means the tag is ignored.
  double size_of(int id) const {
    const qd2v::TagEntry* e = ref_map_.find(id);
    return e ? e->size : default_size_;
  }

  // Mean image displacement (px) of the tag centres common to two detection sets; *common
  // receives the number of common tags (0: no estimate, the function returns 0).
  //   shift = (1/n) * sum_i || c_i(a) - c_i(b) ||_2   over the n ids present in both sets
  // Used two ways: between consecutive frames it is an image-motion (and so motion-blur and
  // rolling-shutter) proxy in px/frame; between a frame and the last keyframe it measures how
  // different the view is. O(|a| * |b|), fine for the handful of tags per image.
  static double mean_shift(const std::vector<qd2v::Detection>& a, const std::vector<qd2v::Detection>& b, int* common) {
    double s = 0;
    int n = 0;
    for (const auto& x : a)
      for (const auto& y : b)
        if (x.id == y.id) { s += cv::norm(x.center - y.center); ++n; }
    if (common) *common = n;
    return n ? s / n : 0;
  }

  // Camera thread body: applies the CPU affinity / nice policy, opens the camera (retrying
  // every 2 s), then per frame: apply pending exposure / gain, grab (1 s timeout), detect tags,
  // keep detections of known size and at least min_tag_px, update the tag table statistics,
  // run the keyframe decision and, at viz.rate, render the debug tile. A grab error other than
  // a timeout closes and reopens the camera.
  void loop(Cam& cam) {
    {
      const std::string e = qd2v::apply_thread_policy(cpu_cores_, cpu_nice_);
      if (!e.empty()) RCLCPP_WARN(get_logger(), "camera %s thread: %s(cpu.cores / cpu.nice)", cam.cfg.name.c_str(), e.c_str());
    }
    qd2v::crash_note("creating the tag detector for", cam.cfg.name);
    // command-line / launch overrides of exposure and gain are applied when the camera opens
    // (the driver default of an unset control can only be had at open time)
    qd2v::CameraConfig open_cfg = cam.cfg;
    {
      qd2v::CameraControls ctl;
      if (cam_params_.take(cam.cfg.name, ctl)) open_cfg.controls = ctl;
    }
    qd2v::CameraSource src(open_cfg);
    qd2v::TagDetector det(cam.cfg.detector);
    std::string err;
    KfState st;
    while (running_ && rclcpp::ok()) {
      RCLCPP_INFO(get_logger(), "opening camera %s (%s %d) ...", cam.cfg.name.c_str(), cam.cfg.type.c_str(), cam.cfg.device);
      if (!src.open(&err)) {
        RCLCPP_ERROR(get_logger(), "camera %s: %s (retrying in 2 s)", cam.cfg.name.c_str(), err.c_str());
        for (int i = 0; i < 20 && running_; ++i) std::this_thread::sleep_for(100ms);
        continue;
      }
      RCLCPP_INFO(get_logger(), "camera %s (%s %d, %dx%d) running, %s", cam.cfg.name.c_str(), cam.cfg.type.c_str(),
                  cam.cfg.device, cam.cfg.width, cam.cfg.height, src.controls().str().c_str());
      while (running_ && rclcpp::ok()) {
        qd2v::CameraControls ctl;
        if (cam_params_.take(cam.cfg.name, ctl)) src.request_controls(ctl);
        cv::Mat gray;
        double stamp;
        const bool got = src.grab(gray, stamp, 1.0, &err);
        const std::string w = src.take_control_warning();
        if (!w.empty()) RCLCPP_WARN(get_logger(), "camera %s: %s", cam.cfg.name.c_str(), w.c_str());
        {
          std::lock_guard<std::mutex> lk(cam.ctl_mtx);
          cam.controls = src.controls().str();
        }
        if (!got) {
          if (err != "timeout") break;
          continue;
        }
        cam.frames++;
        // Render a debug tile only once per 1 / viz.rate s (in camera time); the frames in
        // between are processed for keyframes but not drawn.
        const bool viz_now = viz_enabled_ && stamp >= cam.next_viz;
        // weak (rejected) detections are only collected for frames that are drawn
        std::vector<qd2v::Detection> weak;
        const auto all = det.detect(gray, viz_now ? &weak : nullptr);
        // Usable for the map: tag size known (needed to place its corners in metres) and large
        // enough that the corner noise is small relative to the tag (tiny tags give poorly
        // conditioned poses). `all` is still passed to the tile so ignored tags are visible.
        std::vector<qd2v::Detection> dets;
        for (const auto& d : all)
          if (size_of(d.id) > 0 && d.side_px() >= opt_.min_tag_px) dets.push_back(d);
        // Table statistics count every decoded detection (also unusable ones), per frame and
        // over all cameras: frames, mean decision margin, largest side length seen.
        {
          std::lock_guard<std::mutex> lk(stats_mtx_);
          for (const auto& d : all) {
            TagStat& t = tag_stats_[d.id];
            t.frames++;
            t.margin_sum += d.margin;
            t.best_px = std::max(t.best_px, d.side_px());
          }
        }
        const std::string decision = consider_keyframe(cam, st, dets, stamp);
        if (viz_now) {
          cam.next_viz = stamp + 1.0 / viz_rate_;
          render_tile(cam, gray, all, weak, decision);
        }
      }
      src.close();
    }
  }

  // Keyframe selection; returns what happened to this frame (shown in the debug image).
  // Called from the camera thread with the usable detections of one frame. Criteria, in order:
  //   - at least one usable tag
  //   - not blurred: common tags moved at most max_motion_px since the previous frame
  //   - 2+ tags, or one tag of at least single_tag_min_px (otherwise the view adds little)
  //   - below max_keyframes_per_camera and at least min_interval after the last keyframe
  //   - a new view: a different set of tag ids, or the tags moved keyframe_px from the last keyframe
  // A keyframe is appended to kfs_ and to the detections log, together with its rig companions.
  std::string consider_keyframe(Cam& cam, KfState& st, const std::vector<qd2v::Detection>& dets, double stamp) {
    int common = 0;
    const double motion = mean_shift(dets, st.prev, &common);
    st.prev = dets;
    // the whole decision under rig_mtx_, so another camera never takes this frame as a
    // rig companion while this camera is deciding about it
    std::lock_guard<std::mutex> rig_lock(rig_mtx_);
    // Every frame (also rejected ones) enters the recent buffer: a frame that is not a keyframe
    // for this camera can still be a rig companion of another camera's keyframe. The buffer
    // keeps 0.5 s, much longer than rig.window, so it covers small delays between threads.
    cam.recent.push_back({stamp, dets, common > 0 ? motion : -1.0, false});
    while (!cam.recent.empty() && cam.recent.front().stamp < stamp - 0.5) cam.recent.pop_front();
    if (dets.empty()) return "no usable tags";
    if (common > 0 && motion > max_blur_px_) {
      cam.blurred++;
      char t[80];
      std::snprintf(t, sizeof(t), "skipped: moving (%.0f px/frame)", motion);
      return t;
    }
    // A single small tag constrains the camera pose poorly (the 4 corners of a small square
    // leave depth and tilt weakly determined, and the planar pose can flip between two
    // solutions), so such a view is only kept if the tag is large.
    double biggest = 0;
    for (const auto& d : dets) biggest = std::max(biggest, d.side_px());
    if (dets.size() < 2 && biggest < opt_.single_tag_min_px) {
      char t[80];
      std::snprintf(t, sizeof(t), "skipped: 1 small tag (need 2, or 1 of %.0f+ px)", opt_.single_tag_min_px);
      return t;
    }
    if (cam.keyframes.load() >= max_keyframes_) return "keyframe limit reached";
    if (stamp - st.last_kf_t < min_interval_) return "waiting (min_interval)";
    // Novelty test: a new set of tag ids adds new connections between tags (graph edges for
    // the BA); the same set seen from a clearly different place (mean centre shift >=
    // keyframe_px) adds new geometry. Near-duplicate views only add correlated noise and cost.
    std::set<int> ids;
    for (const auto& d : dets) ids.insert(d.id);
    int c2 = 0;
    const double shift = mean_shift(dets, st.last_kf, &c2);
    if (ids == st.last_ids && shift < keyframe_px_) return "same view as the last keyframe";
    st.last_ids = ids;
    st.last_kf = dets;
    st.last_kf_t = stamp;
    cam.recent.back().used = true;
    std::vector<qd2v::MapKeyframe> add(1);
    add[0].camera = cam.index;
    add[0].stamp = stamp;
    add[0].dets = dets;
    // rig: the frames of the other cameras taken at the same moment, if the drone is still
    // Stillness check: the rig model assumes one body pose for all images of the group, which
    // only holds when the drone does not move between their capture times (cameras are not
    // hardware synchronized). So this frame and the companion must both show less than
    // rig.max_motion_px of tag motion per frame (unknown motion, no common tags, is accepted).
    // From every other rig camera the unused recent frame closest in time within rig.window is
    // taken; each frame is used at most once.
    std::string companions;
    const bool still = common == 0 || motion <= rig_motion_px_;
    if (rig_.enabled && cam.cfg.has_extrinsics && still) {
      for (auto& o : cams_) {
        if (o.get() == &cam || !o->cfg.has_extrinsics) continue;
        // companions count as keyframes of their own camera, so the per-camera limit applies too
        if (o->keyframes.load() >= max_keyframes_) continue;
        Cam::Recent* best = nullptr;
        for (auto& r : o->recent) {
          if (r.used || r.dets.empty() || std::fabs(r.stamp - stamp) > rig_.window) continue;
          if (r.motion > rig_motion_px_) continue;  // motion -1 (unknown) passes
          // closest in time: minimizes the body motion between the two capture instants
          if (!best || std::fabs(r.stamp - stamp) < std::fabs(best->stamp - stamp)) best = &r;
        }
        if (!best) continue;
        best->used = true;
        qd2v::MapKeyframe k;
        k.camera = o->index;
        k.stamp = best->stamp;
        k.dets = best->dets;
        add.push_back(k);
        o->keyframes++;
        o->rig_keyframes++;
        companions += (companions.empty() ? "" : ", ") + o->cfg.name;
      }
    }
    // a group id only when companions were found (a lone keyframe is its own pose node)
    const int group = add.size() > 1 ? next_group_++ : -1;
    // kf_mtx_ is taken while rig_mtx_ is still held (documented lock order rig_mtx_ -> kf_mtx_).
    // The log line is flushed per keyframe so a crash loses at most the current keyframe.
    {
      std::lock_guard<std::mutex> lk(kf_mtx_);
      for (auto& k : add) {
        k.group = group;
        kfs_.push_back(k);
        for (const auto& d : k.dets) views_[d.id]++;
        if (det_log_) qd2v::write_keyframe(det_log_, cams_[k.camera]->cfg.name, k.stamp, k.dets, group);
      }
      if (det_log_) det_log_.flush();
    }
    cam.keyframes++;
    std::string res = "KEYFRAME (" + std::to_string(dets.size()) + " tags)";
    if (!companions.empty()) res += " + " + companions;
    else if (rig_.enabled && cam.cfg.has_extrinsics && !still) res += ", moving: not grouped";
    return res;
  }

  // Camera thread: draws one debug tile (image, detections coloured by quality grade, header
  // with fps / keyframes / last decision, footer with tag counts, brightness and controls),
  // records the grades in tag_stats_ and stores the tile under cam.viz_mtx. A single tag is
  // graded with the stricter single-tag size limit (usable < 2).
  void render_tile(Cam& cam, const cv::Mat& gray, const std::vector<qd2v::Detection>& all,
                   const std::vector<qd2v::Detection>& weak, const std::string& decision) {
    // dets / qual are parallel arrays (qual[i] grades dets[i]): first the decoded detections
    // (`all`, graded on size, decision margin, corner fit and viewing angle), then the weak
    // candidates the detector rejected (always BAD, drawn so the user sees "almost" detections,
    // e.g. too far or too blurred, and knows where a tag is missed).
    std::vector<qd2v::Detection> dets = all;
    std::vector<qd2v::TagQuality> qual;
    int usable = 0;
    for (const auto& d : all) usable += (size_of(d.id) > 0 && d.side_px() >= opt_.min_tag_px) ? 1 : 0;
    for (const auto& d : all) qual.push_back(qd2v::tag_quality(cam.model, d, size_of(d.id), qlim_, false, usable < 2));
    for (const auto& d : weak) {
      dets.push_back(d);
      qual.push_back(qd2v::tag_quality(cam.model, d, size_of(d.id), qlim_, true));
    }
    // The table shows the grade of the most recent rendered view of each tag (from whichever
    // camera drew it last), so it changes as the drone moves; it is not a running average.
    {
      std::lock_guard<std::mutex> lk(stats_mtx_);
      for (const auto& q : qual) {
        if (q.weak) continue;
        TagStat& t = tag_stats_[q.id];
        t.grade = q.grade;
        t.issue = q.code;
        t.camera = cam.cfg.name;
        t.checked = true;
      }
    }
    int good = 0, marg = 0, bad = 0;
    for (const auto& q : qual) {
      if (q.grade == qd2v::TagGrade::GOOD) ++good;
      else if (q.grade == qd2v::TagGrade::MARGINAL) ++marg;
      else if (q.grade == qd2v::TagGrade::BAD) ++bad;
    }
    // Header: camera, frame rate of the last 2 s, keyframes so far (own + rig), and the
    // keyframe decision for this very frame (consider_keyframe's return value).
    // Footer: detection counts per grade, mean image brightness (0..255, to tune exposure /
    // gain: saturated or very dark images reduce the decision margin) and the active controls.
    char head[200], foot[200];
    std::snprintf(head, sizeof(head), "%s  %d fps  %d kf  |  %s", cam.cfg.name.c_str(), cam.fps_shown.load(),
                  cam.keyframes.load(), decision.c_str());
    std::string ctl;
    {
      std::lock_guard<std::mutex> lk(cam.ctl_mtx);
      ctl = cam.controls;
    }
    std::snprintf(foot, sizeof(foot), "tags %zu: %d good, %d marginal, %d bad%s  |  brightness %.0f  |  %s", all.size() + weak.size(),
                  good, marg, bad, weak.empty() ? "" : " (incl. weak)", cv::mean(gray)[0], ctl.c_str());
    // Drawing (the expensive part: resize to viz.tile_width, BGR conversion, overlays) happens
    // outside any lock; only the cv::Mat handle swap is under viz_mtx. cv::Mat is reference
    // counted, and publish_viz() clones the tile, so the camera thread never draws into an
    // image the executor is reading.
    cv::Mat tile = qd2v::draw_camera_tile(gray, dets, qual, head, foot, viz_tile_w_);
    std::lock_guard<std::mutex> lk(cam.viz_mtx);
    cam.tile = tile;
  }

  // Tag table below the camera tiles: one row per tag ever detected with keyframe views, largest
  // size, mean decision margin, last quality grade and, after a solve, the BA residual and
  // 1-sigma position. Rows are laid out in 3 columns; tags with too few views are dimmed.
  // Takes a snapshot under stats_mtx_ and kf_mtx_ and draws outside the locks.
  //
  // Row format, e.g. "  12*  14 kf  163px m85   GOOD BA 0.42/3":
  //   id, '*' if anchor / fixed, number of keyframes showing the tag (views_, the count the
  //   solver compares to min_tag_observations), largest side length seen (px), mean decision
  //   margin over all frames (higher = more reliable decode), grade + reason code of the last
  //   rendered view, and after a solve "BA <rms px>/<1-sigma position mm>".
  // Reading it while mapping: a tag stays dim until it has enough keyframe views; a high BA rms
  // (> 1 px) points at a bent, moved or wrongly sized tag; a large 1-sigma means the tag is
  // weakly connected to the anchor (seen rarely, only far away, or only with few neighbours).
  // Rows are ordered by tag id (std::map) and filled column by column.
  cv::Mat render_table(int width) {
    struct Row { int id; TagStat t; int kf; bool anchor; bool solved; double rms, std_mm; };
    std::vector<Row> rows;
    {
      std::lock_guard<std::mutex> lk(stats_mtx_);
      std::lock_guard<std::mutex> lk2(kf_mtx_);
      for (const auto& kv : tag_stats_) {
        Row r{kv.first, kv.second, views_.count(kv.first) ? views_.at(kv.first) : 0, false, false, 0, 0};
        r.anchor = kv.first == anchor_id_ || fixed_ids_.count(kv.first);
        auto it = last_solve_.find(kv.first);
        if (it != last_solve_.end()) { r.solved = true; r.rms = it->second.rms_px; r.std_mm = 1000 * it->second.position_std; }
        rows.push_back(r);
      }
    }
    // Layout: 3 columns of per_col = ceil(n / 3) rows, 18 px per row; a 46 px header holds the
    // legend lines (y = 18 and 38), the first row's baseline is at y = 58.
    const int line = 18, per_col = std::max(1, (static_cast<int>(rows.size()) + 2) / 3);
    const int col_w = width / 3;
    const int height = 46 + line * std::max(per_col, 1) + 8;
    cv::Mat img(height, width, CV_8UC3, cv::Scalar(36, 36, 36));
    char t[220];
    std::snprintf(t, sizeof(t), "tags seen: %zu  (* anchor)  |  kf = keyframe views (need %d)  px = largest seen  m = mean decision "
                                "margin  quality + reason at the last check  BA = residual px / 1-sigma mm after a solve",
                  rows.size(), opt_.min_tag_observations);
    cv::putText(img, t, cv::Point(8, 18), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
    cv::putText(img, "GOOD", cv::Point(8, 38), cv::FONT_HERSHEY_SIMPLEX, 0.42, qd2v::grade_color(qd2v::TagGrade::GOOD), 1, cv::LINE_AA);
    cv::putText(img, "MARGINAL", cv::Point(60, 38), cv::FONT_HERSHEY_SIMPLEX, 0.42, qd2v::grade_color(qd2v::TagGrade::MARGINAL), 1, cv::LINE_AA);
    cv::putText(img, "BAD", cv::Point(150, 38), cv::FONT_HERSHEY_SIMPLEX, 0.42, qd2v::grade_color(qd2v::TagGrade::BAD), 1, cv::LINE_AA);
    cv::putText(img, "IGNORED (size unknown)", cv::Point(195, 38), cv::FONT_HERSHEY_SIMPLEX, 0.42, qd2v::grade_color(qd2v::TagGrade::IGNORED), 1, cv::LINE_AA);
    char legend[200];
    std::snprintf(legend, sizeof(legend),
                  "tiny: below min_tag_px  small: alone, < %.0f px  margin: weak decode  fit: corners off (blur, "
                  "intrinsics, size)  angle: steep  ambig: orientation  bits: bit errors",
                  opt_.single_tag_min_px);
    cv::putText(img, legend, cv::Point(400, 38), cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(190, 190, 190), 1, cv::LINE_AA);
    for (size_t i = 0; i < rows.size(); ++i) {
      const Row& r = rows[i];
      // column-major placement: entry i goes to column i / per_col, row i % per_col
      const int x = 8 + static_cast<int>(i / per_col) * col_w, y = 58 + static_cast<int>(i % per_col) * line;
      char ba[40] = "";
      if (r.solved) std::snprintf(ba, sizeof(ba), " BA %.2f/%.0f", r.rms, r.std_mm);
      std::snprintf(t, sizeof(t), "%4d%s %3d kf %4.0fpx m%-4.0f %s%s%s%s", r.id, r.anchor ? "*" : " ", r.kf, r.t.best_px,
                    r.t.frames ? r.t.margin_sum / r.t.frames : 0.0, r.t.checked ? qd2v::grade_name(r.t.grade) : "-",
                    r.t.issue.empty() ? "" : " ", r.t.issue.c_str(), ba);
      // colour = grade colour (grey if never graded); dimmed to 60 % while the tag has fewer
      // keyframe views than the solver needs (anchors are exempt: their pose is given)
      cv::Scalar col = r.t.checked ? qd2v::grade_color(r.t.grade) : cv::Scalar(200, 200, 200);
      if (r.kf < opt_.min_tag_observations && !r.anchor) col = col * 0.6;
      cv::putText(img, t, cv::Point(x, y), cv::FONT_HERSHEY_PLAIN, 1.0, col, 1, cv::LINE_AA);
    }
    return img;
  }

  // viz timer (executor thread): mosaic of the camera tiles plus the tag table. Encoding and
  // publishing are skipped for topics without subscribers.
  //
  // Composition (all CV_8UC3, BGR):
  //   +-----------+-----------+-----------+
  //   | cam tile 0| cam tile 1| cam tile 2|   mosaic(): viz.columns tiles per row, each cell
  //   +-----------+-----------+-----------+   sized to the largest tile
  //   | cam tile 3|  (blank)  |  (blank)  |
  //   +-----------+-----------+-----------+
  //   | tag table, full mosaic width        |   render_table(top.cols)
  //   +-------------------------------------+
  // Outputs, each independent: ~/debug_image/compressed (JPEG, viz.jpeg_quality; the cheap one
  // to view over WiFi), ~/debug_image (raw bgr8, large), viz.snapshot_dir PNG (overwritten every
  // period) and the viz.window OpenCV window. The snapshot and window are written every period
  // regardless of subscribers.
  void publish_viz() {
    std::vector<cv::Mat> tiles;
    // Clone under the lock so the camera thread can replace its tile immediately; a camera
    // that has not rendered yet gets a 4:3 placeholder so the mosaic layout stays stable.
    for (auto& c : cams_) {
      std::lock_guard<std::mutex> lk(c->viz_mtx);
      if (!c->tile.empty()) {
        tiles.push_back(c->tile.clone());
      } else {
        cv::Mat blank(viz_tile_w_ * 3 / 4, viz_tile_w_, CV_8UC3, cv::Scalar(45, 45, 45));
        cv::putText(blank, c->cfg.name + ": no image yet", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                    cv::Scalar(200, 200, 200), 1, cv::LINE_AA);
        tiles.push_back(blank);
      }
    }
    cv::Mat top = qd2v::mosaic(tiles, std::max(1, viz_cols_));
    if (top.empty()) return;
    cv::Mat table = render_table(top.cols);
    cv::Mat img;
    cv::vconcat(top, table, img);
    const auto stamp = now();
    if (pub_jpg_->get_subscription_count() > 0) {
      sensor_msgs::msg::CompressedImage m;
      m.header.stamp = stamp;
      m.header.frame_id = "tag_mapping_debug";
      // format string as image_transport's compressed plugin writes it, so rqt_image_view and
      // republish decode it without extra configuration
      m.format = "bgr8; jpeg compressed bgr8";
      cv::imencode(".jpg", img, m.data, {cv::IMWRITE_JPEG_QUALITY, viz_jpeg_});
      pub_jpg_->publish(m);
    }
    if (pub_img_->get_subscription_count() > 0) {
      sensor_msgs::msg::Image m;
      m.header.stamp = stamp;
      m.header.frame_id = "tag_mapping_debug";
      m.height = static_cast<uint32_t>(img.rows);
      m.width = static_cast<uint32_t>(img.cols);
      m.encoding = "bgr8";
      m.is_bigendian = 0;
      // img comes from vconcat, so it is continuous and step = cols * 3 bytes holds
      m.step = static_cast<uint32_t>(img.cols * 3);
      m.data.assign(img.data, img.data + img.total() * 3);
      pub_img_->publish(m);
    }
    if (!viz_dir_.empty()) cv::imwrite(viz_dir_ + "/tag_mapping_debug.png", img);
    // waitKey(1) pumps the HighGUI event loop; without it the window never repaints
    if (viz_window_) {
      cv::imshow("qdrone2_tag_mapping", img);
      cv::waitKey(1);
    }
  }

  // 2 s status timer: per-camera keyframes and frame rate (counters are reset here, hence / 2),
  // tag view counts, published on ~/status and logged. Also starts a requested solve in
  // worker_ when none is running (busy_), so a solve never blocks the executor.
  void tick() {
    std::ostringstream ss;
    for (auto& c : cams_) {
      const int f = c->frames.exchange(0), b = c->blurred.exchange(0);
      c->fps_shown = f / 2;
      ss << c->cfg.name << ": " << c->keyframes.load() << " keyframes";
      if (rig_.enabled && c->rig_keyframes.load()) ss << " (" << c->rig_keyframes.load() << " from rig)";
      ss << " (" << f / 2 << " fps";
      if (b) ss << ", " << b << " blurred";
      {
        std::lock_guard<std::mutex> lk(c->ctl_mtx);
        if (c->controls != "exposure default, gain default") ss << ", " << c->controls;
      }
      ss << ")  ";
    }
    {
      std::lock_guard<std::mutex> lk(kf_mtx_);
      int ready = 0;
      for (const auto& kv : views_)
        if (kv.second >= opt_.min_tag_observations) ++ready;
      ss << "| tags seen " << views_.size() << ", with " << opt_.min_tag_observations << "+ views: " << ready;
      if (anchor_id_ >= 0) ss << ", anchor " << anchor_id_ << ": " << (views_.count(anchor_id_) ? views_[anchor_id_] : 0) << " views";
    }
    if (busy_) ss << " | solving ...";
    std_msgs::msg::String m;
    m.data = ss.str();
    pub_status_->publish(m);
    RCLCPP_INFO(get_logger(), "%s", m.data.c_str());
    // Only tick() starts solves and it runs on the single-threaded executor, so the
    // check-then-set of busy_ is not racy. A `solve true` that arrives during a solve stays
    // pending in solve_request_ and starts on the first tick after it finishes. The join only
    // reaps the previous, already finished worker (busy_ is false), so it does not block.
    if (solve_request_ && !busy_) {
      solve_request_ = false;
      busy_ = true;
      if (worker_.joinable()) worker_.join();
      worker_ = std::thread([this] {
        try {
          solve();
        } catch (const std::exception& e) {
          RCLCPP_ERROR(get_logger(), "mapping failed: %s", e.what());
        }
        busy_ = false;
      });
    }
  }

  // Worker thread: runs the bundle adjustment on a copy of the keyframes (camera threads keep
  // adding meanwhile), logs the result per camera and per tag, optionally aligns the map to
  // tag_map_file (frame:=map), sets the room box and writes map_output.
  void solve() {
    std::vector<qd2v::MapKeyframe> kfs;
    {
      std::lock_guard<std::mutex> lk(kf_mtx_);
      kfs = kfs_;
    }
    std::set<int> seen;
    for (const auto& k : kfs)
      for (const auto& d : k.dets) seen.insert(d.id);
    std::map<int, double> sizes;
    for (int id : seen)
      if (size_of(id) > 0) sizes[id] = size_of(id);
    // Anchors (gauge): anchor.id with anchor.position / anchor.rpy_deg when given (or when the
    // tag is not in tag_map_file), else its pose from tag_map_file; plus all `fixed: true` tags.
    // Anchors that were never seen are dropped with a warning.
    std::map<int, qd2v::Pose> anchors;
    if (anchor_id_ >= 0) {
      qd2v::Pose P;
      const qd2v::TagEntry* e = ref_map_.find(anchor_id_);
      if (anchor_pos_.size() == 3 || !e) {
        // T_world_anchor = [R | p] with R = Rz(yaw) * Ry(pitch) * Rx(roll) (ZYX, rot_zyx in
        // qd2_vision.hpp); maps anchor tag frame coordinates to world: p_w = R * p_tag + p.
        const cv::Vec3d p = anchor_pos_.size() == 3 ? cv::Vec3d(anchor_pos_[0], anchor_pos_[1], anchor_pos_[2]) : cv::Vec3d(0, 0, 0);
        const cv::Vec3d r = anchor_rpy_.size() == 3 ? cv::Vec3d(anchor_rpy_[0], anchor_rpy_[1], anchor_rpy_[2]) * (M_PI / 180)
                                                    : cv::Vec3d(0, 0, 0);
        P = qd2v::Pose::from_xyz_rpy(p, r);
      } else {
        P = e->T_world_tag;
      }
      anchors[anchor_id_] = P;
    }
    for (int id : fixed_ids_)
      if (const qd2v::TagEntry* e = ref_map_.find(id)) anchors[id] = e->T_world_tag;
    for (auto it = anchors.begin(); it != anchors.end();) {
      if (!sizes.count(it->first)) {
        RCLCPP_WARN(get_logger(), "anchor tag %d was not seen", it->first);
        it = anchors.erase(it);
      } else {
        ++it;
      }
    }
    std::vector<qd2v::CameraModel> models;
    for (auto& c : cams_) models.push_back(c->model);
    // older logs have no group ids: optionally reconstruct them from the stamps
    if (rig_.enabled && rig_by_time_) qd2v::assign_rig_groups(kfs, rig_);
    RCLCPP_INFO(get_logger(), "bundle adjustment: %zu keyframes, %zu tags seen, %zu anchor(s)%s ...", kfs.size(), sizes.size(),
                anchors.size(), rig_.enabled ? ", camera rig on" : "");
    const auto t0 = std::chrono::steady_clock::now();
    // The whole estimation lives in build_tag_map (qd2_tag_mapping.hpp): per-view PnP
    // initialization, chaining poses through shared tags from the anchors outwards, then
    // Levenberg-Marquardt on the reprojection error with a Huber loss (huber_px), one outlier
    // pass (outlier_px) and a covariance estimate for position_std. This node only gathers the
    // inputs and reports. It runs without any lock held, so capture and debug image continue.
    auto r = qd2v::build_tag_map(models, kfs, sizes, anchors, opt_, rig_);
    {
      std::lock_guard<std::mutex> lk(stats_mtx_);
      last_solve_.clear();
      for (const auto& t : r.tags) last_solve_[t.id] = t;
    }
    const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (!r.ok) {
      RCLCPP_ERROR(get_logger(), "mapping failed: %s", r.message.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "solved in %.1f s: %zu tags, %d of %d keyframes, %d tag views (%d outliers dropped, "
                              "%d more with their tag left below min_tag_observations), %d iterations, "
                              "reprojection RMS %.3f px",
                dt, r.map.tags.size(), r.keyframes_used, r.keyframes_total, r.observations, r.outliers,
                r.dropped_low_views, r.iterations, r.rms_px);
    if (rig_.enabled)
      RCLCPP_INFO(get_logger(), "  %d poses solved, %d of them shared by 2+ cameras (rig)%s", r.pose_nodes, r.rig_nodes,
                  r.rig_nodes == 0 ? ": no rig frames; hold the drone still so several cameras see tags at once" : "");
    for (size_t c = 0; c < cams_.size(); ++c)
      RCLCPP_INFO(get_logger(), "  %-12s %4d keyframes  RMS %.3f px", cams_[c]->cfg.name.c_str(), r.camera_keyframes[c],
                  r.camera_rms_px[c]);
    double worst = 0;
    int worst_id = -1;
    for (const auto& s : r.tags)
      if (s.position_std > worst) { worst = s.position_std; worst_id = s.id; }
    if (worst_id >= 0)
      RCLCPP_INFO(get_logger(), "  least certain tag: %d (1-sigma %.1f mm); tag RMS above 1 px usually means a bent or moved tag",
                  worst_id, 1000 * worst);
    for (const auto& s : r.tags)
      if (s.rms_px > 1.0)
        RCLCPP_WARN(get_logger(), "  tag %d: RMS %.2f px over %d views", s.id, s.rms_px, s.observations);
    if (!r.unmapped.empty()) {
      std::ostringstream u;
      for (int id : r.unmapped) u << " " << id;
      RCLCPP_WARN(get_logger(), "  not mapped (too few views, or never seen together with mapped tags%s):%s",
                  rig_.enabled ? " or with the rig" : "", u.str().c_str());
    }
    // ------------------------------------------------ output map
    qd2v::TagMap out = r.map;
    out.family = ref_map_.family;
    std::string frame_note = "world frame = anchor";
    if (frame_ == "map") {
      // align_map_to finds the rigid T_ref_map (rotation + translation, no scale) that best fits
      // the common tags' centres and corners in the least-squares sense, and applies it:
      //   T_ref_tag = T_ref_map * T_map_tag   for every tag of `out`.
      // The residual below is the mean centre distance after alignment, a direct measure of
      // how well the new map agrees with the reference.
      int common = 0;
      const qd2v::Pose T = qd2v::align_map_to(out, ref_map_, &common);
      double e = 0;
      int ne = 0;  // tags in both maps (the mean is over these, independent of align_map_to's count)
      for (const auto& kv : out.tags)
        if (const qd2v::TagEntry* ref = ref_map_.find(kv.first)) {
          e += cv::norm(kv.second.T_world_tag.t - ref->T_world_tag.t);
          ++ne;
        }
      RCLCPP_INFO(get_logger(), "  frame:=map: aligned on %d tags, mean distance to the reference poses %.1f mm "
                                "over %d tags; moved by %s",
                  common, ne ? 1000 * e / ne : 0.0, ne, qd2v::pose_to_yaml_inline(T).c_str());
      frame_note = "world frame = best fit to " + map_file_;
    }
    // Room bounds (for a localization plausibility check): from the `room` block of tag_map_file,
    // else a box around the tags with at least 1 m per horizontal side, floor at z <= 0 and top at
    // least 2.5 m.
    if (map_has_room_) {
      out.room = ref_map_.room;
    } else {
      cv::Vec3d lo(1e9, 1e9, 1e9), hi(-1e9, -1e9, -1e9);
      for (const auto& kv : out.tags)
        for (int k = 0; k < 3; ++k) {
          lo[k] = std::min(lo[k], kv.second.T_world_tag.t[k]);
          hi[k] = std::max(hi[k], kv.second.T_world_tag.t[k]);
        }
      // origin = min corner of the box (world frame, m), size = extents along world x, y, z.
      // Assumes world z is up (anchor on the floor); the top is 0.5 m above the highest tag.
      out.room.origin = {lo[0], lo[1], std::min(lo[2], 0.0)};
      out.room.size = {std::max(hi[0] - lo[0], 1.0), std::max(hi[1] - lo[1], 1.0), std::max(hi[2] + 0.5, 2.5) - out.room.origin[2]};
      RCLCPP_WARN(get_logger(), "  room set to the box around the tags (%.1f x %.1f x %.1f m): check `room` in %s",
                  out.room.size[0], out.room.size[1], out.room.size[2], map_out_.c_str());
    }
    std::ostringstream note;
    note << "tag map from qdrone2_tag_mapping (bundle adjustment, no mocap); " << frame_note << "\n"
         << r.keyframes_used << " keyframes, " << r.observations << " tag views, reprojection RMS " << r.rms_px << " px\n"
         << "observations = views used, position_std = 1-sigma position uncertainty (m, conservative)";
    if (!out.save_yaml(map_out_, note.str())) {
      RCLCPP_ERROR(get_logger(), "cannot write %s", map_out_.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "written %s", map_out_.c_str());
  }

  // configuration (set in the constructor, read-only afterwards)
  std::string cams_file_, map_file_, frame_, det_input_, det_output_, map_out_;
  double default_size_ = 0, keyframe_px_ = 30, min_interval_ = 0.25, max_blur_px_ = 8;
  int anchor_id_ = -1, max_keyframes_ = 1500;
  std::vector<double> anchor_pos_, anchor_rpy_;
  qd2v::MappingOptions opt_;
  qd2v::MappingRig rig_;
  double rig_motion_px_ = 3.0;
  bool rig_by_time_ = false;
  int next_group_ = 0;   // next rig group id (guarded by rig_mtx_)
  std::mutex rig_mtx_;   // guards Cam::recent of all cameras and next_group_
  qd2v::CameraControlParams cam_params_;
  std::vector<int64_t> cpu_cores_;
  int cpu_nice_ = 10;
  qd2v::TagMap ref_map_;          // tag_map_file (sizes, reference poses, room)
  bool map_has_room_ = false;     // tag_map_file has a `room` block
  std::set<int> fixed_ids_;       // tags marked `fixed: true` (extra anchors)
  std::vector<std::shared_ptr<Cam>> cams_;
  std::mutex kf_mtx_;             // guards kfs_, views_, det_log_
  std::vector<qd2v::MapKeyframe> kfs_;  // all keyframes collected (or read offline)
  std::map<int, int> views_;      // tag id -> number of keyframes that show it
  std::ofstream det_log_;
  std::thread worker_;            // offline solve or the current online solve
  // running_: camera threads keep going; solve_request_: set by the `solve` parameter;
  // busy_: a solve is running in worker_
  std::atomic<bool> running_{false}, solve_request_{false}, busy_{false};
  std::shared_ptr<void> param_cb_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::TimerBase::SharedPtr timer_, viz_timer_;
  // visualization
  bool viz_enabled_ = true, viz_window_ = false;
  double viz_rate_ = 2.0;
  int viz_tile_w_ = 480, viz_cols_ = 3, viz_jpeg_ = 80;
  std::string viz_dir_;
  qd2v::QualityLimits qlim_;
  std::mutex stats_mtx_;                              // guards tag_stats_ and last_solve_
  std::map<int, TagStat> tag_stats_;
  std::map<int, qd2v::MappingTagStats> last_solve_;   // per-tag result of the last solve (table)
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_img_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_jpg_;
};

int main(int argc, char** argv) {
  qd2v::install_crash_handler("qdrone2_tag_mapping");
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<TagMapping>());
  } catch (const std::exception& e) {
    fprintf(stderr, "qdrone2_tag_mapping: %s\n", e.what());
    fprintf(stderr,
            "usage (motors off, carry the drone through the room, then: ros2 param set /qdrone2_tag_mapping solve true):\n"
            "  ros2 run qdrone2_vision qdrone2_tag_mapping --ros-args -p cameras_file:=~/qdrone2_calibration/cameras.yaml \\\n"
            "      -p default_tag_size:=0.16 -p anchor.id:=0\n"
            "  (or -p tag_map_file:=<ids and sizes> instead of default_tag_size; do not set detections_input,\n"
            "   which solves a saved log offline and exits)\n");
    rc = 1;
  }
  if (rc == 0) fprintf(stderr, "qdrone2_tag_mapping: stopped (ROS shutdown or Ctrl-C)\n");
  if (rclcpp::ok()) rclcpp::shutdown();
  qd2v::mark_clean_exit();
  return rc;
}
