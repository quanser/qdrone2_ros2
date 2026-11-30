// =============================================================================
// qd2_camera_params.hpp
//
// Run-time image controls for the vision nodes: one string parameter per camera
// and control, defaulting to the value in cameras.yaml.
//
//   camera.<name>.exposure   "" (driver default) | auto | 0..1
//   camera.<name>.gain       "" (driver default) | auto | 0..1
//
//   ros2 param set /qdrone2_tag_mapping camera.downward.exposure 0.1
//   ros2 run ... --ros-args -p camera.downward.exposure:=0.1
//
// The camera threads pick up a change with take() and pass it to
// CameraSource::request_controls(), so the Quanser API is only called from the
// thread that reads that camera.
// =============================================================================
#pragma once

#include <map>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "qdrone2_vision/qd2_camera_source.hpp"

namespace qd2v {

// Bridge between the ROS parameter interface (executor thread) and the camera threads. For every
// camera it keeps the wanted controls and a "dirty" flag; the parameter callback writes them, each
// camera thread polls take() for its own camera. All shared state is protected by mtx_.
// Data flow of one change:
//   ros2 param set -> on_set() (executor thread, stores wanted_, sets dirty_)
//   -> take() (camera thread, clears dirty_) -> CameraSource::request_controls()
//   -> CameraSource::grab() -> apply_pending_controls() -> Quanser driver call.
// The executor thread never calls the driver, so a slow or hanging driver call cannot block ROS.
class CameraControlParams {
 public:
  // Declares the parameters of the given cameras. Values given on the command line
  // override cameras.yaml and are applied when the cameras open: the camera thread calls take()
  // before opening its camera and opens it with the returned controls.
  // A camera starts clean (not dirty) with the cameras.yaml controls; it is marked dirty only when a
  // command-line / launch override parses to a different value, so take() then returns the override.
  // An override of another type (for example a bool) or one that does not parse is normally
  // rejected by on_set(), which the node's parameter callback runs during the declaration, so the
  // node stops with that message; where the callback does not run, it is reported with a warning
  // and ignored (the cameras.yaml value stays).
  void declare(rclcpp::Node& node, const std::vector<CameraConfig>& cams) {
    for (const auto& c : cams) {
      wanted_[c.name] = c.controls;
      dirty_[c.name] = false;
      declare_one(node, c.name, "exposure", c.controls.exposure);
      declare_one(node, c.name, "gain", c.controls.gain);
    }
  }

  // Call from the node's parameter callback for every parameter. Returns true when
  // the parameter is one of these; ok / reason say whether the value is valid.
  // Numbers are accepted as string, double or integer parameters (`ros2 param set ... 0.1` arrives as
  // a double, `... 1` as an integer); they are converted to text and parsed like cameras.yaml values.
  // A valid value is stored and the camera marked dirty; the caller should reject the parameter
  // change when ok is false. The camera name is not checked against the declared cameras.
  // Going back from a set control to "" (driver default) is rejected once the camera thread has
  // started (first take()): the driver default cannot be restored on an open camera (use auto, or
  // restart the node). Before that (overrides seen while the parameters are declared) it is allowed,
  // since the camera then opens without setting that control.
  bool on_set(const rclcpp::Parameter& p, bool& ok, std::string& reason) {
    std::string cam, what;
    if (!split(p.get_name(), cam, what)) return false;
    ok = false;
    std::string text;
    // std::to_string(double) prints 6 decimals ("0.100000"), ample resolution for a 0..1 control.
    // The parameters are declared as strings (so "auto" fits); converting numbers to text here lets a
    // plain `ros2 param set ... 0.1` work without quoting.
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING) text = p.as_string();
    else if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) text = std::to_string(p.as_double());
    else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) text = std::to_string(p.as_int());
    else { reason = p.get_name() + ": use \"\", auto, or a number 0..1"; return true; }
    CameraControl c;
    if (!parse_camera_control(text, c)) {
      reason = p.get_name() + ": \"" + text + "\" is not auto or a number 0..1";
      return true;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    auto& w = wanted_[cam];
    CameraControl& slot = what == "exposure" ? w.exposure : w.gain;
    if (!c.set && slot.set && started_.count(cam)) {
      reason = p.get_name() + ": the driver default cannot be restored on a running camera; use auto, "
               "a number 0..1, or restart the node";
      return true;
    }
    slot = c;
    dirty_[cam] = true;
    ok = true;
    return true;
  }

  // Camera thread: new controls for this camera since the last call?
  // If so, copies the complete wanted controls (exposure and gain) to `out`, clears the flag and
  // returns true. Several changes between two calls collapse into one.
  bool take(const std::string& cam, CameraControls& out) {
    std::lock_guard<std::mutex> lk(mtx_);
    started_.insert(cam);
    auto it = dirty_.find(cam);
    if (it == dirty_.end() || !it->second) return false;
    it->second = false;
    out = wanted_[cam];
    return true;
  }

 private:
  // Declare camera.<cam>.<what> with the cameras.yaml value as a string default ("" when unset). The
  // value returned by declare_parameter includes any override from the command line or a parameter
  // file (which may have been typed as a number); if it parses and differs from cameras.yaml it
  // becomes the wanted value. An override of another type or one that does not parse is reported
  // and ignored (cameras.yaml value kept).
  void declare_one(rclcpp::Node& node, const std::string& cam, const char* what, const CameraControl& def) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = std::string("Camera ") + what + ": \"\" = driver default, auto, or 0..1 (cameras.yaml: " + def.str() +
                    "). Settable at run time.";
    const std::string name = "camera." + cam + "." + what;
    const std::string def_text = def.set ? def.str() : std::string("");
    const rclcpp::ParameterValue v = node.declare_parameter(name, rclcpp::ParameterValue(def_text), d);
    std::string text;
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING) text = v.get<std::string>();
    else if (v.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) text = std::to_string(v.get<double>());
    else if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) text = std::to_string(v.get<int64_t>());
    else {
      RCLCPP_WARN(node.get_logger(), "%s: use \"\", auto, or a number 0..1; override ignored, using cameras.yaml (%s)",
                  name.c_str(), def.str().c_str());
      return;
    }
    {
      CameraControl c;
      if (!parse_camera_control(text, c)) {
        RCLCPP_WARN(node.get_logger(), "%s: \"%s\" is not auto or a number 0..1; override ignored, using cameras.yaml (%s)",
                    name.c_str(), text.c_str(), def.str().c_str());
      } else if (c != def) {
        std::lock_guard<std::mutex> lk(mtx_);
        auto& w = wanted_[cam];
        (std::string(what) == "exposure" ? w.exposure : w.gain) = c;
        dirty_[cam] = true;
      }
    }
  }

  // "camera.<cam>.<what>" -> cam, what. The last dot separates the control, so camera names may
  // themselves contain dots. Returns false for any other parameter name or control.
  static bool split(const std::string& n, std::string& cam, std::string& what) {
    if (n.compare(0, 7, "camera.") != 0) return false;
    const auto dot = n.find_last_of('.');
    if (dot == std::string::npos || dot <= 7) return false;
    cam = n.substr(7, dot - 7);
    what = n.substr(dot + 1);
    return what == "exposure" || what == "gain";
  }

  std::mutex mtx_;
  std::map<std::string, CameraControls> wanted_;  // per camera name: latest requested controls
  std::map<std::string, bool> dirty_;             // per camera name: changed since the last take()
  std::set<std::string> started_;                 // cameras whose thread has called take() (camera opening or open)
};

}  // namespace qd2v
