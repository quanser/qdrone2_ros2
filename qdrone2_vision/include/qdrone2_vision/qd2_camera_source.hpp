// =============================================================================
// qd2_camera_source.hpp
//
// Camera configuration (config/cameras.yaml) and frame capture for the vision
// nodes. Frames are read straight from the Quanser Media API, so no images go
// through ROS:
//   type csi        Video Capture, "video://localhost:<device>"
//                   QDrone 2: 0 downward (1 MP grayscale global shutter),
//                   1 left, 2 back, 3 right (8 MP RGB, wide angle), 4 Pi connector
//   type realsense  Video3D, device "<device>", stream color or infrared
//                   (infrared index 1 = left, 2 = right)
// Every frame is returned as an 8-bit grayscale image with its capture time:
// the system clock at the moment the frame was read minus the camera's
// `latency` (exposure + readout + buffering, measured or estimated).
//
// Image controls (cameras.yaml, per camera; also settable at run time):
//   exposure: 0.15     manual, fraction 0..1 of the camera's exposure range
//   exposure: auto     automatic exposure
//   gain: 0.3 | auto   same for the analog gain
//   (absent = whatever the driver does by default)
// csi: Quanser video capture properties (VIDEO_CAPTURE_PROPERTY_EXPOSURE / _GAIN,
// set at open and with video_capture_set_property); realsense: Video3D stream
// properties (VIDEO3D_PROPERTY_ENABLE_AUTO_EXPOSURE, _EXPOSURE, _GAIN). A driver
// that does not support a property ignores it or reports an error, which is
// returned as a warning; the camera keeps running.
// =============================================================================
#pragma once

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <random>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include "quanser/quanser_errors.h"
#include "quanser/quanser_messages.h"
#include "quanser/quanser_video.h"
#include "quanser/quanser_video3d.h"

#include "qdrone2_vision/qd2_vision.hpp"

namespace qd2v {

// One image control: unset (driver default), automatic, or manual with a value 0..1.
struct CameraControl {
  bool set = false;        // false: leave the driver default
  bool automatic = false;  // only meaningful when set
  double value = 0.0;      // manual value as a fraction 0..1 of the driver's range (when set && !automatic)
  // `value` is compared only for manual controls, so "auto" == "auto" whatever value is stored.
  bool operator==(const CameraControl& o) const {
    return set == o.set && automatic == o.automatic && (automatic || !set || value == o.value);
  }
  bool operator!=(const CameraControl& o) const { return !(*this == o); }
  // "default", "auto" or the manual value with 3 decimals (inverse of parse_camera_control).
  std::string str() const {
    if (!set) return "default";
    if (automatic) return "auto";
    char b[32];
    std::snprintf(b, sizeof(b), "%.3f", value);
    return b;
  }
};

// Parses "", "default", "auto" or a number 0..1. Returns false on bad text.
// Case and whitespace are ignored; "none" is a synonym of "default" and "automatic" of "auto".
// Numbers outside 0..1 are clamped rather than rejected. `c` is reset first, so it is "default"
// when false is returned.
inline bool parse_camera_control(const std::string& text, CameraControl& c) {
  std::string t;
  for (char ch : text)
    if (!std::isspace(static_cast<unsigned char>(ch))) t += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  c = CameraControl();
  if (t.empty() || t == "default" || t == "none") return true;
  if (t == "auto" || t == "automatic") { c.set = c.automatic = true; return true; }
  char* end = nullptr;
  const double v = std::strtod(t.c_str(), &end);
  if (end == t.c_str() || *end) return false;
  c.set = true;
  c.value = std::max(0.0, std::min(1.0, v));
  return true;
}

// The image controls of one camera.
struct CameraControls {
  CameraControl exposure, gain;
  bool operator==(const CameraControls& o) const { return exposure == o.exposure && gain == o.gain; }
  bool operator!=(const CameraControls& o) const { return !(*this == o); }
  std::string str() const { return "exposure " + exposure.str() + ", gain " + gain.str(); }
};

// Default manual exposure of the downward camera (CSI device 0) when cameras.yaml gives none,
// as a fraction of the driver's exposure range.
constexpr double kDownwardDefaultExposure = 0.15;
// After a CSI camera opens with a manual exposure, the exposure is sent again on every frame for
// this long (s), each time offset by a small random amount, then once more at the exact value.
// Some CSI drivers start at maximum exposure and ignore a set_property whose value equals the one
// they last received, so the opening value alone does not always take effect; a value that changes
// slightly on every call is always applied.
constexpr double kExposureSettleTime = 0.5;
// Size of the random offset (fraction of the exposure range): between kExposureJitterMin and
// kExposureJitterMax, either sign. 0.001 is 0.1 % of the range, far below a visible change.
constexpr double kExposureJitterMin = 0.0002, kExposureJitterMax = 0.001;

// One entry of the `cameras` list in cameras.yaml (defaults shown here apply to missing keys).
struct CameraConfig {
  std::string name;
  std::string type = "csi";      // csi | realsense
  int device = 0;                // csi: video device index (see the table above); realsense: device id
  std::string stream = "color";  // realsense: color | infrared
  int stream_index = 0;          // realsense infrared: 1 left, 2 right
  int width = 640, height = 480;
  double rate = 30.0;            // capture rate requested from the driver (Hz)
  double process_rate = 0.0;     // max frames per second to process (0 = every frame)
  double latency = 0.0;          // s subtracted from the read time
  // latency matters because the frame time stamp is used to look up the body pose (IMU / mocap
  // history) at the moment of exposure. A latency error dt while the drone moves at v m/s or turns
  // at w rad/s shifts the looked-up pose by about v*dt metres or w*dt radians.
  bool enabled = true;
  std::string lens = "pinhole";  // pinhole | fisheye (model used by the intrinsic calibration)
  std::string calibration;       // camera_info YAML (relative paths: relative to the cameras file)
  Pose T_body_camera;            // camera pose in the body (centroid) frame
  // T_body_camera = (R_bc, t_bc) maps a point from the camera optical frame (x right, y down,
  // z along the optical axis) to the body frame: p_body = R_bc * p_cam + t_bc. Its columns are the
  // camera axes expressed in body coordinates and t_bc is the optical centre in the body frame (m).
  bool has_extrinsics = false;   // T_body_camera given in the file
  CameraControls controls;       // exposure / gain
  DetectorOptions detector;      // global `detector` block, with optional per-camera overrides
  double pixel_sigma = 1.0;      // corner noise used for the covariance (px)
  // pixel_sigma is the assumed standard deviation of each detected corner coordinate (u and v
  // independently), i.e. a measurement covariance of pixel_sigma^2 * I per corner. A least-squares
  // covariance Cov = sigma^2 * (J^T J)^-1 therefore scales with pixel_sigma^2 (qd2_vision.hpp uses
  // max(pixel_sigma, observed RMS) so that a poor fit is not reported as precise).
};

// Resolve a path found in a config file: "~/..." expands to $HOME, absolute paths are kept, and
// relative paths are taken relative to the directory of `base_file` (so a cameras.yaml can refer to
// "calibration/x.yaml" next to it wherever it is installed).
inline std::string resolve_path(const std::string& base_file, const std::string& p) {
  if (p.size() >= 2 && p[0] == '~' && p[1] == '/') return expand_user(p);
  if (p.empty() || p[0] == '/') return p;
  const auto slash = base_file.find_last_of('/');
  return slash == std::string::npos ? p : base_file.substr(0, slash + 1) + p;
}

// Load cameras.yaml: an optional top-level `detector` block (defaults for every camera) and a
// `cameras` list of CameraConfig entries. `name` is required for each camera; every other key is
// optional. T_body_camera uses the pose_from_yaml format. `root` optionally receives the whole parsed
// document so callers can read their own extra keys. On any error (missing file, YAML syntax, bad
// value type, invalid exposure / gain text) the result is empty and *err holds the message; a file
// with no cameras also returns an empty list but leaves *err untouched.
inline std::vector<CameraConfig> load_cameras_yaml(const std::string& path, std::string* err = nullptr,
                                                   YAML::Node* root = nullptr) {
  std::vector<CameraConfig> out;
  try {
    YAML::Node y = load_yaml_file(path);
    if (root) *root = y;
    // Detector defaults shared by all cameras.
    DetectorOptions def;
    if (y["detector"]) {
      const auto d = y["detector"];
      if (d["quad_decimate"]) def.quad_decimate = d["quad_decimate"].as<double>();
      if (d["quad_sigma"]) def.quad_sigma = d["quad_sigma"].as<double>();
      if (d["threads"]) def.threads = d["threads"].as<int>();
      if (d["refine_edges"]) def.refine_edges = d["refine_edges"].as<bool>();
      if (d["decode_sharpening"]) def.decode_sharpening = d["decode_sharpening"].as<double>();
      if (d["max_hamming"]) def.max_hamming = d["max_hamming"].as<int>();
      if (d["min_decision_margin"]) def.min_decision_margin = d["min_decision_margin"].as<double>();
    }
    for (const auto& c : y["cameras"]) {
      CameraConfig cc;
      cc.detector = def;
      cc.name = c["name"].as<std::string>();
      if (c["type"]) cc.type = c["type"].as<std::string>();
      if (c["device"]) cc.device = c["device"].as<int>();
      if (c["stream"]) cc.stream = c["stream"].as<std::string>();
      if (c["stream_index"]) cc.stream_index = c["stream_index"].as<int>();
      if (c["width"]) cc.width = c["width"].as<int>();
      if (c["height"]) cc.height = c["height"].as<int>();
      if (c["rate"]) cc.rate = c["rate"].as<double>();
      if (c["process_rate"]) cc.process_rate = c["process_rate"].as<double>();
      if (c["latency"]) cc.latency = c["latency"].as<double>();
      if (c["enabled"]) cc.enabled = c["enabled"].as<bool>();
      if (c["lens"]) cc.lens = c["lens"].as<std::string>();
      if (c["calibration"]) cc.calibration = resolve_path(path, c["calibration"].as<std::string>());
      if (c["T_body_camera"]) { cc.T_body_camera = pose_from_yaml(c["T_body_camera"]); cc.has_extrinsics = true; }
      // exposure / gain are read as text so that both "auto" and numbers are accepted.
      for (const char* k : {"exposure", "gain"}) {
        if (!c[k]) continue;
        CameraControl ctl;
        if (!parse_camera_control(c[k].as<std::string>(), ctl))
          throw std::runtime_error("camera " + cc.name + ": " + k + " must be auto or a number 0..1");
        (std::string(k) == "exposure" ? cc.controls.exposure : cc.controls.gain) = ctl;
      }
      // Downward camera (CSI device 0): when cameras.yaml gives no exposure, use a manual 15 %.
      // Its driver otherwise starts at maximum exposure, which washes out the floor tags.
      if (!c["exposure"] && cc.type == "csi" && cc.device == 0) {
        cc.controls.exposure.set = true;
        cc.controls.exposure.automatic = false;
        cc.controls.exposure.value = kDownwardDefaultExposure;
      }
      if (c["pixel_sigma"]) cc.pixel_sigma = c["pixel_sigma"].as<double>();
      // Per-camera detector overrides. refine_edges and max_hamming are global only (not read here).
      if (c["detector"]) {
        const auto d = c["detector"];
        if (d["quad_decimate"]) cc.detector.quad_decimate = d["quad_decimate"].as<double>();
        if (d["quad_sigma"]) cc.detector.quad_sigma = d["quad_sigma"].as<double>();
        if (d["threads"]) cc.detector.threads = d["threads"].as<int>();
        if (d["decode_sharpening"]) cc.detector.decode_sharpening = d["decode_sharpening"].as<double>();
        if (d["min_decision_margin"]) cc.detector.min_decision_margin = d["min_decision_margin"].as<double>();
      }
      out.push_back(cc);
    }
  } catch (const std::exception& e) {
    if (err) *err = e.what();
    out.clear();
  }
  return out;
}

// ------------------------------------------------ crash diagnostics
// The Quanser camera libraries can end the process without an error message.
// install_crash_handler() reports the signal (or an unexpected exit()) together
// with the last camera operation, so the culprit is visible in the terminal.
// The state lives in function-local statics so this header-only code has one instance per program.
namespace crash_detail {
inline char* note_buf() { static char b[256] = "starting"; return b; }       // last operation (crash_note)
inline const char*& node_name() { static const char* n = "qdrone2"; return n; }
inline bool& clean_exit() { static bool c = false; return c; }               // set by mark_clean_exit()
// Fatal signal handler: prints the report with write(2) (unbuffered, usable in a signal handler;
// snprintf is not formally async-signal-safe but is acceptable for a last-gasp message), then
// restores the default action and re-raises the signal so the process still terminates with the
// original signal (exit status, core dump) as it would without the handler.
inline void on_signal(int sig) {
  const char* what = sig == SIGSEGV ? "segmentation fault" : sig == SIGABRT ? "abort" : sig == SIGBUS ? "bus error"
                     : sig == SIGFPE ? "arithmetic error" : sig == SIGILL ? "illegal instruction" : "signal";
  char msg[512];
  const int len = std::snprintf(msg, sizeof(msg), "\n%s: CRASHED (%s, signal %d) during: %s\n", node_name(), what, sig, note_buf());
  if (len > 0) { const ssize_t w = write(2, msg, static_cast<size_t>(len)); (void)w; }
  std::signal(sig, SIG_DFL);
  std::raise(sig);
}
// atexit handler: an exit() that the node did not announce with mark_clean_exit() is reported.
inline void on_exit() {
  if (clean_exit()) return;
  std::fprintf(stderr, "\n%s: the process was ended by a library call to exit() during: %s\n", node_name(), note_buf());
}
}  // namespace crash_detail

// Records the current operation for the crash report (last writer wins across threads).
// Not locked: a concurrent write can at worst garble the text, which is acceptable for a diagnostic.
inline void crash_note(const char* what, const std::string& camera) {
  std::snprintf(crash_detail::note_buf(), 256, "%s %s", what, camera.c_str());
}
// Call once at node start-up. `node` must stay valid for the life of the process (a string literal).
// Installs the handler for SIGSEGV, SIGABRT, SIGBUS, SIGFPE and SIGILL and the atexit report.
inline void install_crash_handler(const char* node) {
  crash_detail::node_name() = node;
  for (int s : {SIGSEGV, SIGABRT, SIGBUS, SIGFPE, SIGILL}) std::signal(s, crash_detail::on_signal);
  std::atexit(crash_detail::on_exit);
}
// Call just before a normal shutdown so the atexit handler stays silent.
inline void mark_clean_exit() { crash_detail::clean_exit() = true; }

// Opening / closing Quanser cameras is serialized: the drivers are not known to be
// safe when several cameras are opened at the same moment from different threads.
inline std::recursive_mutex& quanser_camera_mutex() {
  static std::recursive_mutex m;
  return m;
}

// CPU policy for a vision thread (call it from the thread): pin it to `cores`
// (empty = any core) and lower its priority with `nice_value` (0 = unchanged,
// 10 = the default for the vision nodes), so the vision cannot starve the flight
// stack. Returns "" or what could not be applied.
// cores are int64_t because they come straight from a ROS integer-array parameter; indices outside
// 0..CPU_SETSIZE-1 are ignored. On Linux nice is per thread, so setpriority() is called with the
// kernel thread id (gettid) rather than the process id, which affects only the calling thread.
// Positive nice values (lower priority) need no privileges; negative ones would.
// Both settings affect only the normal (SCHED_OTHER) scheduler: nice 10 gives the thread roughly a
// tenth of the CPU share of a nice 0 thread under contention, and real-time (SCHED_FIFO) threads of
// the flight stack always run first regardless. Pinning keeps the vision off the cores reserved for
// the controller and avoids cache migration between cores.
inline std::string apply_thread_policy(const std::vector<int64_t>& cores, int nice_value) {
  std::string err;
  if (!cores.empty()) {
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int64_t c : cores)
      if (c >= 0 && c < CPU_SETSIZE) CPU_SET(static_cast<int>(c), &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) err += "cannot pin to the cores; ";
  }
  if (nice_value != 0) {
    const pid_t tid = static_cast<pid_t>(syscall(SYS_gettid));
    if (setpriority(PRIO_PROCESS, static_cast<id_t>(tid), nice_value) != 0) err += "cannot set nice; ";
  }
  return err;
}

// Wall-clock time in s since the Unix epoch (same time base as ROS time when use_sim_time is off),
// used for frame time stamps.
inline double system_time_now() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// Readable text of a Quanser error code (codes are negative), with the numeric code appended.
inline std::string quanser_error_text(t_error e) {
  char buf[512];
  buf[0] = 0;
  msg_get_error_messageA(NULL, e, buf, sizeof(buf));
  return std::string(buf) + " (" + std::to_string(e) + ")";
}

// One camera opened through the Quanser Media API (CSI video capture or RealSense Video3D stream),
// delivering grayscale frames with time stamps. Threading: open(), grab() and close() are meant to be
// called from one capture thread; request_controls(), controls() and take_control_warning() may be
// called from any thread (they only touch the ctl_mtx_-protected state). Not copyable (owns driver
// handles); the destructor closes the camera.
class CameraSource {
 public:
  explicit CameraSource(const CameraConfig& c) : c_(c) {}
  ~CameraSource() { close(); }
  CameraSource(const CameraSource&) = delete;
  CameraSource& operator=(const CameraSource&) = delete;

  // Open and start the camera described by the config (closing it first if already open). Returns
  // false with *err set on failure; any partly opened handles are closed again. A failure to apply
  // the exposure / gain controls is not fatal: it is stored for take_control_warning().
  bool open(std::string* err) {
    close();
    std::lock_guard<std::recursive_mutex> lk(quanser_camera_mutex());
    crash_note("opening camera", c_.name);
    t_error r;
    if (c_.type == "csi") {
      // The driver delivers 8-bit row-major grayscale directly (the RGB sensors are converted by the
      // driver), so the frame buffer is width * height bytes.
      const std::string uri = "video://localhost:" + std::to_string(c_.device);
      buf_.assign(static_cast<size_t>(c_.width) * c_.height, 0);
      std::vector<t_video_capture_attribute> attrs = csi_attributes(c_.controls);
      r = video_capture_open(uri.c_str(), c_.rate, c_.width, c_.height, IMAGE_FORMAT_ROW_MAJOR_GRAYSCALE,
                             IMAGE_DATA_TYPE_UINT8, &cap_, attrs.empty() ? NULL : attrs.data(),
                             static_cast<t_uint>(attrs.size()));
      if (r < 0) { if (err) *err = "video_capture_open(" + uri + "): " + quanser_error_text(r); return false; }
      cap_open_ = true;
      crash_note("starting camera", c_.name);
      r = video_capture_start(cap_);
      if (r < 0) { if (err) *err = "video_capture_start: " + quanser_error_text(r); close(); return false; }
      applied_ = c_.controls;
      if (!attrs.empty()) {  // again after start: some drivers only take the controls on a running stream
        r = video_capture_set_property(cap_, attrs.data(), static_cast<t_uint>(attrs.size()));
        if (r < 0) control_warning_ = "video_capture_set_property(" + c_.controls.str() + "): " + quanser_error_text(r);
      }
      // A manual exposure is re-sent during the first kExposureSettleTime s (see settle_exposure()).
      const CameraControl& ex = c_.controls.exposure;
      settle_until_ = ex.set && !ex.automatic ? system_time_now() + kExposureSettleTime : 0.0;
      crash_note("reading frames (last opened camera:", c_.name + ")");
      return true;
    }
    if (c_.type == "realsense") {
      // Infrared streams are already 8-bit grayscale; the color stream is opened as interleaved BGR
      // (3 bytes per pixel) and converted to gray in grab(). Infrared index 0 is not valid, so it is
      // raised to 1 (left imager). Controls are set after the stream is opened and before streaming.
      const std::string dev = std::to_string(c_.device);
      r = video3d_open(dev.c_str(), &v3d_);
      if (r < 0) { if (err) *err = "video3d_open(" + dev + "): " + quanser_error_text(r); return false; }
      v3d_open_ = true;
      const bool ir = c_.stream == "infrared";
      color_ = !ir;
      buf_.assign(static_cast<size_t>(c_.width) * c_.height * (ir ? 1 : 3), 0);
      r = video3d_stream_open(v3d_, ir ? VIDEO3D_STREAM_INFRARED : VIDEO3D_STREAM_COLOR,
                              static_cast<t_uint>(ir ? std::max(1, c_.stream_index) : c_.stream_index), c_.rate,
                              c_.width, c_.height,
                              ir ? IMAGE_FORMAT_ROW_MAJOR_GRAYSCALE : IMAGE_FORMAT_ROW_MAJOR_INTERLEAVED_BGR,
                              IMAGE_DATA_TYPE_UINT8, &stream_);
      if (r < 0) { if (err) *err = "video3d_stream_open: " + quanser_error_text(r); close(); return false; }
      stream_open_ = true;
      applied_ = c_.controls;
      set_realsense_controls(c_.controls);
      r = video3d_start_streaming(v3d_);
      if (r < 0) { if (err) *err = "video3d_start_streaming: " + quanser_error_text(r); close(); return false; }
      streaming_ = true;
      crash_note("reading frames (last opened camera:", c_.name + ")");
      return true;
    }
    if (err) *err = "unknown camera type '" + c_.type + "' (csi | realsense)";
    return false;
  }

  // Requests new image controls; applied by the thread that reads the frames (next grab).
  // This keeps all driver calls on the capture thread. Only the latest request is kept.
  void request_controls(const CameraControls& c) {
    std::lock_guard<std::mutex> lk(ctl_mtx_);
    pending_ = c;
    have_pending_ = true;
  }
  // Controls in effect, and the last warning from the driver (empty = none). Thread safe.
  CameraControls controls() const { std::lock_guard<std::mutex> lk(ctl_mtx_); return applied_; }
  // Returns the pending warning and clears it, so each warning is reported once.
  std::string take_control_warning() {
    std::lock_guard<std::mutex> lk(ctl_mtx_);
    std::string w;
    w.swap(control_warning_);
    return w;
  }

  // Waits up to timeout_s for a new frame. gray: CV_8UC1 (owned copy). stamp: capture time (s, system clock).
  // min_period: do not return frames closer than this (s, e.g. 1 / process_rate): the
  // frames in between are not read at all, which saves the copy and the CPU.
  // Returns false with *err = "timeout" if no new frame arrived in time, "camera not open", or the
  // driver error text. Pending control changes (request_controls) are applied first.
  // Time stamp: stamp = time the read returned - latency, an estimate of when the image was exposed,
  // used to match the image with the IMU / mocap history; the 1 ms polling adds up to 1 ms of jitter.
  bool grab(cv::Mat& gray, double& stamp, double timeout_s, std::string* err, double min_period = 0.0) {
    apply_pending_controls();
    settle_exposure();
    const double t_end = system_time_now() + timeout_s;
    // The driver is polled (no blocking read), and some drivers copy the previous frame
    // again on every poll: sleep through most of the frame period after a frame, then
    // poll every 1 ms. Polling continuously costs a full frame copy per poll per camera.
    // Wake-up: 75 % of a frame period after the last frame, or, when throttled, a quarter period
    // before min_period has elapsed, so the next frame after min_period is not missed. The sleep is
    // skipped if it would run past the timeout.
    // Example: rate 30 Hz (33.3 ms period), min_period 0.1 s (process_rate 10 Hz):
    // wake = last + max(25 ms, 100 - 8.3 ms) = last + 91.7 ms, then 1 ms polling until the next frame.
    if (last_frame_t_ > 0 && c_.rate > 0) {
      const double wake = last_frame_t_ + std::max(0.75 / c_.rate, min_period - 0.25 / c_.rate);
      const double now = system_time_now();
      if (wake > now && wake < t_end)
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(1e6 * (wake - now))));
    }
    while (system_time_now() < t_end) {
      t_error r;
      if (cap_open_) {
        r = video_capture_read(cap_, buf_.data());
        // the driver returned the previous frame again; but an identical image that is still coming
        // long after a new frame was due is a static scene (black or saturated, no sensor noise),
        // so it is accepted then instead of polling until the timeout
        if (r >= 0 && same_as_last()) {
          const double due = c_.rate > 0 ? std::max(3.0 / c_.rate, min_period + 2.0 / c_.rate) : 0.5;
          if (last_frame_t_ <= 0 || system_time_now() - last_frame_t_ < due) r = -QERR_WOULD_BLOCK;
        }
        if (r >= 0) {
          // The driver gives no hardware time stamp here, so the exposure time is estimated as
          // t_exposure = t_read - latency (system clock, s). The polling delay (up to 1 ms) and any
          // variation of the true latency are not modelled.
          last_frame_t_ = system_time_now();
          stamp = last_frame_t_ - c_.latency;
          gray = cv::Mat(c_.height, c_.width, CV_8UC1, buf_.data()).clone();  // own copy: buf_ is reused
          return true;
        }
      } else if (streaming_) {
        // RealSense: get_frame reports QERR_WOULD_BLOCK while no new frame is available (no duplicate
        // check is done for this driver). The frame must be released after copying its data.
        t_video3d_frame frame;
        r = video3d_stream_get_frame(stream_, &frame);
        if (r >= 0) {
          last_frame_t_ = system_time_now();
          stamp = last_frame_t_ - c_.latency;
          r = video3d_frame_get_data(frame, buf_.data());
          video3d_frame_release(frame);
          if (r < 0) { if (err) *err = "video3d_frame_get_data: " + quanser_error_text(r); return false; }
          // BGR -> gray uses OpenCV's luma weights Y = 0.299 R + 0.587 G + 0.114 B. cvtColor allocates
          // a new output Mat, so no clone is needed in that branch.
          if (color_) cv::cvtColor(cv::Mat(c_.height, c_.width, CV_8UC3, buf_.data()), gray, cv::COLOR_BGR2GRAY);
          else gray = cv::Mat(c_.height, c_.width, CV_8UC1, buf_.data()).clone();
          return true;
        }
      } else {
        if (err) *err = "camera not open";
        return false;
      }
      // "Would block" means no new frame yet: poll again in 1 ms. Any other error is fatal for this call.
      if (r != -QERR_WOULD_BLOCK) { if (err) *err = "read: " + quanser_error_text(r); return false; }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (err) *err = "timeout";
    return false;
  }

  // Stop and release whatever is open, in reverse order of opening. Safe to call repeatedly. The
  // mutex is recursive because open() calls close() on its error paths while holding it.
  void close() {
    std::lock_guard<std::recursive_mutex> lk(quanser_camera_mutex());
    if (cap_open_ || v3d_open_) crash_note("closing camera", c_.name);
    if (cap_open_) {
      video_capture_stop(cap_);
      video_capture_close(cap_);
      cap_open_ = false;
    }
    if (streaming_) { video3d_stop_streaming(v3d_); streaming_ = false; }
    if (stream_open_) { video3d_stream_close(stream_); stream_open_ = false; }
    if (v3d_open_) { video3d_close(v3d_); v3d_open_ = false; }
  }

  const CameraConfig& config() const { return c_; }

 private:
  // Video capture attributes for the set controls (unset controls are omitted). Automatic mode is
  // requested with manual = false; the value 0.5 is then only a placeholder for the driver.
  static std::vector<t_video_capture_attribute> csi_attributes(const CameraControls& c) {
    std::vector<t_video_capture_attribute> v;
    auto add = [&](t_video_capture_property_code code, const CameraControl& ctl) {
      if (!ctl.set) return;
      t_video_capture_attribute a;
      std::memset(&a, 0, sizeof(a));
      a.property_code = code;
      a.value = ctl.automatic ? 0.5 : ctl.value;
      a.manual = ctl.automatic ? false : true;
      a.is_enumeration = false;
      v.push_back(a);
    };
    add(VIDEO_CAPTURE_PROPERTY_EXPOSURE, c.exposure);
    add(VIDEO_CAPTURE_PROPERTY_GAIN, c.gain);
    return v;
  }

  // Apply controls to the open RealSense stream; a driver error becomes the control warning.
  void set_realsense_controls(const CameraControls& c) {
    std::vector<t_video3d_property> props;
    std::vector<t_double> vals;
    if (c.exposure.set) {
      props.push_back(VIDEO3D_PROPERTY_ENABLE_AUTO_EXPOSURE);
      vals.push_back(c.exposure.automatic ? 1.0 : 0.0);
      if (!c.exposure.automatic) { props.push_back(VIDEO3D_PROPERTY_EXPOSURE); vals.push_back(c.exposure.value); }
    }
    // the RealSense has no separate auto gain: auto exposure controls both
    // (so "gain: auto" on its own sends nothing, and a manual gain typically only takes effect with manual exposure)
    if (c.gain.set && !c.gain.automatic) { props.push_back(VIDEO3D_PROPERTY_GAIN); vals.push_back(c.gain.value); }
    if (props.empty()) return;
    const t_error r = video3d_stream_set_properties(stream_, props.data(), props.size(), vals.data());
    if (r < 0) {
      std::lock_guard<std::mutex> lk(ctl_mtx_);
      control_warning_ = "video3d_stream_set_properties(" + c.str() + "): " + quanser_error_text(r);
    }
  }

  // Called from grab() on the capture thread: take the latest request (if any and if different from
  // the controls in effect) and send it to the driver. The driver call is made outside the lock so
  // other threads are not blocked by it. The controls are recorded as applied even if the driver
  // reported an error (the error is available from take_control_warning()).
  void apply_pending_controls() {
    CameraControls c;
    {
      std::lock_guard<std::mutex> lk(ctl_mtx_);
      if (!have_pending_) return;
      have_pending_ = false;
      c = pending_;
      if (c == applied_) return;
    }
    if (cap_open_) {
      // "default" cannot be restored on a running camera: unset controls are left as they are
      std::vector<t_video_capture_attribute> attrs = csi_attributes(c);
      if (!attrs.empty()) {
        const t_error r = video_capture_set_property(cap_, attrs.data(), static_cast<t_uint>(attrs.size()));
        if (r < 0) {
          std::lock_guard<std::mutex> lk(ctl_mtx_);
          control_warning_ = "video_capture_set_property(" + c.str() + "): " + quanser_error_text(r);
        }
      }
    } else if (stream_open_) {
      set_realsense_controls(c);
    }
    c_.controls = c;  // also used when the camera is opened again
    std::lock_guard<std::mutex> lk(ctl_mtx_);
    applied_ = c;
  }

  // Called from grab() on the capture thread. While settling (settle_until_ > 0, CSI only), sends
  // exposure = value + d with a random |d| in [kExposureJitterMin, kExposureJitterMax], clamped to
  // 0..1, so that every call differs from the previous one; once kExposureSettleTime has passed it
  // sends the exact value one last time and stops. A run-time change to auto or default exposure
  // stops the settling (the manual value no longer applies). Gain is not touched. A driver error is
  // stored for take_control_warning() and ends the settling.
  void settle_exposure() {
    if (settle_until_ <= 0) return;
    const CameraControl ex = c_.controls.exposure;  // current wanted exposure (apply_pending_controls updates it)
    if (!cap_open_ || !ex.set || ex.automatic) { settle_until_ = 0; return; }
    double v = ex.value;
    if (system_time_now() < settle_until_) {
      std::uniform_real_distribution<double> mag(kExposureJitterMin, kExposureJitterMax);
      const double d = mag(rng_) * (std::bernoulli_distribution(0.5)(rng_) ? 1.0 : -1.0);
      // at the ends of the range flip the sign so the clamped value still differs from the target
      v = (v + d > 1.0 || v + d < 0.0) ? v - d : v + d;
      v = std::min(1.0, std::max(0.0, v));
    } else {
      settle_until_ = 0;  // last call: the exact value
    }
    CameraControls only;
    only.exposure = ex;
    only.exposure.value = v;
    std::vector<t_video_capture_attribute> attrs = csi_attributes(only);
    const t_error r = video_capture_set_property(cap_, attrs.data(), static_cast<t_uint>(attrs.size()));
    if (r < 0) {
      settle_until_ = 0;
      std::lock_guard<std::mutex> lk(ctl_mtx_);
      control_warning_ = "exposure settling, video_capture_set_property(" + only.exposure.str() + "): " + quanser_error_text(r);
    }
  }

  // Some drivers return the last frame again instead of "would block": compare 256
  // sampled pixels with the previous frame (sensor noise makes real frames differ).
  // The 256 samples are spread over the buffer with Knuth's multiplicative stride (2654435761) and
  // combined with a 64-bit FNV-1a hash, so the check costs 256 reads instead of a full frame compare.
  // Updates the stored hash on every call.
  // Sample index i -> (i * 2654435761) mod n: 2654435761 is close to 2^32 / golden ratio, so the 256
  // indices are spread roughly uniformly over the image rather than clustered in one row.
  // FNV-1a per byte: h = (h XOR byte) * 1099511628211, starting from the offset basis 1469598103934665603.
  // A real frame whose 256 sampled pixels are all unchanged (for example a fully black or saturated
  // image with no noise) also looks like a duplicate; grab() accepts it once a new frame is overdue.
  bool same_as_last() {
    const size_t n = buf_.size();
    if (n < 256) return false;
    uint64_t h = 1469598103934665603ULL;
    for (size_t i = 0; i < 256; ++i) {
      h ^= buf_[(i * 2654435761ULL) % n];
      h *= 1099511628211ULL;
    }
    const bool same = have_hash_ && h == last_hash_;
    last_hash_ = h;
    have_hash_ = true;
    return same;
  }

  // c_, buf_, the driver handles and the *_open_ flags are touched only by the capture thread (and
  // under quanser_camera_mutex() in open / close), so they need no lock of their own.
  CameraConfig c_;
  mutable std::mutex ctl_mtx_;         // protects pending_, applied_, have_pending_, control_warning_
  CameraControls pending_, applied_;
  bool have_pending_ = false;
  std::string control_warning_;
  std::vector<uint8_t> buf_;            // driver frame buffer, reused for every read
  double last_frame_t_ = 0;             // system time of the last returned frame (0 = none yet)
  uint64_t last_hash_ = 0;
  bool have_hash_ = false;
  double settle_until_ = 0;             // exposure settling ends at this system time (0 = not settling)
  std::mt19937 rng_{std::random_device{}()};  // random offsets of the exposure settling
  t_video_capture cap_{};
  t_video3d v3d_{};
  t_video3d_stream stream_{};
  bool cap_open_ = false, v3d_open_ = false, stream_open_ = false, streaming_ = false, color_ = false;
};

}  // namespace qd2v
