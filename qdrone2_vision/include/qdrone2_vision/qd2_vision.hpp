// =============================================================================
// qd2_vision.hpp
//
// ROS-independent vision core for the QDrone 2 AprilTag mapping example, and the
// building blocks for a tag based localization on the resulting map:
//
//   Pose            rigid transform T (R, t) with composition, inverse, RPY,
//                   quaternions and rotation averaging
//   CameraModel     pinhole (plumb_bob / rational) or fisheye (equidistant)
//                   intrinsics in the ROS camera_info YAML format
//   TagMap          AprilTag 36h11 world map (id, size, pose) + room size
//   TagDetector     AprilRobotics apriltag detector wrapper
//   AprilGrid       calibration target (Kalibr-style grid of 36h11 tags), printed by qdrone2_tag_print
//   solve_camera_pose   multi-tag PnP of one camera frame against the map,
//                       with outlier rejection and a 6x6 covariance
//   camera_to_body      camera pose and covariance moved to the drone centroid
//   solve_target_pose   pose of one planar target (single tag or board) in a camera
//
// Conventions
//   Tag frame:   origin at the tag centre, x to the right and y up as seen
//                when looking at the printed tag, z out of the tag (towards
//                the viewer). "size" is the edge of the black square.
//   Camera frame: OpenCV (x right, y down, z forward along the optical axis).
//   Body frame:  the drone centroid, x forward, y left, z up (RSF-aligned).
//   T_a_b maps points from frame b to frame a  (p_a = T_a_b * p_b).
//   Covariances are 6x6 over [position (m), rotation (rad, small angle about
//   the world axes)].
//
// Only OpenCV 4.1 APIs are used (JetPack 4.x ships OpenCV 4.1.1).
// The code also has to build against OpenCV 3.3.1 (JetPack 4.2/4.3), so APIs newer than 3.3
// (SOLVEPNP_IPPE in particular) are avoided; see detail::planar_pose_candidates.
//
// Pose composition reminder: T_a_c = T_a_b * T_b_c, and T_b_a = T_a_b.inverse().
// A pose name reads "frame of the result, frame of the input", so adjacent inner frame names must
// match when composing (for example T_world_cam = T_world_tag * T_tag_cam).
// =============================================================================
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

extern "C" {
#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
}

// M_PI is POSIX, not standard C++: MSVC defines it only with _USE_MATH_DEFINES. Every file of the
// package that uses it includes this header.
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace qd2v {

// "~/x" -> "$HOME/x" (ROS parameters are not expanded by the shell).
inline std::string expand_user(const std::string& p) {
  if (p.size() >= 1 && p[0] == '~' && (p.size() == 1 || p[1] == '/')) {
    const char* home = std::getenv("HOME");
    return std::string(home ? home : "") + p.substr(1);
  }
  return p;
}


// ============================================================== rigid pose
// YAML::LoadFile with a readable error ("bad file" from yaml-cpp means missing or unreadable).
// Throws std::runtime_error for an empty or unreadable path (with a setup hint when the path points
// into ~/qdrone2_calibration); YAML parse errors are thrown by yaml-cpp as YAML::Exception.
inline YAML::Node load_yaml_file(const std::string& path) {
  if (path.empty()) throw std::runtime_error("no file given (empty path parameter)");
  std::ifstream probe(path);
  if (!probe.good()) {
    std::string msg = "cannot open '" + path + "': the file does not exist or is not readable";
    if (path.find("qdrone2_calibration") != std::string::npos)
      msg += ". Create the calibration folder first: mkdir -p ~/qdrone2_calibration && cp -r "
             "$(ros2 pkg prefix qdrone2_vision)/share/qdrone2_vision/config/{cameras.yaml,tag_list.yaml,calibration} ~/qdrone2_calibration/";
    throw std::runtime_error(msg);
  }
  return YAML::LoadFile(path);
}

// Rigid transform T_a_b = (R, t): p_a = R * p_b + t. R is the orientation of frame b expressed in
// frame a and t is the origin of frame b expressed in frame a (metres). Default is the identity.
struct Pose {
  cv::Matx33d R = cv::Matx33d::eye();
  cv::Vec3d t{0, 0, 0};

  Pose() = default;
  Pose(const cv::Matx33d& r, const cv::Vec3d& tt) : R(r), t(tt) {}

  // Composition: (T_a_b * T_b_c) = T_a_c, i.e. R = R_ab R_bc, t = R_ab t_bc + t_ab.
  Pose operator*(const Pose& o) const { return Pose(R * o.R, R * o.t + t); }
  // Transform a point from frame b to frame a.
  cv::Vec3d operator*(const cv::Vec3d& p) const { return R * p + t; }
  // T_b_a = (R^T, -R^T t). Uses the transpose, so R is assumed orthonormal.
  Pose inverse() const { const cv::Matx33d Rt = R.t(); return Pose(Rt, -(Rt * t)); }

  // From the OpenCV (rvec, tvec) pair returned by solvePnP: rvec is an axis-angle vector (axis times
  // angle in rad, Rodrigues), so the result is T_cam_object when the inputs come from solvePnP.
  static Pose from_rvec_tvec(const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
    cv::Matx33d r;
    cv::Rodrigues(rvec, r);
    return Pose(r, tvec);
  }
  // Axis-angle vector of R (inverse of from_rvec_tvec), for use as an OpenCV rvec.
  cv::Vec3d rvec() const { cv::Vec3d v; cv::Rodrigues(R, v); return v; }

  // ZYX (yaw, pitch, roll) Euler angles, same as vrpn_server.py rot_to_euler_zyx
  // R = Rz(yaw) * Ry(pitch) * Rx(roll), angles in rad, about the fixed axes of the parent frame
  // (equivalently: yaw first, then pitch and roll about the rotated axes).
  static cv::Matx33d rot_zyx(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch), sp = std::sin(pitch),
                 cy = std::cos(yaw), sy = std::sin(yaw);
    return cv::Matx33d(cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                       sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                       -sp, cp * sr, cp * cr);
  }
  // xyz in m, rpy = [roll, pitch, yaw] in rad (ZYX convention of rot_zyx).
  static Pose from_xyz_rpy(const cv::Vec3d& xyz, const cv::Vec3d& rpy) {
    return Pose(rot_zyx(rpy[0], rpy[1], rpy[2]), xyz);
  }
  // Inverse of rot_zyx: returns [roll, pitch, yaw] in rad, pitch in [-pi/2, pi/2]. Near pitch = +-90 deg
  // (gimbal lock) roll and yaw are not separable and the split between them is arbitrary.
  // Derivation from the matrix in rot_zyx: first column = [cy cp, sy cp, -sp], so
  // yaw = atan2(sy cp, cy cp) and pitch = atan2(sp, cp) with cp = hypot(R00, R10) >= 0; the last row
  // is [-sp, cp sr, cp cr], so roll = atan2(cp sr, cp cr). Dividing out cp > 0 does not change atan2.
  cv::Vec3d rpy() const {
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const double pitch = std::atan2(-R(2, 0), std::hypot(R(0, 0), R(1, 0)));
    const double roll = std::atan2(R(2, 1), R(2, 2));
    return {roll, pitch, yaw};
  }
  // Hamilton quaternion [w, x, y, z]
  // Shepperd's method: pick the largest of (trace, R00, R11, R22) as the pivot so that the square
  // root argument is never close to zero, which keeps the conversion numerically stable for all
  // rotations including 180 deg.
  cv::Vec4d quaternion() const {
    const double tr = R(0, 0) + R(1, 1) + R(2, 2);
    double w, x, y, z;
    // Identities used (unit quaternion): trace = 4 w^2 - 1, R00 - R11 - R22 = 4 x^2 - 1 (and
    // likewise for y, z), R21 - R12 = 4 w x, R02 - R20 = 4 w y, R10 - R01 = 4 w z,
    // R01 + R10 = 4 x y, R02 + R20 = 4 x z, R12 + R21 = 4 y z. In each branch s = 4 * (pivot
    // component), and the other three components are the matching sums / differences divided by s.
    // The sign of q is fixed by making the pivot positive (q and -q are the same rotation).
    if (tr > 0) {
      const double s = std::sqrt(tr + 1.0) * 2;
      w = 0.25 * s; x = (R(2, 1) - R(1, 2)) / s; y = (R(0, 2) - R(2, 0)) / s; z = (R(1, 0) - R(0, 1)) / s;
    } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
      const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2;
      w = (R(2, 1) - R(1, 2)) / s; x = 0.25 * s; y = (R(0, 1) + R(1, 0)) / s; z = (R(0, 2) + R(2, 0)) / s;
    } else if (R(1, 1) > R(2, 2)) {
      const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2;
      w = (R(0, 2) - R(2, 0)) / s; x = (R(0, 1) + R(1, 0)) / s; y = 0.25 * s; z = (R(1, 2) + R(2, 1)) / s;
    } else {
      const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2;
      w = (R(1, 0) - R(0, 1)) / s; x = (R(0, 2) + R(2, 0)) / s; y = (R(1, 2) + R(2, 1)) / s; z = 0.25 * s;
    }
    return {w, x, y, z};
  }
  // Rotation matrix from a Hamilton quaternion [w, x, y, z]. The quaternion is normalized first; a
  // (near) zero quaternion gives the identity.
  static cv::Matx33d from_quaternion(double w, double x, double y, double z) {
    const double n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n < 1e-12) return cv::Matx33d::eye();
    w /= n; x /= n; y /= n; z /= n;
    // Standard unit-quaternion rotation matrix, R = (w^2 - v.v) I + 2 v v^T + 2 w [v]x with v = (x, y, z),
    // written out using w^2 + v.v = 1. It rotates vectors actively: p' = q p q*.
    return cv::Matx33d(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                       2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                       2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y));
  }
  // Apply a small perturbation on the left (world side): R' = exp(d_rot) R, t' = t + d_pos
  // This defines the 6-vector [d_pos (m), d_rot (rad)] used by every covariance and Jacobian in this
  // file: both components are expressed in the parent frame (frame a of T_a_b, usually the world), and
  // the translation is not rotated by d_rot (the frame origin stays put when only d_rot is applied).
  // To first order, a point p_b maps to p_a' = p_a + d_pos + d_rot x (R p_b) = p_a + d_pos +
  // d_rot x (p_a - t): the rotation axis is expressed in frame a but passes through the origin of
  // frame b (the point t), which is why d_rot alone does not move t.
  Pose perturbed(const cv::Vec3d& d_pos, const cv::Vec3d& d_rot) const {
    cv::Matx33d dR;
    cv::Rodrigues(d_rot, dR);
    return Pose(dR * R, t + d_pos);
  }
};

// Angle (rad, in [0, pi]) of the rotation R, from trace(R) = 1 + 2 cos(angle). The cosine is clamped
// to [-1, 1] so rounding errors cannot make acos return NaN. Use rotation_angle(Ra.t() * Rb) for the
// angular distance between two rotations.
inline double rotation_angle(const cv::Matx33d& R) {
  const double c = std::max(-1.0, std::min(1.0, 0.5 * (R(0, 0) + R(1, 1) + R(2, 2) - 1.0)));
  return std::acos(c);
}

// Weighted chordal mean of rotations (projection of the weighted sum onto SO(3)).
// The chordal mean minimizes sum_i w_i ||R - R_i||_F^2, which is equivalent to maximizing
// trace(R^T S) with S = sum_i w_i R_i. With S = U diag(s) V^T the maximizer is R = U V^T, with the
// sign of the last singular direction flipped when det(U V^T) = -1 so the result is a proper rotation
// and not a reflection. `w` empty means equal weights; otherwise it must have one weight per rotation.
// For tightly clustered rotations (the use case here) this is very close to the geodesic mean.
inline cv::Matx33d rotation_mean(const std::vector<cv::Matx33d>& Rs, const std::vector<double>& w = {}) {
  cv::Matx33d S = cv::Matx33d::zeros();
  for (size_t i = 0; i < Rs.size(); ++i) S += Rs[i] * (w.empty() ? 1.0 : w[i]);
  cv::SVD svd(cv::Mat(S), cv::SVD::FULL_UV);
  cv::Mat U = svd.u, Vt = svd.vt;
  cv::Mat M = U * Vt;
  // Reflection case: R = U diag(1, 1, -1) V^T is the closest proper rotation.
  if (cv::determinant(M) < 0) {
    cv::Mat D = cv::Mat::eye(3, 3, CV_64F);
    D.at<double>(2, 2) = -1;
    M = U * D * Vt;
  }
  return cv::Matx33d(M);
}

// Weighted mean of poses: arithmetic weighted mean of the translations and chordal mean of the
// rotations. Rotation and translation are averaged independently, which is fine when the poses are
// close to each other (repeated measurements of the same transform). An empty input gives the
// identity pose.
inline Pose pose_mean(const std::vector<Pose>& poses, const std::vector<double>& w = {}) {
  std::vector<cv::Matx33d> Rs;
  cv::Vec3d t(0, 0, 0);
  double ws = 0;
  for (size_t i = 0; i < poses.size(); ++i) {
    const double wi = w.empty() ? 1.0 : w[i];
    Rs.push_back(poses[i].R);
    t += poses[i].t * wi;
    ws += wi;
  }
  return Pose(rotation_mean(Rs, w), ws > 0 ? t * (1.0 / ws) : t);
}

// Cross-product matrix: skew(v) * u = v x u.
inline cv::Matx33d skew(const cv::Vec3d& v) {
  return cv::Matx33d(0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0);
}

// YAML helpers: pose as {position: [x,y,z], rpy: [r,p,y]} or {position, quaternion: [w,x,y,z]}
// Position in m. Orientation keys are tried in this order: rpy_deg (degrees), rpy (rad), quaternion
// (Hamilton [w, x, y, z]); both rpy forms use the ZYX convention of Pose::rot_zyx. Missing keys or
// vectors of the wrong length leave the corresponding part at identity / zero (no error is raised).
inline Pose pose_from_yaml(const YAML::Node& n) {
  Pose p;
  if (!n) return p;
  if (n["position"]) {
    const auto v = n["position"].as<std::vector<double>>();
    if (v.size() == 3) p.t = {v[0], v[1], v[2]};
  }
  if (n["rpy_deg"]) {
    const auto v = n["rpy_deg"].as<std::vector<double>>();
    if (v.size() == 3) p.R = Pose::rot_zyx(v[0] * M_PI / 180, v[1] * M_PI / 180, v[2] * M_PI / 180);
  } else if (n["rpy"]) {
    const auto v = n["rpy"].as<std::vector<double>>();
    if (v.size() == 3) p.R = Pose::rot_zyx(v[0], v[1], v[2]);
  } else if (n["quaternion"]) {
    const auto v = n["quaternion"].as<std::vector<double>>();
    if (v.size() == 4) p.R = Pose::from_quaternion(v[0], v[1], v[2], v[3]);
  }
  return p;
}

// "[x, y, z]" with fixed precision, as a YAML flow sequence.
inline std::string fmt_vec(const cv::Vec3d& v, int prec = 6) {
  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(prec);
  ss << "[" << v[0] << ", " << v[1] << ", " << v[2] << "]";
  return ss.str();
}

// One-line YAML map of a pose, readable by pose_from_yaml. Both rpy_deg and quaternion are written;
// on reading, rpy_deg takes precedence, the quaternion is for other tools and for human checking.
inline std::string pose_to_yaml_inline(const Pose& p) {
  const cv::Vec3d r = p.rpy() * (180.0 / M_PI);
  const cv::Vec4d q = p.quaternion();
  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(6);
  ss << "{position: " << fmt_vec(p.t) << ", rpy_deg: " << fmt_vec(r, 4) << ", quaternion: [" << q[0] << ", " << q[1]
     << ", " << q[2] << ", " << q[3] << "]}";
  return ss.str();
}

// ============================================================ camera model
// Intrinsic calibration of one camera: K = [fx s cx; 0 fy cy; 0 0 1] (pixels) and distortion D.
// Two lens models are supported:
//   pinhole (plumb_bob / rational_polynomial), OpenCV standard model on normalized coordinates
//     (x, y) = (X/Z, Y/Z), r^2 = x^2 + y^2:
//       radial = (1 + k1 r^2 + k2 r^4 + k3 r^6) / (1 + k4 r^2 + k5 r^4 + k6 r^6)
//       x_d = x radial + 2 p1 x y + p2 (r^2 + 2 x^2),  y_d = y radial + p1 (r^2 + 2 y^2) + 2 p2 x y
//   fisheye (equidistant / Kannala-Brandt, OpenCV cv::fisheye): theta = atan(r) is the angle between
//     the ray and the optical axis, and the distorted radius is
//       theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8),
//       (x_d, y_d) = (theta_d / r) (x, y)
//     which, unlike the pinhole model, stays finite for rays up to and beyond 90 deg off-axis.
// In both cases pixel = K * [x_d, y_d, 1]^T. `valid` is false until load_yaml succeeds (or the
// calibration fills it).
struct CameraModel {
  std::string name;
  std::string model = "pinhole";  // pinhole | fisheye
  int width = 0, height = 0;
  cv::Matx33d K = cv::Matx33d::eye();
  std::vector<double> D;          // pinhole: k1 k2 p1 p2 [k3 [k4 k5 k6]]; fisheye: k1 k2 k3 k4
  bool valid = false;

  bool fisheye() const { return model == "fisheye"; }
  // Mean focal length (px), used to convert pixel noise to normalized-coordinate noise.
  double focal() const { return 0.5 * (K(0, 0) + K(1, 1)); }

  // ROS camera_info YAML (camera_calibration format). distortion_model:
  // plumb_bob / rational_polynomial -> pinhole, equidistant / fisheye -> fisheye
  // (kannala_brandt is also accepted as fisheye). Returns false and fills *err on any error (missing
  // file, missing key, wrong matrix size, fisheye without exactly 4 coefficients); `valid` mirrors the
  // return value. rectification_matrix and projection_matrix are ignored on load.
  bool load_yaml(const std::string& path, std::string* err = nullptr) {
    try {
      YAML::Node y = load_yaml_file(path);
      name = y["camera_name"] ? y["camera_name"].as<std::string>() : name;
      width = y["image_width"].as<int>();
      height = y["image_height"].as<int>();
      const auto k = y["camera_matrix"]["data"].as<std::vector<double>>();
      if (k.size() != 9) throw std::runtime_error("camera_matrix must have 9 values");
      K = cv::Matx33d(k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7], k[8]);
      const std::string dm = y["distortion_model"] ? y["distortion_model"].as<std::string>() : "plumb_bob";
      model = (dm == "equidistant" || dm == "fisheye" || dm == "kannala_brandt") ? "fisheye" : "pinhole";
      D = y["distortion_coefficients"]["data"].as<std::vector<double>>();
      if (fisheye() && D.size() != 4) throw std::runtime_error("fisheye needs 4 distortion coefficients");
      valid = true;
      return true;
    } catch (const std::exception& e) {
      if (err) *err = e.what();
      valid = false;
      return false;
    }
  }

  // Write in the ROS camera_info YAML format (readable by load_yaml and by ROS camera tools).
  // `comment` (possibly multi-line) is written as leading "# " lines. The distortion model name is
  // chosen from the model and the number of coefficients (more than 5 -> rational_polynomial). The
  // rectification matrix is the identity and the projection matrix is [K | 0] (monocular, no
  // rectification). Returns false when the file cannot be written.
  bool save_yaml(const std::string& path, const std::string& comment = "") const {
    std::ofstream f(path);
    if (!f) return false;
    f.setf(std::ios::fixed);
    f.precision(8);
    if (!comment.empty()) {
      std::istringstream c(comment);
      std::string line;
      while (std::getline(c, line)) f << "# " << line << "\n";
    }
    f << "camera_name: " << name << "\n";
    f << "image_width: " << width << "\nimage_height: " << height << "\n";
    f << "camera_matrix:\n  rows: 3\n  cols: 3\n  data: [" << K(0, 0) << ", " << K(0, 1) << ", " << K(0, 2) << ", "
      << K(1, 0) << ", " << K(1, 1) << ", " << K(1, 2) << ", " << K(2, 0) << ", " << K(2, 1) << ", " << K(2, 2)
      << "]\n";
    f << "distortion_model: " << (fisheye() ? "equidistant" : (D.size() > 5 ? "rational_polynomial" : "plumb_bob"))
      << "\n";
    f << "distortion_coefficients:\n  rows: 1\n  cols: " << D.size() << "\n  data: [";
    for (size_t i = 0; i < D.size(); ++i) f << (i ? ", " : "") << D[i];
    f << "]\n";
    f << "rectification_matrix:\n  rows: 3\n  cols: 3\n  data: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n";
    f << "projection_matrix:\n  rows: 3\n  cols: 4\n  data: [" << K(0, 0) << ", 0, " << K(0, 2) << ", 0, 0, "
      << K(1, 1) << ", " << K(1, 2) << ", 0, 0, 0, 1, 0]\n";
    return bool(f);
  }

  // Scale intrinsics when the camera runs at another resolution with the same field of view.
  // fx, skew and cx scale with the width ratio, fy and cy with the height ratio. The distortion
  // coefficients act on normalized coordinates (or on angles for the fisheye) and are therefore
  // resolution independent, so D is kept. This is only valid if the sensor is binned or scaled and
  // not cropped at the new resolution. Unknown calibration size or same size returns a copy.
  CameraModel scaled_to(int w, int h) const {
    CameraModel c = *this;
    if (width <= 0 || height <= 0 || (w == width && h == height)) return c;
    const double sx = double(w) / width, sy = double(h) / height;
    c.K = cv::Matx33d(K(0, 0) * sx, K(0, 1) * sx, K(0, 2) * sx, 0, K(1, 1) * sy, K(1, 2) * sy, 0, 0, 1);
    c.width = w;
    c.height = h;
    return c;
  }

  // Pixel -> normalized image coordinates (x/z, y/z) with distortion removed.
  // Output point i is the direction of the camera ray through pixel i: the 3D ray in the camera
  // (OpenCV optical) frame is (x, y, 1). These are the coordinates the PnP solvers below work with
  // (identity camera matrix, no distortion).
  std::vector<cv::Point2d> undistort(const std::vector<cv::Point2d>& px) const {
    std::vector<cv::Point2d> out;
    if (px.empty()) return out;
    // Own iterations instead of cv::undistortPoints / cv::fisheye::undistortPoints:
    // OpenCV 4.1 (JetPack 4) runs a fixed 5 / 10 iterations, which is not enough
    // at the edge of the 160-degree lenses.
    out.resize(px.size());
    const double fx = K(0, 0), fy = K(1, 1), cx = K(0, 2), cy = K(1, 2), s = K(0, 1);
    // Missing coefficients read as 0, so a 4- or 5-coefficient plumb_bob uses the same formula as
    // the 8-coefficient rational model.
    auto d = [this](size_t i) { return i < D.size() ? D[i] : 0.0; };
    for (size_t i = 0; i < px.size(); ++i) {
      // Remove K: distorted normalized coordinates (x_d, y_d), inverting the skew term as well.
      const double yd = (px[i].y - cy) / fy;
      const double xd = (px[i].x - cx - s * yd) / fx;
      if (fisheye()) {
        // equidistant: theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)
        // The distortion is purely radial, so only the radius has to be inverted: solve
        // f(theta) = theta_d(theta) - td = 0 for theta with Newton's method (df is d theta_d / d theta).
        // The undistorted normalized radius is then r = tan(theta), and the direction of (x_d, y_d)
        // is kept: (x, y) = (tan(theta) / td) (x_d, y_d).
        // theta is clamped to [0, 1.55] rad (just under 90 deg) so tan(theta) stays finite; rays at
        // or beyond 90 deg off-axis cannot be represented as (x/z, y/z) anyway. The start value
        // theta = td (no distortion) is limited to 1.5 rad for the same reason.
        const double td = std::sqrt(xd * xd + yd * yd);
        // At the principal point theta = r = 0 and the mapping is the identity.
        if (td < 1e-12) { out[i] = cv::Point2d(xd, yd); continue; }
        double th = std::min(td, 1.5);
        for (int it = 0; it < 30; ++it) {
          const double t2 = th * th, t4 = t2 * t2, t6 = t4 * t2, t8 = t4 * t4;
          const double f = th * (1 + d(0) * t2 + d(1) * t4 + d(2) * t6 + d(3) * t8) - td;
          const double df = 1 + 3 * d(0) * t2 + 5 * d(1) * t4 + 7 * d(2) * t6 + 9 * d(3) * t8;
          if (std::fabs(df) < 1e-12) break;
          const double step = f / df;
          th = std::min(std::max(th - step, 0.0), 1.55);
          if (std::fabs(step) < 1e-14) break;
        }
        const double sc = std::tan(th) / td;
        out[i] = cv::Point2d(xd * sc, yd * sc);
      } else {
        // plumb_bob / rational_polynomial: k1 k2 p1 p2 [k3 [k4 k5 k6]]
        // Fixed-point iteration on the forward model x_d = x * radial(x, y) + tangential(x, y):
        //   x <- (x_d - tangential(x, y)) / radial(x, y)
        // starting from the distorted point. This is the same scheme as cv::undistortPoints, run
        // until the update is below 1e-14 (or 50 iterations) instead of a fixed small count.
        // Index map into D: 0 k1, 1 k2, 2 p1, 3 p2, 4 k3, 5 k4, 6 k5, 7 k6.
        double x = xd, y = yd;
        for (int it = 0; it < 50; ++it) {
          const double r2 = x * x + y * y, r4 = r2 * r2, r6 = r4 * r2;
          const double num = 1 + d(0) * r2 + d(1) * r4 + d(4) * r6;
          const double den = 1 + d(5) * r2 + d(6) * r4 + d(7) * r6;
          const double rad = num / den;
          const double dx = 2 * d(2) * x * y + d(3) * (r2 + 2 * x * x);
          const double dy = d(2) * (r2 + 2 * y * y) + 2 * d(3) * x * y;
          // The fixed point converges when the distortion is a contraction (mild lenses, or points not
          // too far off-axis); for strong barrel distortion near the image corner it may stop at the
          // 50-iteration cap with a residual error, which then shows up as reprojection error.
          const double nx = (xd - dx) / rad, ny = (yd - dy) / rad;
          const double ch = std::fabs(nx - x) + std::fabs(ny - y);
          x = nx;
          y = ny;
          if (ch < 1e-14) break;
        }
        out[i] = cv::Point2d(x, y);
      }
    }
    return out;
  }

  // World points -> pixels, camera pose T_cam_world
  // Full forward model (rigid transform, perspective division, distortion, K) using OpenCV's
  // projectPoints for the matching lens model. "World" is whatever frame the points are expressed
  // in; pass T_cam_target for target-frame points. Points behind the camera are not filtered.
  std::vector<cv::Point2d> project(const std::vector<cv::Point3d>& pts, const Pose& T_cam_world) const {
    std::vector<cv::Point2d> out;
    if (pts.empty()) return out;
    // OpenCV takes the extrinsics as (rvec, tvec) of T_cam_world: p_cam = R p_world + t.
    const cv::Vec3d rv = T_cam_world.rvec(), tv = T_cam_world.t;
    if (fisheye()) cv::fisheye::projectPoints(pts, out, rv, tv, K, D);
    else cv::projectPoints(pts, rv, tv, K, D, out);
    return out;
  }
};

// =============================================================== tag map
// Corners of a tag in the tag frame (same order as the detections):
// top-left, top-right, bottom-right, bottom-left (as seen looking at the tag).
// `size` is the black square edge (m); corners are at (+-size/2, +-size/2, 0), so the order is
// clockwise as seen from the front (tag x right, y up).
inline std::array<cv::Point3d, 4> tag_corners(double size) {
  const double h = 0.5 * size;
  return {cv::Point3d(-h, h, 0), cv::Point3d(h, h, 0), cv::Point3d(h, -h, 0), cv::Point3d(-h, -h, 0)};
}

// One tag of the map: its 36h11 id, black square edge (m) and pose in the world (map) frame, so that
// T_world_tag * tag_corners(size)[k] is the world position of corner k.
struct TagEntry {
  int id = -1;
  double size = 0.0;
  Pose T_world_tag;
  std::string surface;      // free-text label of the wall / floor the tag is on (informational)
  int observations = 0;     // mapping statistics (views, 1-sigma position, m)
  double position_std = 0;  // m
};

// Axis-aligned box of the flight room in the world frame, used to reject implausible poses.
struct Room {
  cv::Vec3d size{5.0, 6.0, 3.0};      // x, y, height (m)
  cv::Vec3d origin{-2.5, -3.0, 0.0};  // world position of the room corner (min x, min y, floor)
  // True if p (world, m) is inside the box grown by `margin` (m) on every side.
  bool contains(const cv::Vec3d& p, double margin) const {
    for (int k = 0; k < 3; ++k)
      if (p[k] < origin[k] - margin || p[k] > origin[k] + size[k] + margin) return false;
    return true;
  }
};

// The world map (tag_map.yaml): the room box and the known tags indexed by id. The world frame is
// defined by this file (it is the frame the tag poses are expressed in).
struct TagMap {
  std::string family = "tag36h11";
  Room room;
  std::map<int, TagEntry> tags;
  double default_size = 0.0;  // default_tag_size of the YAML: size of tags listed without one

  // Entry for `id`, or nullptr if the tag is not in the map.
  const TagEntry* find(int id) const {
    auto it = tags.find(id);
    return it == tags.end() ? nullptr : &it->second;
  }

  // Load tag_map.yaml. Keys: tag_family, default_tag_size, room {size, origin}, tags: list of
  // {id, size, position, rpy_deg | rpy | quaternion, surface, observations, position_std}. A tag
  // without size uses default_tag_size; a tag that ends up with no positive size is an error.
  // Returns false and fills *err on failure. Note: the map is modified in place, so on failure it
  // may be partially loaded.
  bool load_yaml(const std::string& path, std::string* err = nullptr) {
    try {
      YAML::Node y = load_yaml_file(path);
      if (y["tag_family"]) family = y["tag_family"].as<std::string>();
      if (y["default_tag_size"]) default_size = y["default_tag_size"].as<double>();
      if (y["room"]) {
        if (y["room"]["size"]) {
          auto v = y["room"]["size"].as<std::vector<double>>();
          if (v.size() == 3) {
            room.size = {v[0], v[1], v[2]};
            room.origin = {-v[0] / 2, -v[1] / 2, 0.0};  // centred unless origin is given
          }
        }
        if (y["room"]["origin"]) {
          auto v = y["room"]["origin"].as<std::vector<double>>();
          if (v.size() == 3) room.origin = {v[0], v[1], v[2]};
        }
      }
      tags.clear();
      for (const auto& t : y["tags"]) {
        TagEntry e;
        e.id = t["id"].as<int>();
        e.size = t["size"] ? t["size"].as<double>() : default_size;
        e.T_world_tag = pose_from_yaml(t);
        if (t["surface"]) e.surface = t["surface"].as<std::string>();
        if (t["observations"]) e.observations = t["observations"].as<int>();
        if (t["position_std"]) e.position_std = t["position_std"].as<double>();
        if (e.size <= 0) throw std::runtime_error("tag " + std::to_string(e.id) + " has no size");
        tags[e.id] = e;
      }
      return true;
    } catch (const std::exception& e) {
      if (err) *err = e.what();
      return false;
    }
  }

  // Write the map in the format read by load_yaml (one flow map per tag, orientation as rpy_deg,
  // positions with 0.1 mm resolution). Mapping statistics are written only for tags that have them.
  // Returns false when the file cannot be written.
  bool save_yaml(const std::string& path, const std::string& comment = "") const {
    std::ofstream f(path);
    if (!f) return false;
    f.setf(std::ios::fixed);
    f.precision(4);
    if (!comment.empty()) {
      std::istringstream c(comment);
      std::string line;
      while (std::getline(c, line)) f << "# " << line << "\n";
    }
    f << "tag_family: " << family << "\n";
    if (default_size > 0) f << "default_tag_size: " << default_size << "\n";
    f << "room:\n  size: " << fmt_vec(room.size, 3) << "\n  origin: " << fmt_vec(room.origin, 3) << "\n";
    f << "tags:\n";
    for (const auto& kv : tags) {
      const TagEntry& e = kv.second;
      f << "  - {id: " << e.id << ", size: " << e.size << ", position: " << fmt_vec(e.T_world_tag.t, 4)
        << ", rpy_deg: " << fmt_vec(e.T_world_tag.rpy() * (180.0 / M_PI), 3);
      if (!e.surface.empty()) f << ", surface: " << e.surface;
      if (e.observations > 0) f << ", observations: " << e.observations << ", position_std: " << e.position_std;
      f << "}\n";
    }
    return bool(f);
  }
};

// ============================================================ tag detector
// One AprilTag detection in pixel coordinates of the raw (distorted) image.
struct Detection {
  int id = -1;
  int hamming = 0;     // number of corrected bit errors in the decoded code (0 = exact match)
  double margin = 0;   // apriltag decision_margin: average contrast margin of the data bits (higher is better)
  std::array<cv::Point2d, 4> corners;  // top-left, top-right, bottom-right, bottom-left (tag_corners order)
  cv::Point2d center;  // projected tag centre (from the library's homography), px
  // Mean edge length of the detected quadrilateral (px): a measure of apparent tag size.
  double side_px() const {
    double s = 0;
    for (int i = 0; i < 4; ++i) s += cv::norm(corners[i] - corners[(i + 1) % 4]);
    return s / 4;
  }
};

// Settings of the AprilRobotics detector (apriltag_detector_t fields) plus our acceptance thresholds.
struct DetectorOptions {
  double quad_decimate = 2.0;        // quad detection on an image downsampled by this factor (faster, less
                                     // range); corners are refined at full resolution when refine_edges
  double quad_sigma = 0.0;           // Gaussian blur sigma (px) applied before quad detection (0 = none)
  int threads = 1;                   // worker threads used inside the library
  bool refine_edges = true;          // snap quad edges to strong image gradients (better corners)
  double decode_sharpening = 0.25;   // sharpening of the sampled bit values (helps small / blurred tags)
  int max_hamming = 1;               // accept at most this many corrected bit errors
  double min_decision_margin = 25.0; // reject detections with a lower decision margin (likely false)
};

// RAII wrapper around the AprilRobotics C detector for the 36h11 family. Not copyable (owns C
// handles). Not thread safe: use one instance per thread (the library parallelizes internally).
class TagDetector {
 public:
  explicit TagDetector(const DetectorOptions& o = DetectorOptions()) : opt_(o) {
    fam_ = tag36h11_create();
    td_ = apriltag_detector_create();
    // The family is registered with a fixed bit-correction budget (clamped to 0..2: the library's
    // lookup table grows quickly with it). Changing max_hamming later in configure() only changes
    // the acceptance filter in detect(), not this budget.
    apriltag_detector_add_family_bits(td_, fam_, std::max(0, std::min(o.max_hamming, 2)));
    configure(o);
  }
  ~TagDetector() {
    apriltag_detector_destroy(td_);
    tag36h11_destroy(fam_);
  }
  TagDetector(const TagDetector&) = delete;
  TagDetector& operator=(const TagDetector&) = delete;

  // Apply new options at run time (e.g. from ROS parameters). See the constructor note on max_hamming.
  void configure(const DetectorOptions& o) {
    opt_ = o;
    td_->quad_decimate = static_cast<float>(o.quad_decimate);
    td_->quad_sigma = static_cast<float>(o.quad_sigma);
    td_->nthreads = std::max(1, o.threads);
    td_->refine_edges = o.refine_edges;
    td_->decode_sharpening = o.decode_sharpening;
  }

  // gray must be CV_8UC1
  // `weak` (optional) receives the detections dropped for too many bit errors or a low
  // decision margin, for diagnostics.
  // Returns the accepted detections (pixel coordinates of the raw image, corners in tag_corners
  // order). An empty or non-8-bit image returns no detections. Ids are not checked against any map.
  std::vector<Detection> detect(const cv::Mat& gray, std::vector<Detection>* weak = nullptr) {
    std::vector<Detection> out;
    if (gray.empty() || gray.type() != CV_8UC1) return out;
    // Wrap the OpenCV buffer without copying (the library does not modify the input image).
    // image_u8_t fields are {width, height, stride (bytes per row), buf}; gray.step covers ROIs and
    // padded rows.
    image_u8_t img = {gray.cols, gray.rows, static_cast<int32_t>(gray.step), const_cast<uint8_t*>(gray.data)};
    zarray_t* dets = apriltag_detector_detect(td_, &img);
    for (int i = 0; i < zarray_size(dets); ++i) {
      apriltag_detection_t* d;
      zarray_get(dets, i, &d);
      const bool rejected = d->hamming > opt_.max_hamming || d->decision_margin < opt_.min_decision_margin;
      if (rejected && !weak) continue;
      Detection o;
      o.id = d->id;
      o.hamming = d->hamming;
      o.margin = d->decision_margin;
      // library order (image upright): p0 bottom-left, p1 bottom-right, p2 top-right, p3 top-left
      // Reversed here to match tag_corners(). The labels refer to the tag itself, so the mapping holds
      // for any in-plane rotation of the tag in the image.
      o.corners = {cv::Point2d(d->p[3][0], d->p[3][1]), cv::Point2d(d->p[2][0], d->p[2][1]),
                   cv::Point2d(d->p[1][0], d->p[1][1]), cv::Point2d(d->p[0][0], d->p[0][1])};
      o.center = cv::Point2d(d->c[0], d->c[1]);
      (rejected ? *weak : out).push_back(o);
    }
    apriltag_detections_destroy(dets);
    return out;
  }

  // The 36h11 family handle (owned by this detector), e.g. for render_tag().
  apriltag_family_t* family() { return fam_; }

 private:
  DetectorOptions opt_;
  apriltag_family_t* fam_ = nullptr;
  apriltag_detector_t* td_ = nullptr;
};

// Render tag `id` (36h11) as an image whose black square is `square_px` pixels,
// including the 1-cell white border (total 10/8 of square_px).
// The library renders one pixel per code cell; the image is upscaled with nearest-neighbour
// interpolation so the cells stay sharp. square_px is rounded down to a multiple of the 8 cells
// across the black square (width_at_border), so the actual square is cell * 8 pixels.
inline cv::Mat render_tag(apriltag_family_t* fam, int id, int square_px) {
  image_u8_t* im = apriltag_to_image(fam, static_cast<uint32_t>(id));
  cv::Mat t(im->height, im->width, CV_8UC1, im->buf, im->stride);
  const int cell = std::max(1, square_px / fam->width_at_border);
  cv::Mat out;
  cv::resize(t, out, cv::Size(t.cols * cell, t.rows * cell), 0, 0, cv::INTER_NEAREST);
  image_u8_destroy(im);
  return out.clone();
}

// ================================================================ AprilGrid
// Kalibr-style target: rows x cols tags of edge `tag_size`, gap = spacing * tag_size.
// Board frame: origin at the bottom-left corner of the bottom-left tag (id first_id),
// x to the right, y up, z out of the board. Tag id = first_id + row * cols + col,
// row 0 at the bottom.
struct AprilGrid {
  int rows = 6, cols = 6;
  double tag_size = 0.03;  // m (black square)
  double spacing = 0.3;    // gap / tag_size (>= 0.25 so the white borders do not overlap)
  int first_id = 300;

  bool contains(int id) const { return id >= first_id && id < first_id + rows * cols; }
  // Black-square corners of tag `id` in the board frame (m, z = 0), in tag_corners order (top-left,
  // top-right, bottom-right, bottom-left). `id` must satisfy contains(id).
  std::array<cv::Point3d, 4> corners(int id) const {
    const int k = id - first_id, r = k / cols, c = k % cols;
    const double pitch = tag_size * (1.0 + spacing);
    const double x0 = c * pitch, y0 = r * pitch, s = tag_size;
    return {cv::Point3d(x0, y0 + s, 0), cv::Point3d(x0 + s, y0 + s, 0), cv::Point3d(x0 + s, y0, 0),
            cv::Point3d(x0, y0, 0)};
  }
  // Width and height (m) of the area covered by the black squares of all tags.
  cv::Point2d extent() const {
    const double pitch = tag_size * (1.0 + spacing);
    return {(cols - 1) * pitch + tag_size, (rows - 1) * pitch + tag_size};
  }
  // Printable image at `dpi`, with a white margin and a caption.
  // The tag square is rounded to a whole number of pixels per code cell, so the printed tag size can
  // differ slightly from tag_size; ppm_eff is the resulting scale and the gaps use it too, so the
  // board geometry stays self-consistent (the caption asks the user to measure the printed tag).
  // A 40 px strip at the bottom holds the caption.
  cv::Mat render(apriltag_family_t* fam, double dpi, double margin_m = 0.02) const {
    const double ppm = dpi / 0.0254;
    const int sq = static_cast<int>(std::round(tag_size * ppm / fam->width_at_border)) * fam->width_at_border;
    const double ppm_eff = sq / tag_size;  // exact pixels per metre after rounding to whole cells
    const cv::Point2d ext = extent();
    const int W = static_cast<int>(std::ceil((ext.x + 2 * margin_m) * ppm_eff));
    const int H = static_cast<int>(std::ceil((ext.y + 2 * margin_m) * ppm_eff + 40));
    cv::Mat img(H, W, CV_8UC1, cv::Scalar(255));
    for (int r = 0; r < rows; ++r)
      for (int c = 0; c < cols; ++c) {
        const int id = first_id + r * cols + c;
        cv::Mat t = render_tag(fam, id, sq);
        const auto cr = corners(id);  // [0] = top-left in board metres
        // Board y is up and image rows go down, hence ext.y - y. The rendered tag includes a one-cell
        // white border, so its top-left pixel is one cell up and left of the black square's corner.
        const int bx = static_cast<int>(std::round((margin_m + cr[0].x) * ppm_eff)) - sq / fam->width_at_border;
        const int by = static_cast<int>(std::round((margin_m + ext.y - cr[0].y) * ppm_eff)) - sq / fam->width_at_border;
        cv::Rect roi(bx, by, t.cols, t.rows);
        roi &= cv::Rect(0, 0, img.cols, img.rows);
        t(cv::Rect(0, 0, roi.width, roi.height)).copyTo(img(roi));
      }
    std::ostringstream cap;
    cap.setf(std::ios::fixed);
    cap.precision(4);
    cap << "AprilGrid tag36h11 " << rows << "x" << cols << "  tag " << tag_size << " m  spacing " << spacing
        << "  ids " << first_id << "-" << first_id + rows * cols - 1 << "  (print at " << dpi << " dpi, check tag size)";
    cv::putText(img, cap.str(), cv::Point(10, H - 15), cv::FONT_HERSHEY_SIMPLEX, std::max(0.4, ppm_eff / 4000.0),
                cv::Scalar(0), 1, cv::LINE_AA);
    return img;
  }
};

// ======================================================= pose from tags
// Thresholds and noise model of solve_camera_pose().
struct SolveOptions {
  double pixel_sigma = 1.0;        // assumed corner noise (px)
  double max_rms_px = 2.5;         // reject the frame above this reprojection RMS
  double outlier_tag_px = 2.0;     // drop a tag whose RMS is above this (and re-solve)
  double min_tag_px = 12.0;        // ignore tags smaller than this (edge length, px)
  double single_tag_min_px = 40.0; // a lone tag must be at least this big (pose ambiguity)
  double min_position_sigma = 0.002;  // lower bound of each position standard deviation (m)
  double min_rotation_sigma = 0.002;  // lower bound of each rotation standard deviation (rad)
  // The 4 corners of one tag share most of their error, so the covariance is
  // inflated by `corner_correlation` (4 = one tag counts as one measurement), and
  // a model-error floor grows with distance: sigma_pos >= distance_sigma * distance.
  double corner_correlation = 4.0;
  double distance_sigma = 0.002;
};

// Output of solve_camera_pose(). When ok is false, `reason` says why and the pose is not valid.
struct CameraPoseResult {
  bool ok = false;
  std::string reason;
  Pose T_world_cam;                      // camera (OpenCV optical frame) in the world (tag map) frame
  cv::Matx66d cov = cv::Matx66d::eye();  // [pos, rot] world frame
                                         // (left perturbation of T_world_cam, see Pose::perturbed)
  double rms_px = 0;                     // reprojection RMS over all used corners (px)
  std::vector<int> tag_ids;    // tags used
  std::vector<int> rejected;   // tags dropped as outliers / too small / unknown
  double mean_distance = 0;    // m
};

namespace detail {
// Reprojection RMS (px) of 3D points `obj` (any frame) against detected pixels `px`, for the camera
// pose T_cam_world (points' frame -> camera). Optionally returns the per-point error (px).
inline double rms_px(const CameraModel& cam, const std::vector<cv::Point3d>& obj, const std::vector<cv::Point2d>& px,
                     const Pose& T_cam_world, std::vector<double>* per_point = nullptr) {
  const auto proj = cam.project(obj, T_cam_world);
  double s = 0;
  if (per_point) per_point->resize(obj.size());
  for (size_t i = 0; i < obj.size(); ++i) {
    const double e2 = std::pow(proj[i].x - px[i].x, 2) + std::pow(proj[i].y - px[i].y, 2);
    s += e2;
    if (per_point) (*per_point)[i] = std::sqrt(e2);
  }
  return obj.empty() ? 0 : std::sqrt(s / obj.size());
}

// Covariance of T_world_cam ([pos, rot] world-frame perturbation) from the
// normalized-coordinate Jacobian: cov = sigma_n^2 (J^T J)^-1.
// This is the standard Gauss-Newton (Cramer-Rao) approximation for least squares with independent
// isotropic measurement noise sigma_n on each normalized coordinate (sigma_n = pixel sigma / focal).
// For each world point P, J is the 2x6 derivative of the pinhole projection (x/z, y/z) of P with
// respect to the 6-vector [d_pos, d_rot] of Pose::perturbed applied to T_world_cam, so the result is a
// world-frame covariance of the camera position (m^2) and orientation (rad^2). J is computed by
// forward finite differences with step h. Working in normalized coordinates makes the result
// independent of the lens model (the distortion Jacobian is folded into sigma_n, which is accurate
// near the image centre and optimistic towards the edge of a fisheye image). A singular J^T J (too
// few or degenerate points) is pseudo-inverted with SVD.
inline cv::Matx66d pose_covariance(const std::vector<cv::Point3d>& obj, const Pose& T_world_cam, double sigma_n) {
  // JtJ = sum over points of J_i^T J_i (6x6 Fisher information up to the factor 1 / sigma_n^2).
  // h is the finite-difference step, in m for the position columns and rad for the rotation columns.
  cv::Matx66d JtJ = cv::Matx66d::zeros();
  const double h = 1e-6;
  // Normalized projection of world point P for camera pose Twc (= T_world_cam).
  auto proj = [&](const Pose& Twc, const cv::Point3d& P) {
    const cv::Vec3d pc = Twc.inverse() * cv::Vec3d(P.x, P.y, P.z);
    return cv::Vec2d(pc[0] / pc[2], pc[1] / pc[2]);
  };
  for (const auto& P : obj) {
    const cv::Vec2d f0 = proj(T_world_cam, P);
    // J (2x6): row 0 d(x/z), row 1 d(y/z); columns 0..2 world position, 3..5 world rotation.
    cv::Matx<double, 2, 6> J;
    for (int k = 0; k < 6; ++k) {
      cv::Vec3d dp(0, 0, 0), dr(0, 0, 0);
      if (k < 3) dp[k] = h; else dr[k - 3] = h;
      const cv::Vec2d f1 = proj(T_world_cam.perturbed(dp, dr), P);
      J(0, k) = (f1[0] - f0[0]) / h;
      J(1, k) = (f1[1] - f0[1]) / h;
    }
    JtJ += J.t() * J;
  }
  cv::Matx66d inv;
  cv::invert(JtJ, inv, cv::DECOMP_SVD);
  return inv * (sigma_n * sigma_n);
}

// Pose of a planar target from normalized image points (no distortion), without
// SOLVEPNP_IPPE (OpenCV >= 4.1 only; JetPack 4.2/4.3 ship OpenCV 3.3.1).
// A planar target seen in perspective has two locally optimal poses (the target
// tilted one way or the mirrored way about the line of sight). Both are returned,
// each refined with Levenberg-Marquardt (SOLVEPNP_ITERATIVE with a guess), as
// T_cam_target with their RMS error in normalized units, best first.
//
// Method:
//   1. Plane frame: fit a frame to the target points (centroid + SVD of the centred points). Its x/y
//      axes span the plane and z is the normal, so every point has 2D plane coordinates q_i. This
//      lets the solver accept any planar point set (a single tag, an AprilGrid, coplanar map tags),
//      not just points with z = 0.
//   2. Homography: H maps plane coordinates (q, 1) to normalized image points. For a calibrated
//      camera H = lambda [r1 r2 t], where r1, r2 are the first two columns of R_cam_plane and t is
//      the plane origin in the camera frame. Normalizing |r1|, |r2| to 1 gives lambda, the sign of
//      lambda is chosen so the target is in front of the camera (t_z > 0), r3 = r1 x r2, and the
//      resulting matrix is projected onto SO(3) with an SVD.
//   3. Mirrored candidate: a small or distant planar target is close to an affine view, where the
//      plane tilted by +a and by -a with respect to the line of sight produce nearly the same image
//      (the well-known planar pose ambiguity that IPPE also returns). The second start is built by
//      reflecting the plane normal about the viewing direction d to the target and rotating the
//      first solution by the minimal rotation Q that takes the old normal onto the reflected one.
//   4. Both starts (converted back to T_cam_target) are refined by solvePnP ITERATIVE, OpenCV's
//      Levenberg-Marquardt minimization of the reprojection error, here with K = I and no
//      distortion because the image points are already normalized. Solutions that end up behind
//      the camera are dropped.
// Inputs: obj = target points in the target frame (m), at least 4 and coplanar (relative tolerance
// 1e-6); nrm = matching undistorted normalized image points (CameraModel::undistort). Returns 0 to
// 2 candidates; empty if the points are too few, collinear, not planar, or the homography fails.
// The caller decides which candidate to use (usually the lowest error, sometimes by checking other
// tags in the same frame).
struct PlanarCandidate { Pose T; double err; };
inline std::vector<PlanarCandidate> planar_pose_candidates(const std::vector<cv::Point3d>& obj,
                                                           const std::vector<cv::Point2d>& nrm) {
  std::vector<PlanarCandidate> out;
  const size_t n = obj.size();
  if (n < 4 || nrm.size() != n) return out;
  // plane frame of the target points
  // Rows of vt are the principal directions of the centred points: the two largest span the plane,
  // the smallest (singular value w(2), close to zero for planar points) is the normal.
  cv::Vec3d c(0, 0, 0);
  for (const auto& p : obj) c += cv::Vec3d(p.x, p.y, p.z);
  c *= 1.0 / n;
  cv::Mat A(static_cast<int>(n), 3, CV_64F);
  for (size_t i = 0; i < n; ++i) {
    A.at<double>(static_cast<int>(i), 0) = obj[i].x - c[0];
    A.at<double>(static_cast<int>(i), 1) = obj[i].y - c[1];
    A.at<double>(static_cast<int>(i), 2) = obj[i].z - c[2];
  }
  cv::Mat w, u, vt;
  cv::SVD::compute(A, w, u, vt);
  if (w.at<double>(1) < 1e-9 || w.at<double>(2) > 1e-6 * w.at<double>(0)) return out;  // degenerate or not planar
  cv::Matx33d Rp;  // columns: plane axes in target coordinates
  for (int k = 0; k < 3; ++k)
    for (int j = 0; j < 3; ++j) Rp(k, j) = vt.at<double>(j, k);
  if (cv::determinant(Rp) < 0)
    for (int k = 0; k < 3; ++k) Rp(k, 2) = -Rp(k, 2);  // make the plane frame right-handed
  // T_target_plane maps plane-frame coordinates to target coordinates.
  const Pose T_target_plane(Rp, c);
  // 2D plane coordinates of the points (the third coordinate is ~0 by construction).
  std::vector<cv::Point2d> q(n);
  for (size_t i = 0; i < n; ++i) {
    const cv::Vec3d l = Rp.t() * (cv::Vec3d(obj[i].x, obj[i].y, obj[i].z) - c);
    q[i] = cv::Point2d(l[0], l[1]);
  }
  // Plain least-squares homography (method 0, no RANSAC: the correspondences are trusted).
  cv::Mat H = cv::findHomography(q, nrm, 0);
  if (H.empty()) return out;
  // Columns of H: h1, h2 ~ lambda^-1 r1, r2 and h3 ~ lambda^-1 t (H is only known up to scale).
  const cv::Vec3d h1(H.at<double>(0, 0), H.at<double>(1, 0), H.at<double>(2, 0));
  const cv::Vec3d h2(H.at<double>(0, 1), H.at<double>(1, 1), H.at<double>(2, 1));
  const cv::Vec3d h3(H.at<double>(0, 2), H.at<double>(1, 2), H.at<double>(2, 2));
  // Scale from the mean norm of the two rotation columns (both should be unit vectors).
  double lam = 2.0 / (cv::norm(h1) + cv::norm(h2));
  if (h3[2] * lam < 0) lam = -lam;  // target in front of the camera
  const cv::Vec3d r1 = h1 * lam, r2 = h2 * lam, r3 = r1.cross(r2);
  // R0 = [r1 r2 r3] as columns: approximate R_cam_plane (plane axes expressed in the camera frame).
  cv::Matx33d R0(r1[0], r2[0], r3[0], r1[1], r2[1], r3[1], r1[2], r2[2], r3[2]);
  // With noise r1 and r2 are not exactly orthonormal: replace R0 by the closest rotation in the
  // Frobenius sense, U V^T of its SVD.
  {
    cv::Mat w2, u2, vt2;
    cv::SVD::compute(cv::Mat(R0), w2, u2, vt2);
    cv::Mat Rm = u2 * vt2;
    if (cv::determinant(Rm) < 0) Rm = -Rm;  // cannot happen for a proper homography, kept for safety
    // Rm is a freshly allocated, continuous 3x3 CV_64F matrix, so its data is 9 row-major doubles.
    R0 = cv::Matx33d(reinterpret_cast<double*>(Rm.data));
  }
  const cv::Vec3d t0 = h3 * lam;  // plane origin (target centroid) in the camera frame
  // mirrored candidate: plane normal reflected about the line of sight to the target
  // nrm0 = plane normal in the camera frame (third column of R_cam_plane), d = unit viewing direction
  // to the target centre. Reflection of a vector v about the line d: 2 (v.d) d - v. Q is the
  // rotation about axis nrm0 x nrm1 by the angle between them (atan2 of sine and cosine), applied on
  // the camera side so the plane keeps its centre t0 and only its tilt flips. When the target is
  // viewed head-on the two normals coincide, Q stays the identity and both starts are the same.
  const cv::Vec3d nrm0(R0(0, 2), R0(1, 2), R0(2, 2));
  const cv::Vec3d d = t0 * (1.0 / std::max(cv::norm(t0), 1e-12));
  const cv::Vec3d nrm1 = 2.0 * nrm0.dot(d) * d - nrm0;
  cv::Vec3d axis = nrm0.cross(nrm1);
  cv::Matx33d Q = cv::Matx33d::eye();
  const double s = cv::norm(axis);
  if (s > 1e-9) {
    const double ang = std::atan2(s, nrm0.dot(nrm1));
    cv::Rodrigues(axis * (ang / s), Q);
  }
  // T_cam_target = T_cam_plane * T_plane_target for the direct and the mirrored solution.
  const std::vector<Pose> starts = {Pose(R0, t0) * T_target_plane.inverse(), Pose(Q * R0, t0) * T_target_plane.inverse()};
  const cv::Matx33d I = cv::Matx33d::eye();
  const std::vector<double> nodist;
  for (const auto& st : starts) {
    // LM refinement from the given start (useExtrinsicGuess = true). Each start usually converges
    // to its own local minimum, which is the point of seeding both.
    cv::Vec3d rv = st.rvec(), tv = st.t;
    if (!cv::solvePnP(obj, nrm, I, nodist, rv, tv, true, cv::SOLVEPNP_ITERATIVE)) continue;
    const Pose T = Pose::from_rvec_tvec(rv, tv);
    if (T.t[2] <= 0) continue;  // target origin behind the camera: not a physical solution
    // RMS reprojection error in normalized image units (multiply by the focal length for pixels).
    double e = 0;
    for (size_t i = 0; i < n; ++i) {
      const cv::Vec3d pc = T * cv::Vec3d(obj[i].x, obj[i].y, obj[i].z);
      e += std::pow(pc[0] / pc[2] - nrm[i].x, 2) + std::pow(pc[1] / pc[2] - nrm[i].y, 2);
    }
    out.push_back({T, std::sqrt(e / n)});
  }
  std::sort(out.begin(), out.end(), [](const PlanarCandidate& a, const PlanarCandidate& b) { return a.err < b.err; });
  return out;
}
}  // namespace detail

// Solve the pose of one camera frame from all detected map tags.
// Inputs: the camera intrinsics, the raw detections of one image (pixel corners), the world tag map
// and the thresholds. Output: T_world_cam (camera optical frame in the world frame) with a 6x6
// world-frame covariance, or ok = false with a reason ("no map tags", "single tag too small",
// "PnP failed", "reprojection error too large", "all tags rejected").
//
// Algorithm (multi-tag PnP with outlier rejection):
//   1. Keep detections whose id is in the map and whose apparent size is at least min_tag_px. A lone
//      tag must be at least single_tag_min_px, since the planar ambiguity of one small tag can give a
//      pose with a large tilt error that still reprojects well.
//   2. Every corner of every kept tag becomes a 3D world point (T_world_tag * tag corner) paired with
//      its pixel. The pixels are undistorted to normalized coordinates once.
//   3. Initial guess: for every tag, both planar candidates (detail::planar_pose_candidates) are
//      turned into a camera pose T_cam_world = T_cam_tag * T_tag_world and scored by the reprojection
//      RMS of ALL corners of all tags. Using the other tags to pick the candidate resolves the
//      single-tag mirror ambiguity whenever more than one tag is visible.
//   4. Joint refinement: Levenberg-Marquardt (solvePnP ITERATIVE with K = I on normalized points)
//      on all corners.
//   5. Outlier rejection: the tag with the largest per-tag RMS is removed if it exceeds
//      outlier_tag_px and the solve restarts (at most 8 passes). Typical causes are a tag that moved
//      since the survey or a misdetected corner.
//   6. Accept if the total RMS is below max_rms_px, then compute the covariance (see below).
// Detections removed at any stage are listed in res.rejected.
inline CameraPoseResult solve_camera_pose(const CameraModel& cam, const std::vector<Detection>& dets,
                                          const TagMap& map, const SolveOptions& o = SolveOptions()) {
  CameraPoseResult res;
  // One usable tag: map entry, detected pixel corners (tag_corners order) and apparent size (px).
  struct Item { int id; const TagEntry* e; std::array<cv::Point2d, 4> px; double side; };
  std::vector<Item> items;
  for (const auto& d : dets) {
    const TagEntry* e = map.find(d.id);
    if (!e || d.side_px() < o.min_tag_px) { res.rejected.push_back(d.id); continue; }
    items.push_back({d.id, e, d.corners, d.side_px()});
  }
  if (items.empty()) { res.reason = "no map tags"; return res; }
  if (items.size() == 1 && items[0].side < o.single_tag_min_px) {
    res.reason = "single tag too small";
    res.rejected.push_back(items[0].id);
    return res;
  }
  const cv::Matx33d I = cv::Matx33d::eye();
  const std::vector<double> nodist;
  // Each pass solves with the current tag set; a pass that drops an outlier tag `continue`s with one
  // tag fewer, any other outcome returns.
  for (int pass = 0; pass < 8 && !items.empty(); ++pass) {
    // obj[4 i + k] / px[4 i + k]: world position / detected pixel of corner k of items[i].
    std::vector<cv::Point3d> obj;
    std::vector<cv::Point2d> px;
    for (const auto& it : items)
      for (int k = 0; k < 4; ++k) {
        const auto c = tag_corners(it.e->size)[k];
        obj.push_back(cv::Point3d(it.e->T_world_tag * cv::Vec3d(c.x, c.y, c.z)));
        px.push_back(it.px[k]);
      }
    const auto nrm = cam.undistort(px);
    // candidates: both planar solutions of each tag, scored on all corners
    // (single-tag PnP in the tag frame, then T_cam_world = T_cam_tag * T_tag_world; the score is the
    // full pixel reprojection through the real lens model).
    double best = 1e18;
    Pose best_cw;
    for (const auto& it : items) {
      std::vector<cv::Point3d> to;
      std::vector<cv::Point2d> tn;
      std::vector<cv::Point2d> tpx(it.px.begin(), it.px.end());
      const auto tnrm = cam.undistort(tpx);
      for (int k = 0; k < 4; ++k) { to.push_back(tag_corners(it.e->size)[k]); tn.push_back(tnrm[k]); }
      for (const auto& cand : detail::planar_pose_candidates(to, tn)) {
        // cand.T is T_cam_tag; T_cam_world = T_cam_tag * T_tag_world = cand.T * T_world_tag^-1.
        const Pose T_cw = cand.T * it.e->T_world_tag.inverse();
        const double e = detail::rms_px(cam, obj, px, T_cw);
        if (e < best) { best = e; best_cw = T_cw; }
      }
    }
    if (best >= 1e17) { res.reason = "PnP failed"; return res; }
    // joint refinement on all corners
    // LM on normalized coordinates (K = I, no distortion), started from the best candidate. The
    // return value is not checked: if LM fails, rv / tv keep the start values, which already passed
    // the scoring above.
    cv::Vec3d rv = best_cw.rvec(), tv = best_cw.t;
    cv::solvePnP(obj, nrm, I, nodist, rv, tv, true, cv::SOLVEPNP_ITERATIVE);
    // T_cw = T_cam_world (solvePnP returns the transform from the object (world) frame to the camera).
    // Note: LM minimizes the error in normalized units, which equals the pixel error divided by the
    // focal length only near the image centre; the acceptance tests below use true pixel errors.
    Pose T_cw = Pose::from_rvec_tvec(rv, tv);
    std::vector<double> per;
    const double rms = detail::rms_px(cam, obj, px, T_cw, &per);
    // worst tag
    // Per-tag RMS over its 4 corners (px), from the per-corner errors of the joint solution.
    int worst = -1;
    double worst_e = 0;
    for (size_t i = 0; i < items.size(); ++i) {
      double s = 0;
      for (int k = 0; k < 4; ++k) s += per[4 * i + k] * per[4 * i + k];
      const double e = std::sqrt(s / 4);
      if (e > worst_e) { worst_e = e; worst = static_cast<int>(i); }
    }
    // A single remaining tag is never dropped as an outlier (nothing to compare it with); it is
    // judged by max_rms_px only.
    if (items.size() > 1 && worst_e > o.outlier_tag_px) {
      res.rejected.push_back(items[worst].id);
      items.erase(items.begin() + worst);
      continue;
    }
    if (rms > o.max_rms_px) { res.reason = "reprojection error too large"; res.rms_px = rms; return res; }
    // Outlier removal may have left a single small tag: apply the single-tag size rule again.
    if (items.size() == 1 && items[0].side < o.single_tag_min_px) { res.reason = "single tag too small"; return res; }
    res.ok = true;
    res.T_world_cam = T_cw.inverse();
    res.rms_px = rms;
    // Mean camera-to-tag-centre distance (T_cw * tag origin = tag centre in the camera frame).
    double dist = 0;
    for (const auto& it : items) {
      res.tag_ids.push_back(it.id);
      dist += cv::norm(T_cw * it.e->T_world_tag.t);
    }
    res.mean_distance = dist / items.size();
    // Covariance: Gauss-Newton covariance with the corner noise taken as the larger of the assumed
    // pixel_sigma and the observed RMS (so a poor fit widens the covariance), converted from pixels
    // to normalized units with the focal length. It is then multiplied by corner_correlation, since
    // treating the 4 corners of a tag as independent would overstate the information, and finally
    // the diagonal is clamped from below: position by max(min_position_sigma, distance_sigma *
    // distance) to cover map and calibration errors that grow with range, rotation by
    // min_rotation_sigma. Only the diagonal is clamped, so the correlations from J^T J are kept.
    // sigma_n: per-coordinate noise in normalized image units (px / focal length in px).
    const double sigma_n = std::max(o.pixel_sigma, rms) / cam.focal();
    res.cov = detail::pose_covariance(obj, res.T_world_cam, sigma_n) * std::max(1.0, o.corner_correlation);
    const double pos_floor = std::max(o.min_position_sigma, o.distance_sigma * res.mean_distance);
    for (int k = 0; k < 3; ++k) {
      res.cov(k, k) = std::max(res.cov(k, k), pos_floor * pos_floor);
      res.cov(k + 3, k + 3) = std::max(res.cov(k + 3, k + 3), o.min_rotation_sigma * o.min_rotation_sigma);
    }
    return res;
  }
  res.reason = "all tags rejected";
  return res;
}

// Body pose and covariance from a camera pose and the body->camera extrinsics T_body_cam.
// T_body_cam is the camera optical frame expressed in the body frame (from the extrinsic
// calibration). Output: T_world_body = T_world_cam * T_cam_body, and cov_body, the 6x6 world-frame
// [pos, rot] covariance of T_world_body (same left-perturbation convention as cov_cam). The
// extrinsics are treated as exact (their uncertainty is not added).
//
// Lever-arm effect: the body origin sits at a fixed offset (the lever arm, in world coordinates
// lever = p_body - p_cam = R_wc t_cb) from the camera. A small world-side rotation d_rot of the rigid
// camera+body assembly about the camera origin moves the body origin by d_rot x lever, so camera
// orientation uncertainty becomes extra body position uncertainty that grows with the camera-to-body
// distance. With the 6-vector [d_pos, d_rot]:
//   d_pos_body = d_pos_cam + d_rot x lever = d_pos_cam - [lever]x d_rot,   d_rot_body = d_rot
// so J = [[I, -[lever]x], [0, I]] and cov_body = J cov_cam J^T.
inline void camera_to_body(const Pose& T_world_cam, const cv::Matx66d& cov_cam, const Pose& T_body_cam,
                           Pose& T_world_body, cv::Matx66d& cov_body) {
  T_world_body = T_world_cam * T_body_cam.inverse();
  // body position = cam position + R_wc * t_cb, t_cb = -R_bc^T t_bc; a world-side rotation
  // perturbation moves it by -[R_wc t_cb]x d_rot; rotation perturbation is shared.
  // (t_cb is the body origin in the camera frame, so R_wc * t_cb is the lever arm in world axes.)
  const cv::Vec3d lever = T_world_body.t - T_world_cam.t;
  // J (6x6) = [[I, -[lever]x], [0, I]]; only the top-right 3x3 block differs from the identity,
  // since d_rot x lever = -lever x d_rot = -[lever]x d_rot.
  cv::Matx66d J = cv::Matx66d::eye();
  const cv::Matx33d S = skew(lever) * -1.0;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) J(r, 3 + c) = S(r, c);
  cov_body = J * cov_cam * J.t();
}

// Pose of the target (board or single tag) in the camera frame: T_cam_target.
// obj: planar target points in the target frame (m), px: matching raw pixels. Picks the planar
// candidate with the lowest pixel reprojection RMS (returned in *rms, px). Returns false with fewer
// than 4 points, mismatched sizes, or when no candidate is found. For a single small tag the choice
// between the two mirrored candidates can be wrong when their errors are close.
inline bool solve_target_pose(const CameraModel& cam, const std::vector<cv::Point3d>& obj,
                              const std::vector<cv::Point2d>& px, Pose& T_cam_target, double* rms = nullptr,
                              bool square = false) {
  if (obj.size() < 4 || obj.size() != px.size()) return false;
  (void)square;  // kept for API compatibility: squares and boards use the same planar solver
  const auto nrm = cam.undistort(px);
  const auto cands = detail::planar_pose_candidates(obj, nrm);
  if (cands.empty()) return false;
  double best = 1e18;
  for (const auto& c : cands) {
    const double e = detail::rms_px(cam, obj, px, c.T);
    if (e < best) { best = e; T_cam_target = c.T; }
  }
  if (rms) *rms = best;
  return true;
}

}  // namespace qd2v
