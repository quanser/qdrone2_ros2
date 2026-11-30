// =============================================================================
// qd2_tag_viz.hpp
//
// Per-detection quality and debug drawing for the AprilTag nodes.
//
// Quality of one detection (one tag in one image):
//   side_px     tag edge in the image (px)
//   margin      AprilTag decision margin (how clearly the bits were read; > 60 is
//               clear, < 30 is close to a misread)
//   hamming     corrected bit errors (0 is best)
//   rms_px      how well the 4 corners fit a flat square of the known size seen
//               through the calibrated lens (blur, bent tag, wrong intrinsics or
//               wrong lens model all raise it)
//   ambiguity   error of the mirrored orientation / error of the best one; close
//               to 1 means the tag orientation cannot be told apart (small, far,
//               or seen head-on)
//   distance_m  camera to tag centre
//   view_deg    angle between the line of sight and the tag normal (0 = head-on)
// Grade: GOOD, MARGINAL, BAD, or IGNORED (size unknown: not in the map and no
// default size), with the reason.
//
// ROS independent.
// =============================================================================
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "qdrone2_vision/qd2_vision.hpp"

namespace qd2v {

// Ordered from best to worst: tag_quality() only ever moves a grade upwards (worse), so the final
// grade is the worst condition found. IGNORED is set directly (it is not a quality judgement).
enum class TagGrade { GOOD = 0, MARGINAL = 1, BAD = 2, IGNORED = 3 };

// Thresholds of tag_quality(). Pixel values refer to the raw image, rms values are px.
struct QualityLimits {
  double min_tag_px = 15.0;        // BAD below, graded as "tiny" (display only: the solver applies its own
                                   // min_tag_px, set to the same value by the mapping node)
  double single_tag_min_px = 40.0; // MARGINAL below (alone it gives no pose)
  double margin_bad = 30.0, margin_marginal = 60.0;  // decision margin: BAD below / MARGINAL below
  double rms_bad = 1.5, rms_marginal = 0.8;          // single-tag corner fit RMS (px): BAD / MARGINAL above
  double view_marginal_deg = 65.0;                   // MARGINAL when seen more obliquely than this
  double ambiguity_marginal = 2.0;                   // MARGINAL when the error ratio is below this
};

// Quality figures of one detection (see the file header for their meaning) and the resulting grade.
struct TagQuality {
  int id = -1;
  double side_px = 0, margin = 0;
  int hamming = 0;
  double size_m = 0;   // tag size used for the single-tag pose (m), 0 = unknown
  // rms_px = -1 means no pose could be computed (or none was attempted: weak / unknown size).
  double rms_px = -1, ambiguity = 0, distance_m = 0, view_deg = 0;
  bool weak = false;  // dropped by the detector (bit errors / decision margin)
  TagGrade grade = TagGrade::GOOD;
  std::string issue;  // main reason for a non-GOOD grade
  std::string code;   // short form of the issue for tables: small, margin, fit, angle, ambig, bits, tiny, weak, size?
};

inline const char* grade_name(TagGrade g) {
  switch (g) {
    case TagGrade::GOOD: return "GOOD";
    case TagGrade::MARGINAL: return "MARGINAL";
    case TagGrade::BAD: return "BAD";
    default: return "IGNORED";
  }
}

// Drawing colour per grade: green, orange, red, grey.
inline cv::Scalar grade_color(TagGrade g) {  // BGR
  switch (g) {
    case TagGrade::GOOD: return cv::Scalar(60, 200, 60);
    case TagGrade::MARGINAL: return cv::Scalar(0, 200, 255);
    case TagGrade::BAD: return cv::Scalar(40, 40, 230);
    default: return cv::Scalar(170, 170, 170);
  }
}

// alone: the only usable tag in the image (then a small tag gives no pose by itself)
// Grades one detection on its own, independent of the map pose of the tag: cam = intrinsics of the
// image, size_m = black square edge (m, from the map or the default size; <= 0 gives IGNORED),
// weak = the detection was rejected by the detector (graded BAD without further checks).
// The geometric figures come from a single-tag pose with both planar candidates
// (detail::planar_pose_candidates), each scored in pixels through the real lens model.
inline TagQuality tag_quality(const CameraModel& cam, const Detection& d, double size_m, const QualityLimits& L,
                              bool weak = false, bool alone = true) {
  TagQuality q;
  q.id = d.id;
  q.side_px = d.side_px();
  q.margin = d.margin;
  q.hamming = d.hamming;
  q.size_m = size_m;
  q.weak = weak;
  // Raise the grade to g (never lower it) and record why. With equal grades the first reason found
  // is kept, so the checks below are ordered by importance.
  auto worse = [&](TagGrade g, const std::string& why, const char* code) {
    if (static_cast<int>(g) > static_cast<int>(q.grade)) { q.grade = g; q.issue = why; q.code = code; }
  };
  if (weak) {
    worse(TagGrade::BAD, "rejected by the detector (weak decode)", "weak");
    return q;
  }
  if (size_m <= 0) {
    q.grade = TagGrade::IGNORED;
    q.issue = "size unknown (not in the map, no default size)";
    q.code = "size?";
    return q;
  }
  // pose of this tag alone: corner consistency, orientation ambiguity, distance, angle
  const auto c = tag_corners(size_m);
  std::vector<cv::Point3d> obj(c.begin(), c.end());
  std::vector<cv::Point2d> px(d.corners.begin(), d.corners.end());
  // The candidates are computed from undistorted normalized coordinates (x/z, y/z of the
  // optical frame) and then scored in raw pixels by re-projecting the 3D corners through the
  // full lens model (detail::rms_px), so the RMS is comparable to the detector's pixel noise.
  // Four corners and six pose parameters leave 2 degrees of freedom, so a non-zero RMS mostly
  // reflects a non-square image of the tag (blur, bending, wrong intrinsics or size).
  const auto cands = detail::planar_pose_candidates(obj, cam.undistort(px));
  std::vector<double> err;
  std::vector<Pose> poses;
  for (const auto& cd : cands) {
    err.push_back(detail::rms_px(cam, obj, px, cd.T));
    poses.push_back(cd.T);
  }
  if (!err.empty()) {
    const size_t b = std::min_element(err.begin(), err.end()) - err.begin();
    q.rms_px = err[b];
    // Ambiguity ratio = error of the other candidate / error of the best one. The best error is
    // floored at 0.05 px so a near-perfect fit does not produce a huge ratio from noise. With only
    // one candidate (the other failed or was behind the camera) the orientation is unambiguous: 99.
    // (err[1 - b] assumes at most two candidates, which is what planar_pose_candidates returns)
    q.ambiguity = err.size() > 1 ? err[1 - b] / std::max(err[b], 0.05) : 99.0;
    const Pose& T = poses[b];  // T_cam_tag
    // T.t is the tag centre in the optical frame, so its norm is the camera-to-centre range (m)
    q.distance_m = cv::norm(T.t);
    // Viewing angle: angle between the tag normal (tag z axis in the camera frame) and the line of
    // sight to the tag centre; the absolute value of the cosine makes it independent of the sign.
    // n = R_cam_tag * e_z is the tag normal in the optical frame (third column of R);
    // view_deg = acos(|n . t / |t||) in degrees, 0 when the camera looks straight at the tag.
    const cv::Vec3d n = T.R * cv::Vec3d(0, 0, 1);
    q.view_deg = std::acos(std::min(1.0, std::fabs(n.dot(T.t * (1.0 / std::max(q.distance_m, 1e-9)))))) * 180 / M_PI;
  }
  // BAD conditions first, then MARGINAL ones (see `worse`).
  if (q.side_px < L.min_tag_px) worse(TagGrade::BAD, "too small (< " + std::to_string(int(L.min_tag_px)) + " px)", "tiny");
  if (q.margin < L.margin_bad) worse(TagGrade::BAD, "weak decode (margin)", "margin");
  if (q.rms_px > L.rms_bad) worse(TagGrade::BAD, "corners do not fit (blur, bent tag, intrinsics or tag size)", "fit");
  if (q.rms_px < 0) worse(TagGrade::BAD, "no pose", "fit");
  if (alone && q.side_px < L.single_tag_min_px) worse(TagGrade::MARGINAL, "small and alone: needs another tag in the image", "small");
  if (q.margin < L.margin_marginal) worse(TagGrade::MARGINAL, "low decision margin", "margin");
  if (q.hamming > 0) worse(TagGrade::MARGINAL, "bit errors corrected", "bits");
  if (q.rms_px > L.rms_marginal) {
    char t[64];
    std::snprintf(t, sizeof(t), "corner fit above %.1f px", L.rms_marginal);
    worse(TagGrade::MARGINAL, t, "fit");
  }
  if (q.view_deg > L.view_marginal_deg) worse(TagGrade::MARGINAL, "seen at a steep angle", "angle");
  // ambiguity is 0 when no pose was computed; that case was already graded BAD above
  if (q.ambiguity > 0 && q.ambiguity < L.ambiguity_marginal) worse(TagGrade::MARGINAL, "orientation ambiguous", "ambig");
  return q;
}

// Draws one camera image with its detections, scaled to `width`.
// header: text for the top bar (camera, rates, keyframe decision).
// footer: text for an optional bottom bar (omitted when empty). gray: the CV_8UC1 camera image;
// dets / qual: parallel lists (qual[i] grades dets[i]), detection coordinates in raw image pixels.
// Returns a BGR image `width` pixels wide with the aspect ratio kept. Each tag outline is drawn in
// its grade colour (thin for weak detections) with a dot on its top-left corner, so the tag
// orientation is visible. Labels: "id grade: code" and a line of figures (size px, margin, corner
// fit px, distance m, viewing angle deg); when space is short only the id is drawn.
// Text sizes scale with `width` (font scale fs, line height lh).
inline cv::Mat draw_camera_tile(const cv::Mat& gray, const std::vector<Detection>& dets,
                                const std::vector<TagQuality>& qual, const std::string& header,
                                const std::string& footer, int width) {
  // s: display scale (tile px per raw image px); every raw coordinate is multiplied by it.
  // INTER_AREA averages source pixels, which avoids aliasing when shrinking. The input must be
  // single channel (COLOR_GRAY2BGR below).
  const double s = static_cast<double>(width) / std::max(1, gray.cols);
  cv::Mat img;
  cv::resize(gray, img, cv::Size(width, std::max(1, static_cast<int>(std::round(gray.rows * s)))), 0, 0, cv::INTER_AREA);
  cv::cvtColor(img, img, cv::COLOR_GRAY2BGR);
  // fs = 0.4 gives 15 px lines and 22 px bars; everything scales linearly from there, with a
  // floor of 0.33 so text stays legible on small tiles.
  const double fs = std::max(0.33, width / 1300.0);
  const int lh = static_cast<int>(std::round(15 * fs / 0.4));
  std::vector<cv::Rect> used;  // label boxes already drawn (to avoid overlapping text)
  auto free_at = [&](const cv::Rect& r) {
    for (const auto& u : used)
      if ((u & r).area() > 0) return false;
    return true;
  };
  // larger tags first, so their labels get the space
  std::vector<size_t> order(std::min(dets.size(), qual.size()));
  for (size_t i = 0; i < order.size(); ++i) order[i] = i;
  std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return dets[a].side_px() > dets[b].side_px(); });
  for (size_t i : order) {
    const auto& d = dets[i];
    const auto& q = qual[i];
    const cv::Scalar col = grade_color(q.grade);
    std::vector<cv::Point> poly;
    for (const auto& c : d.corners) poly.push_back(cv::Point(static_cast<int>(c.x * s), static_cast<int>(c.y * s)));
    cv::polylines(img, poly, true, col, q.weak ? 1 : 2, cv::LINE_AA);
    cv::circle(img, poly[0], 2, col, -1, cv::LINE_AA);  // top-left corner of the tag
  }
  // Labels in a second pass so no outline is drawn over a label. Each label starts just right of the
  // tag (centre + half the tag size).
  for (size_t i : order) {
    const auto& d = dets[i];
    const auto& q = qual[i];
    const cv::Scalar col = grade_color(q.grade);
    const int half = static_cast<int>(d.side_px() * s / 2);
    const cv::Point org(static_cast<int>(d.center.x * s) + half + 3, static_cast<int>(d.center.y * s) - 2);
    char l1[64], l2[96];
    std::snprintf(l1, sizeof(l1), "%d %s%s%s", d.id, q.weak ? "weak" : grade_name(q.grade), q.code.empty() ? "" : ": ",
                  q.code.c_str());
    if (q.rms_px >= 0)
      std::snprintf(l2, sizeof(l2), "%.0fpx m%.0f e%.2f %.1fm %.0fdeg", q.side_px, q.margin, q.rms_px, q.distance_m, q.view_deg);
    else
      std::snprintf(l2, sizeof(l2), "%.0fpx m%.0f", q.side_px, q.margin);
    int base = 0;
    const cv::Size s1 = cv::getTextSize(l1, cv::FONT_HERSHEY_SIMPLEX, fs, 1, &base);
    const cv::Size s2 = cv::getTextSize(l2, cv::FONT_HERSHEY_SIMPLEX, fs, 1, &base);
    // Candidate label boxes (putText's origin is the text baseline, so the box starts s1.height
    // above it): two lines, or the id alone. Greedy placement: the first box that does not
    // overlap an earlier label wins; if neither fits, the tag gets no label.
    const cv::Rect full(org.x, org.y - s1.height, std::max(s1.width, s2.width), s1.height + lh + 2);
    const cv::Rect id_only(org.x, org.y - s1.height, cv::getTextSize(std::to_string(d.id), cv::FONT_HERSHEY_SIMPLEX, fs, 1, &base).width,
                           s1.height + 2);
    std::vector<std::string> lines;
    if (free_at(full)) {
      lines = {l1, l2};
      used.push_back(full);
    } else if (free_at(id_only)) {
      lines = {std::to_string(d.id)};  // crowded: id only (all values are in the table)
      used.push_back(id_only);
    }
    // Black 3 px outline under the coloured text keeps it readable on any background.
    for (size_t k = 0; k < lines.size(); ++k) {
      const cv::Point p(org.x, org.y + static_cast<int>(k) * lh);
      cv::putText(img, lines[k], p, cv::FONT_HERSHEY_SIMPLEX, fs, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
      cv::putText(img, lines[k], p, cv::FONT_HERSHEY_SIMPLEX, fs, col, 1, cv::LINE_AA);
    }
  }
  const int bar = static_cast<int>(22 * fs / 0.4);
  cv::rectangle(img, cv::Rect(0, 0, img.cols, bar), cv::Scalar(30, 30, 30), -1);
  cv::putText(img, header, cv::Point(6, bar - 7), cv::FONT_HERSHEY_SIMPLEX, fs, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
  if (!footer.empty()) {
    cv::rectangle(img, cv::Rect(0, img.rows - bar, img.cols, bar), cv::Scalar(30, 30, 30), -1);
    cv::putText(img, footer, cv::Point(6, img.rows - 7), cv::FONT_HERSHEY_SIMPLEX, fs, cv::Scalar(220, 220, 220), 1,
                cv::LINE_AA);
  }
  return img;
}

// Tiles side by side in rows of `cols`, padded to a common size.
// Tiles must be CV_8UC3 (as returned by draw_camera_tile); each is placed at the top-left of its cell
// and the rest of the cell is dark grey. Empty tiles leave their cell blank. cols < 1 is treated as 1.
inline cv::Mat mosaic(const std::vector<cv::Mat>& tiles, int cols) {
  if (tiles.empty()) return cv::Mat();
  cols = std::max(1, cols);
  int tw = 0, th = 0;
  for (const auto& t : tiles) { tw = std::max(tw, t.cols); th = std::max(th, t.rows); }
  const int n = static_cast<int>(tiles.size());
  // ceil(n / cols) rows; tile i goes to row i / cols, column i % cols
  const int rows = (n + cols - 1) / cols;
  cv::Mat out(rows * th, std::min(n, cols) * tw, CV_8UC3, cv::Scalar(45, 45, 45));
  for (int i = 0; i < n; ++i) {
    if (tiles[i].empty()) continue;
    tiles[i].copyTo(out(cv::Rect((i % cols) * tw, (i / cols) * th, tiles[i].cols, tiles[i].rows)));
  }
  return out;
}

}  // namespace qd2v
