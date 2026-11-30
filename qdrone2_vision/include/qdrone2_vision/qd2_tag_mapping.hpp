// =============================================================================
// qd2_tag_mapping.hpp
//
// AprilTag map from images alone (no motion capture): bundle adjustment of all
// tag poses and all camera keyframe poses.
//
//   Unknowns  T_world_tag for every tag that is not an anchor,
//             one pose per pose node: a keyframe (one camera image), or, with the
//             camera rig (MappingRig), one body pose shared by the images that
//             several cameras took at the same moment (T_world_cam = T_world_body
//             * T_body_camera from cameras.yaml)
//   Residual  projection of the 4 tag corners minus the detected corners (px)
//   Gauge     anchor tags with fixed poses (at least one); the scale comes from
//             the printed tag sizes
//
// Without the rig the cameras need no extrinsics: every image has its own pose,
// and a tag is connected to the map only through images that also show mapped
// tags. With the rig, simultaneous images of different cameras are tied together
// by the measured extrinsics, so tags seen by one camera (floor, downward camera)
// are connected to tags seen by another (walls, RealSense) at the same moment.
// The solver is Levenberg-Marquardt with a Huber loss; the
// keyframe poses are eliminated with the Schur complement so the linear system
// only has 6 x (number of tags) unknowns.
//
// Pipeline of build_tag_map():
//   1. pose nodes      group keyframes into unknown poses (one per image, or one per rig frame)
//   2. observations    one Obs per (keyframe, tag) with the 4 detected corners
//   3. initialization  grow outwards from the anchors: solve node poses from mapped tags,
//                      then add new tags seen from solved nodes, repeat until nothing changes
//   4. LM solve        two passes; outlier observations are dropped between them
//   5. statistics      RMS per tag and per camera, tag covariance from the reduced information
//
// Frames: world = tag map frame (defined by the anchors), camera = OpenCV optical
// (x right, y down, z forward), body = x forward, y left, z up. T_a_b maps points
// of frame b into frame a. Perturbations are 6-vectors [d_pos (m), d_rot (rad)]
// applied on the world side (Pose::perturbed).
//
// ROS independent and single threaded: the caller owns all data passed in. Used by
// qdrone2_tag_mapping.
//
// The problem in one equation. For observation o (tag t seen in keyframe k of camera c,
// whose pose node is n):
//   T_world_cam = T_world_node(n) * T_node_cam(k)          (T_node_cam = T_body_cam or I)
//   P_world[q]  = T_world_tag(t) * corner_q(size_t)         (q = 0..3, tag_corners order)
//   p_cam[q]    = R_wc^T * (P_world[q] - t_wc)              (world -> optical frame)
//   u[q]        = project_c(p_cam[q])                       (pinhole + lens model, px)
//   r_o         = [u[0] - z[0], ..., u[3] - z[3]]           (8-vector, z = detected corners)
// and the solver minimizes sum_o sum_q rho(|r_o,q|) / sigma^2 over all free tag poses and
// all node poses, where rho is the Huber function of the 2D corner error (see total_cost).
// =============================================================================
#pragma once

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "qdrone2_vision/qd2_vision.hpp"

namespace qd2v {

// One camera image with its tag detections. Only the corners are kept (no pixels), so a
// keyframe log of a whole session is small and can be re-solved offline.
struct MapKeyframe {
  int camera = 0;  // index into the camera list
  double stamp = 0;  // s, image time (ROS time of the image header)
  std::vector<Detection> dets;
  int group = -1;  // rig frame: keyframes of different cameras with the same group share one body pose (-1 = by time)
};

// Camera rig: extrinsics of the cameras (index as in the camera list). Cameras with
// in_rig false (no measured T_body_camera) keep one pose per image.
// The rig assumes the drone did not move between the images of one group; the mapping
// node only forms groups while the body is still (see its stillness check).
struct MappingRig {
  bool enabled = false;
  std::vector<Pose> T_body_cam;  // per camera: camera (optical) to body extrinsics
  std::vector<bool> in_rig;      // per camera: true when T_body_cam is measured and trusted
  double window = 0.04;  // s: keyframes without a group are joined when their stamps are this close
};

// Fills `group` of keyframes that have none (-1): images of different rig cameras
// whose stamps are within `window` of the first one form one group.
// Greedy in time order: the earliest ungrouped keyframe opens a group and takes at most one
// image of every other rig camera inside the window. Keyframes of cameras that are not in
// the rig always get a group of their own. Existing group ids are kept; new ids start above
// the largest existing one.
inline void assign_rig_groups(std::vector<MapKeyframe>& kfs, const MappingRig& rig) {
  int next = 0;
  for (const auto& k : kfs) next = std::max(next, k.group + 1);
  // indices of the keyframes without a group, sorted by stamp
  std::vector<size_t> idx;
  for (size_t i = 0; i < kfs.size(); ++i)
    if (kfs[i].group < 0) idx.push_back(i);
  std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return kfs[a].stamp < kfs[b].stamp; });
  std::vector<bool> done(kfs.size(), false);
  // The window is measured from the stamp of the group's first image (kfs[i].stamp), not from
  // the previous member, so a group never spans more than `window` seconds.
  for (size_t a = 0; a < idx.size(); ++a) {
    const size_t i = idx[a];
    if (done[i]) continue;
    done[i] = true;
    kfs[i].group = next;
    const bool rig_i = kfs[i].camera >= 0 && kfs[i].camera < static_cast<int>(rig.in_rig.size()) && rig.in_rig[kfs[i].camera];
    if (rig_i) {
      std::set<int> cams_in{kfs[i].camera};
      for (size_t b = a + 1; b < idx.size() && kfs[idx[b]].stamp - kfs[i].stamp <= rig.window; ++b) {
        const size_t j = idx[b];
        const int c = kfs[j].camera;
        if (done[j] || c < 0 || c >= static_cast<int>(rig.in_rig.size()) || !rig.in_rig[c] || cams_in.count(c)) continue;
        cams_in.insert(c);
        done[j] = true;
        kfs[j].group = next;
      }
    }
    ++next;
  }
}

// Tuning of build_tag_map(). Pixel values are in image pixels of the (distorted) input images.
struct MappingOptions {
  double pixel_sigma = 1.0;        // corner noise (px)
  // Huber threshold k on the per-corner error e = |u - z| (px): quadratic cost below k, linear
  // above, so a corner that is far off pulls on the solution with a bounded force.
  double huber_px = 1.5;           // Huber threshold on the per-corner error (px)
  double min_tag_px = 15.0;        // ignore smaller detections
  double single_tag_min_px = 40.0; // a keyframe that sees one tag only must see it this big to initialize from it
  int min_tag_observations = 3;    // tags seen in fewer keyframes are not mapped
  double outlier_px = 4.0;         // drop an observation (one tag in one image) above this RMS after the first solve
  int max_iterations = 50;         // LM iterations per pass
  double corner_correlation = 4.0; // covariance inflation, as in solve_camera_pose
};

// Per-tag quality report of a solve (one entry per tag in MappingResult::map).
struct MappingTagStats {
  int id = 0;
  int observations = 0;
  double rms_px = 0;
  double position_std = 0;  // m, 1 sigma (from the information matrix, inflated)
  double rotation_std = 0;  // rad
  bool anchor = false;
};

// Output of build_tag_map(). `ok` is false when nothing could be mapped; `message` says why.
// Counts refer to the final problem: after outlier removal and after dropping tags left with
// fewer than min_tag_observations views.
struct MappingResult {
  bool ok = false;
  std::string message;
  TagMap map;                                // mapped tags (anchors included)
  std::vector<MappingTagStats> tags;
  std::vector<int> unmapped;                 // seen but not connected to an anchor / too few views
  int keyframes_used = 0, keyframes_total = 0;
  int pose_nodes = 0, rig_nodes = 0;        // solved poses with active observations; of them, shared by 2+ cameras
  int observations = 0, outliers = 0;        // active (keyframe, tag) observations; dropped as outliers (RMS test)
  int dropped_low_views = 0;                 // further observations dropped because their tag fell below min_tag_observations
  double rms_px = 0;                         // per-corner RMS reprojection error of the active observations
  std::vector<double> camera_rms_px;         // per camera index
  std::vector<int> camera_keyframes;         // per camera index: keyframes with at least one active observation
  int iterations = 0;                        // LM iterations over both passes
};

namespace mapping_detail {

// One observation: the 4 detected corners of one tag in one keyframe. `active` is cleared
// when the observation cannot be used (keyframe or tag not initialized) or is an outlier.
struct Obs {
  int kf;      // keyframe index (in the solver's list)
  int tag;     // tag id
  std::array<cv::Point2d, 4> px;  // detected corners (px), order as tag_corners()
  bool active = true;
};

// Projects the 4 corners of a tag of edge `size` (m) at T_world_tag into a camera at
// T_world_cam; out[k] are pixel coordinates with the camera's distortion model applied.
// Chain: corner (tag frame) -> P_world = R_wt * c + t_wt -> CameraModel::project with
// T_cam_world = T_world_cam^-1, i.e. p_cam = R_wc^T * (P_world - t_wc), then lens model -> px.
// This is the measurement function of the bundle adjustment; the Jacobians are finite
// differences of this function, so it is the only place where the lens model enters.
inline void project_tag(const CameraModel& cam, const Pose& T_world_cam, const Pose& T_world_tag, double size,
                        std::array<cv::Point2d, 4>& out) {
  const auto c = tag_corners(size);
  std::vector<cv::Point3d> P(4);
  for (int k = 0; k < 4; ++k) P[k] = cv::Point3d(T_world_tag * cv::Vec3d(c[k].x, c[k].y, c[k].z));
  const auto p = cam.project(P, T_world_cam.inverse());
  for (int k = 0; k < 4; ++k) out[k] = p[k];
}

// True when the tag centre is at least 2 cm in front of the camera (positive optical z).
// Projections behind the camera are meaningless, so the residual is replaced by a constant.
// T_world_tag.t is the tag centre in the world; T_world_cam^-1 * it is the centre in the optical
// frame, whose z component [2] is the depth along the optical axis (m).
inline bool in_front(const Pose& T_world_cam, const Pose& T_world_tag) {
  return (T_world_cam.inverse() * T_world_tag.t)[2] > 0.02;
}

}  // namespace mapping_detail

// Builds the map. `anchors` are tags with known poses (the gauge); `sizes` gives
// the size of every tag that may be mapped (ids without a size are ignored).
// `cams` are the intrinsics indexed by MapKeyframe::camera. `rig` (optional) ties images of
// one rig group to a shared body pose. Tag sizes are in m; the result map is in the anchor
// (world) frame. Pure function: no shared state, can run in a worker thread.
inline MappingResult build_tag_map(const std::vector<CameraModel>& cams, const std::vector<MapKeyframe>& kfs,
                                   const std::map<int, double>& sizes, const std::map<int, Pose>& anchors,
                                   const MappingOptions& o = MappingOptions(), const MappingRig& rig = MappingRig()) {
  using namespace mapping_detail;
  MappingResult res;
  res.keyframes_total = static_cast<int>(kfs.size());

  // ------------------------------------------------ pose nodes
  // node_of[k]: unknown pose of keyframe k; Tnc[k]: camera pose in that node's frame
  // (T_body_cam for rig keyframes, identity for a keyframe that is its own node, whose
  // node pose is then T_world_cam directly). node_kfs[n]: keyframes sharing node n.
  std::vector<int> node_of(kfs.size(), -1);
  std::vector<Pose> Tnc(kfs.size());
  std::vector<std::vector<int>> node_kfs;
  {
    // group -> (stamp, node): the same group id far apart in time (logs of several runs) is another node
    std::map<int, std::vector<std::pair<double, int>>> group_node;
    for (size_t k = 0; k < kfs.size(); ++k) {
      const int c = kfs[k].camera;
      const bool rk = rig.enabled && c >= 0 && c < static_cast<int>(rig.in_rig.size()) && rig.in_rig[c] &&
                      c < static_cast<int>(rig.T_body_cam.size()) && kfs[k].group >= 0;
      if (rk) {
        // join an existing node of this group that is close in time and has no image of this
        // camera yet, otherwise open a new node
        auto& cand = group_node[kfs[k].group];
        int nd = -1;
        // Time tolerance is generous (at least 0.5 s): it only separates reused group ids of
        // different runs; the tight synchronization test was done by assign_rig_groups.
        for (const auto& sn : cand) {
          if (std::fabs(sn.first - kfs[k].stamp) > std::max(0.5, 2 * rig.window)) continue;
          bool same_cam = false;  // one image per camera and node
          for (int j : node_kfs[sn.second]) same_cam = same_cam || kfs[j].camera == c;
          if (!same_cam) nd = sn.second;
        }
        if (nd < 0) {
          nd = static_cast<int>(node_kfs.size());
          cand.push_back({kfs[k].stamp, nd});
          node_kfs.emplace_back();
        }
        node_of[k] = nd;
        // node = body frame, so T_world_cam = T_world_body * T_body_cam for this image
        Tnc[k] = rig.T_body_cam[c];
      } else {
        // own node; Tnc[k] stays the identity, so the node pose is T_world_cam itself
        node_of[k] = static_cast<int>(node_kfs.size());
        node_kfs.emplace_back();
      }
      node_kfs[node_of[k]].push_back(static_cast<int>(k));
    }
  }
  const int NN = static_cast<int>(node_kfs.size());
  res.camera_rms_px.assign(cams.size(), 0.0);
  res.camera_keyframes.assign(cams.size(), 0);
  if (anchors.empty()) { res.message = "no anchor tag: at least one tag pose must be fixed"; return res; }

  // ------------------------------------------------ observations
  // Every usable detection (tag with a known size, not too small) becomes one Obs.
  // kf_obs[k]: indices into obs of keyframe k; tag_views[id]: number of observations of a tag.
  // A tag id detected more than once in the same image is ambiguous (one of them is a false
  // detection or a duplicate print), so all its detections in that image are skipped.
  std::vector<Obs> obs;
  std::vector<std::vector<int>> kf_obs(kfs.size());
  std::map<int, int> tag_views;
  for (size_t k = 0; k < kfs.size(); ++k) {
    if (kfs[k].camera < 0 || kfs[k].camera >= static_cast<int>(cams.size())) continue;
    std::map<int, int> id_count;
    for (const auto& d : kfs[k].dets) id_count[d.id]++;
    for (const auto& d : kfs[k].dets) {
      if (id_count[d.id] > 1) continue;
      if (!sizes.count(d.id) || d.side_px() < o.min_tag_px) continue;
      Obs ob;
      ob.kf = static_cast<int>(k);
      ob.tag = d.id;
      ob.px = d.corners;
      kf_obs[k].push_back(static_cast<int>(obs.size()));
      obs.push_back(ob);
      tag_views[d.id]++;
    }
  }

  // ------------------------------------------------ initialization (grow from the anchors)
  // Each round: (a) every unknown node that sees enough already-mapped tags gets a pose from a
  // multi-tag PnP (solve_camera_pose) against the current partial map; (b) every unmapped tag
  // seen from a known node gets a pose from single-tag PnP in those images, combined by a
  // consensus average. The map thus spreads from the anchors through overlapping images.
  // Rounds stop when nothing new is added (or after 200 rounds).
  std::map<int, Pose> tagpose(anchors.begin(), anchors.end());
  std::vector<Pose> kfpose(NN);       // pose of every node (T_world_body, or T_world_cam for single images)
  std::vector<bool> kfknown(NN, false);
  // PnP settings for node initialization: looser than the localizer (rough poses are enough,
  // the bundle adjustment refines them)
  SolveOptions so;
  so.min_tag_px = o.min_tag_px;
  so.single_tag_min_px = o.single_tag_min_px;
  so.max_rms_px = 6.0;
  so.outlier_tag_px = 4.0;
  // Why grow instead of solving everything at once: bundle adjustment is a local method and needs
  // a starting point close to the solution (within the basin of attraction of the right minimum).
  // Chaining PnP results (tag -> camera -> next tag) gives such a start, with errors that grow
  // with the number of hops from an anchor; the joint solve later spreads them out.
  for (int round = 0; round < 200; ++round) {
    bool changed = false;
    // current partial map (anchors plus tags initialized so far) for solve_camera_pose
    TagMap cur;
    for (const auto& kv : tagpose) {
      TagEntry e;
      e.id = kv.first;
      e.size = sizes.at(kv.first);
      e.T_world_tag = kv.second;
      cur.tags[kv.first] = e;
    }
    for (int n = 0; n < NN; ++n) {
      if (kfknown[n]) continue;
      // the image of the node that sees the most mapped tags gives the node pose
      size_t best_tags = 0;
      for (int k : node_kfs[n]) {
        if (kf_obs[k].empty()) continue;
        // detections of this image whose tag is already in the map (anchors or grown tags);
        // solve_camera_pose uses all of them jointly, which also resolves the single-tag
        // mirror ambiguity whenever two or more mapped tags are visible
        // (ids are unique within an image after the duplicate filter above, so each usable
        // detection is added once)
        std::set<int> mapped_ids;
        for (int oi : kf_obs[k])
          if (tagpose.count(obs[oi].tag)) mapped_ids.insert(obs[oi].tag);
        std::vector<Detection> dets;
        for (const auto& d : kfs[k].dets)
          if (mapped_ids.count(d.id)) dets.push_back(d);
        if (dets.size() <= best_tags) continue;
        const auto r = solve_camera_pose(cams[kfs[k].camera], dets, cur, so);
        if (!r.ok) continue;
        best_tags = dets.size();
        // node pose from the camera pose: T_world_node = T_world_cam * T_node_cam^-1
        kfpose[n] = r.T_world_cam * Tnc[k].inverse();
        kfknown[n] = true;
        changed = true;
      }
    }
    // new tags: robust average of the single-tag poses seen from known keyframes
    // cand[id]: (T_world_tag candidate, apparent tag side in px); a larger tag image gives a
    // more accurate single-tag pose, so the side is used for ordering and weighting
    std::map<int, std::vector<std::pair<Pose, double>>> cand;
    for (const auto& ob : obs) {
      if (tagpose.count(ob.tag) || !kfknown[node_of[ob.kf]]) continue;
      const double size = sizes.at(ob.tag);
      std::vector<cv::Point3d> to;
      const auto c = tag_corners(size);
      for (int q = 0; q < 4; ++q) to.push_back(c[q]);
      std::vector<cv::Point2d> px(ob.px.begin(), ob.px.end());
      // single-tag PnP (T_cam_tag), rejected when the corners do not fit within 2 px RMS
      // A planar square has two pose solutions that reproject almost equally well (the tag
      // tilted one way or mirrored about the line of sight). solve_target_pose keeps the one
      // with the lower error, which may be the wrong one for a small or distant tag; the
      // consensus step below catches that by comparing several views.
      Pose T_ct;
      double rms = 0;
      if (!solve_target_pose(cams[kfs[ob.kf].camera], to, px, T_ct, &rms, true) || rms > 2.0) continue;
      Detection dd;
      dd.corners = ob.px;
      // T_world_tag = T_world_node * T_node_cam * T_cam_tag
      cand[ob.tag].push_back({kfpose[node_of[ob.kf]] * Tnc[ob.kf] * T_ct, dd.side_px()});
    }
    for (auto& kv : cand) {
      auto& v = kv.second;
      // need two consistent views, or one large view (enforced after the consensus below)
      std::sort(v.begin(), v.end(), [](const std::pair<Pose, double>& a, const std::pair<Pose, double>& b) {
        return a.second > b.second;
      });
      // (v is never empty: an entry of cand is created only by a push_back above)
      // consensus around the candidate with the most agreeing others
      // (agreeing = within 5 cm and 0.15 rad); this rejects the mirrored planar-PnP solution
      // and bad detections. The agreeing set is averaged with weight side_px^2.
      // O(m^2) in the number of candidates m, which is small. Distance between two candidate
      // poses: |t_i - t_j| (m) and the angle of R_i^T R_j (rad). The count includes i itself, and
      // ties keep the earliest index, i.e. the largest tag image (v is sorted by size).
      int best = 0, best_n = -1;
      for (size_t i = 0; i < v.size(); ++i) {
        int n = 0;
        for (size_t j = 0; j < v.size(); ++j)
          if (cv::norm(v[i].first.t - v[j].first.t) < 0.05 &&
              rotation_angle(v[i].first.R.t() * v[j].first.R) < 0.15)
            ++n;
        if (n > best_n) { best_n = n; best = static_cast<int>(i); }
      }
      // Without two agreeing views, a single view initializes the tag only if it is large enough
      // to give a reliable single-tag pose. Otherwise wait: later rounds or more keyframes may add
      // an agreeing view.
      if (best_n < 2 && v[best].second < o.single_tag_min_px) continue;
      std::vector<Pose> keep;
      std::vector<double> w;
      for (const auto& c : v)
        if (cv::norm(c.first.t - v[best].first.t) < 0.05 && rotation_angle(c.first.R.t() * v[best].first.R) < 0.15) {
          keep.push_back(c.first);
          w.push_back(c.second * c.second);
        }
      // weighted mean: translations averaged linearly, rotations by chordal mean (see pose_mean);
      // valid because all kept candidates are within 0.15 rad of each other
      tagpose[kv.first] = pose_mean(keep, w);
      changed = true;
    }
    if (!changed) break;
  }

  // ------------------------------------------------ problem set-up
  // Unknowns: free tags (initialized, not anchors, at least min_tag_observations views) and
  // the known pose nodes that have at least one active observation. Anchors stay fixed and
  // only contribute to the keyframe blocks. Observations of uninitialized nodes or of tags
  // left out are deactivated.
  std::vector<int> free_tags;
  std::map<int, int> tag_index;  // id -> index in free_tags, anchors: -1
  for (const auto& kv : tagpose) {
    if (anchors.count(kv.first)) { tag_index[kv.first] = -1; continue; }
    if (tag_views[kv.first] < o.min_tag_observations) continue;
    tag_index[kv.first] = static_cast<int>(free_tags.size());
    free_tags.push_back(kv.first);
  }
  for (auto& ob : obs) ob.active = kfknown[node_of[ob.kf]] && tag_index.count(ob.tag) > 0;
  std::vector<int> kf_list;  // solver pose nodes
  std::vector<int> kf_slot(NN, -1);  // node index -> index in kf_list (-1: not solved)
  for (int nd = 0; nd < NN; ++nd) {
    if (!kfknown[nd]) continue;
    int n = 0, ncam = 0;
    for (int k : node_kfs[nd]) {
      int m = 0;
      for (int oi : kf_obs[k]) m += obs[oi].active ? 1 : 0;
      n += m;
      ncam += m > 0 ? 1 : 0;
    }
    if (n == 0) continue;
    kf_slot[nd] = static_cast<int>(kf_list.size());
    kf_list.push_back(nd);
    if (ncam > 1) res.rig_nodes++;
  }
  for (auto& ob : obs)
    if (ob.active && kf_slot[node_of[ob.kf]] < 0) ob.active = false;
  res.pose_nodes = static_cast<int>(kf_list.size());
  const int NT = static_cast<int>(free_tags.size()), NK = static_cast<int>(kf_list.size());
  if (NK == 0) { res.message = "no keyframe sees an anchor tag"; return res; }

  const double sig = o.pixel_sigma;
  // IRLS weight of the Huber loss for a corner error e (px): 1 inside the threshold, k/e outside
  // Derivation: Huber rho(e) = e^2 for e <= k, 2 k e - k^2 for e > k (continuous value and slope
  // at e = k). Iteratively reweighted least squares replaces rho(e) by w * e^2 with
  // w = rho'(e) / (2 e), which gives the same gradient at the current point: w = 1 inside and
  // w = 2k / (2e) = k / e outside. The weight is per corner and applied to both its x and y
  // residuals, so the robust function acts on the 2D distance, not on each axis separately.
  auto huber_w = [&](double e) { return e <= o.huber_px ? 1.0 : o.huber_px / e; };

  // Residual r (8 values: x, y of the 4 corners, px) of one observation for node poses KP and
  // tag poses TP: projection minus detection. A tag behind the camera gets a large constant.
  auto obs_error = [&](const Obs& ob, const std::vector<Pose>& KP, const std::map<int, Pose>& TP, std::array<double, 8>& r) {
    std::array<cv::Point2d, 4> p;
    const Pose Twc = KP[node_of[ob.kf]] * Tnc[ob.kf];
    const Pose& Twt = TP.at(ob.tag);
    // The constant 50 px is large (Huber-linear, outlier-sized) and has zero derivative, so such
    // an observation adds cost but gives no gradient that could pull the tag through the camera.
    if (!in_front(Twc, Twt)) { r.fill(50.0); return; }
    project_tag(cams[kfs[ob.kf].camera], Twc, Twt, sizes.at(ob.tag), p);
    for (int q = 0; q < 4; ++q) { r[2 * q] = p[q].x - ob.px[q].x; r[2 * q + 1] = p[q].y - ob.px[q].y; }
  };
  // Robust cost: sum over active corners of the Huber function of the corner distance,
  // normalized by sigma^2. Used to accept or reject an LM step.
  auto total_cost = [&](const std::vector<Pose>& KP, const std::map<int, Pose>& TP) {
    double c = 0;
    std::array<double, 8> r;
    for (const auto& ob : obs) {
      if (!ob.active) continue;
      obs_error(ob, KP, TP, r);
      for (int q = 0; q < 4; ++q) {
        const double e = std::hypot(r[2 * q], r[2 * q + 1]);
        c += e <= o.huber_px ? e * e : 2 * o.huber_px * e - o.huber_px * o.huber_px;
      }
    }
    return c / (sig * sig);
  };

  // ------------------------------------------------ Levenberg-Marquardt with Schur complement
  // Normal equations [U W; W^T V] [dk; dt] = -[gc; gt], keyframes eliminated:
  //   (V - W^T U^-1 W) dt = -gt + W^T U^-1 gc,   dk = U^-1 (-gc - W dt)
  // U is block diagonal (one 6x6 block per pose node, nodes do not share residuals), so its
  // inverse is cheap. V is also block diagonal (one block per free tag). W couples node k and
  // tag t when node k sees tag t. The reduced system S dt = b is dense 6NT x 6NT, which stays
  // small because a room has far fewer tags than keyframes.
  //
  // Where the equations come from. Stack all unknowns as x = [k; t] (6 per node, 6 per free
  // tag) and all residuals as r(x) with per-corner weights W_r = diag(w_q / sigma^2). One
  // Gauss-Newton step linearizes r(x + dx) ~ r + J dx and minimizes
  // (r + J dx)^T W_r (r + J dx), giving H dx = -g with H = J^T W_r J, g = J^T W_r r.
  // For one observation, J has an 8x6 block A (d r / d node) and an 8x6 block B (d r / d tag),
  // so it adds A^T W A to U[node], B^T W B to V[tag], A^T W B to W[node, tag] and A^T W r,
  // B^T W r to the gradients. Eliminating dk from the first block row,
  //   U dk + W dt = -gc  =>  dk = U^-1 (-gc - W dt),
  // and substituting into the second row W^T dk + V dt = -gt gives the reduced system above.
  // S is the Schur complement of U in H, and S^-1 is the tag block of H^-1 (used for covariance).
  //
  // Levenberg-Marquardt adds lam * diag(H) to H: small lam gives a Gauss-Newton step, large lam
  // a short scaled gradient step. lam is lowered after a successful step and raised after a
  // failed one, which makes the method robust far from the minimum and fast near it.
  // U[k], gc[k]: node blocks (J^T W J and J^T W r); V[t], gt[t]: tag blocks;
  // Wk[k]: list of (free tag index, 6x6 coupling block) for node k.
  std::vector<cv::Matx66d> U, V;
  std::vector<cv::Vec6d> gc, gt;
  std::vector<std::vector<std::pair<int, cv::Matx66d>>> Wk;
  // Builds the Gauss-Newton blocks at the current kfpose/tagpose. Jacobians are taken by
  // forward differences (step h) of the projected corners with respect to a world-side
  // perturbation [d_pos, d_rot] of the node pose (A) and of the tag pose (B). Each corner is
  // weighted by its Huber IRLS weight / sigma^2.
  // A(e, d) = (r_e(node perturbed by h along d) - r_e) / h, shape 8x6, units px/m for d = 0..2
  // and px/rad for d = 3..5; B likewise for the tag. Forward differences cost 6 extra projections
  // per block, and they work for any lens model without hand-derived distortion derivatives. The
  // truncation error is O(h) and the rounding error O(eps / h); h = 1e-6 balances both for
  // pixel-sized values in double precision. The step is applied with Pose::perturbed, so the
  // Jacobian columns are with respect to exactly the update the solver applies later.
  auto linearize = [&]() {
    U.assign(NK, cv::Matx66d::zeros());
    gc.assign(NK, cv::Vec6d::all(0));
    V.assign(NT, cv::Matx66d::zeros());
    gt.assign(NT, cv::Vec6d::all(0));
    // W is sparse: one 6x6 block per (node slot, free tag index) pair that shares an
    // observation. A rig node with several images of one tag accumulates into the same block.
    std::map<std::pair<int, int>, cv::Matx66d> W;
    const double h = 1e-6;
    std::array<double, 8> r0, r1;
    for (const auto& ob : obs) {
      if (!ob.active) continue;
      const int ks = kf_slot[node_of[ob.kf]];
      const Pose& Tn = kfpose[node_of[ob.kf]];
      const Pose Twc = Tn * Tnc[ob.kf];
      const int ti = tag_index[ob.tag];
      obs_error(ob, kfpose, tagpose, r0);
      double wq[4];
      for (int q = 0; q < 4; ++q) wq[q] = huber_w(std::hypot(r0[2 * q], r0[2 * q + 1])) / (sig * sig);
      cv::Matx<double, 8, 6> A, B;
      const CameraModel& cam = cams[kfs[ob.kf].camera];
      const double size = sizes.at(ob.tag);
      std::array<cv::Point2d, 4> p;
      for (int d = 0; d < 6; ++d) {
        // unit step along coordinate d of [d_pos, d_rot]
        cv::Vec3d dp(0, 0, 0), dr(0, 0, 0);
        if (d < 3) dp[d] = h; else dr[d - 3] = h;
        // node perturbed on the world side, then the fixed extrinsic: T_world_cam' =
        // (exp(dr) R_wn, t_wn + dp) * T_node_cam. With the rig, a rotation of the body moves the
        // camera through the lever arm t_body_cam as well, which couples the cameras of a node.
        project_tag(cam, Tn.perturbed(dp, dr) * Tnc[ob.kf], tagpose.at(ob.tag), size, p);
        for (int q = 0; q < 4; ++q) { r1[2 * q] = p[q].x - ob.px[q].x; r1[2 * q + 1] = p[q].y - ob.px[q].y; }
        for (int e = 0; e < 8; ++e) A(e, d) = (r1[e] - r0[e]) / h;
        if (ti >= 0) {  // anchors (ti = -1) are fixed: no tag Jacobian
          project_tag(cam, Twc, tagpose.at(ob.tag).perturbed(dp, dr), size, p);
          for (int q = 0; q < 4; ++q) { r1[2 * q] = p[q].x - ob.px[q].x; r1[2 * q + 1] = p[q].y - ob.px[q].y; }
          for (int e = 0; e < 8; ++e) B(e, d) = (r1[e] - r0[e]) / h;
        }
      }
      // accumulate this observation into U (A^T W A), V (B^T W B), W (A^T W B) and gradients
      // Wm = diag(w0, w0, w1, w1, w2, w2, w3, w3): residual e belongs to corner e / 2. Corners are
      // treated as independent here; their correlation is accounted for only in the covariance
      // (corner_correlation).
      cv::Matx<double, 8, 8> Wm = cv::Matx<double, 8, 8>::zeros();
      cv::Vec<double, 8> rv;
      for (int e = 0; e < 8; ++e) { Wm(e, e) = wq[e / 2]; rv[e] = r0[e]; }
      const cv::Matx<double, 6, 8> AtW = A.t() * Wm;
      U[ks] += AtW * A;
      gc[ks] += AtW * rv;
      if (ti >= 0) {
        const cv::Matx<double, 6, 8> BtW = B.t() * Wm;
        V[ti] += BtW * B;
        gt[ti] += BtW * rv;
        auto key = std::make_pair(ks, ti);
        auto wit = W.find(key);
        if (wit == W.end()) W[key] = AtW * B;
        else wit->second += AtW * B;
      }
    }
    // regroup the coupling blocks by node, the order in which build() eliminates them
    Wk.assign(NK, {});
    for (const auto& kv : W) Wk[kv.first.first].push_back({kv.first.second, kv.second});
  };
  // Forms the reduced (Schur complement) system S dt = b for damping lam. LM damping is
  // Marquardt style: lam times the diagonal (floored at 1e-9) is added to both U and V, plus a
  // tiny constant so the blocks stay invertible. Uinv receives the damped node block inverses,
  // needed afterwards to back-substitute the node steps.
  auto build = [&](double lam, cv::Mat& S, cv::Mat& b, std::vector<cv::Matx66d>& Uinv) {
    S = cv::Mat::zeros(6 * NT, 6 * NT, CV_64F);
    b = cv::Mat::zeros(6 * NT, 1, CV_64F);
    Uinv.assign(NK, cv::Matx66d::zeros());
    // start with S = V + damping (block diagonal) and b = -gt; the Schur terms follow below
    for (int t = 0; t < NT; ++t) {
      for (int a2 = 0; a2 < 6; ++a2) {
        for (int c = 0; c < 6; ++c) S.at<double>(6 * t + a2, 6 * t + c) += V[t](a2, c);
        S.at<double>(6 * t + a2, 6 * t + a2) += lam * std::max(V[t](a2, a2), 1e-9) + 1e-12;
        b.at<double>(6 * t + a2) -= gt[t][a2];
      }
    }
    // subtract W^T U^-1 W from S and add W^T U^-1 gc to b, node by node (only tag pairs seen
    // from the same node get a contribution)
    for (int k = 0; k < NK; ++k) {
      cv::Matx66d Ud = U[k];
      for (int d = 0; d < 6; ++d) Ud(d, d) += lam * std::max(U[k](d, d), 1e-9) + 1e-9;
      // Ud is symmetric positive definite when the node is constrained (e.g. by a full tag), so
      // Cholesky works; SVD (pseudo-inverse) is the fallback for a near-degenerate node.
      if (!cv::invert(Ud, Uinv[k], cv::DECOMP_CHOLESKY)) cv::invert(Ud, Uinv[k], cv::DECOMP_SVD);
      // For every pair (i, j) of tags seen from node k:
      //   S[i][j] -= W_ki^T * Uinv_k * W_kj   and   b[i] += W_ki^T * Uinv_k * gc_k
      // The cost per node is quadratic in the number of tags it sees (a few), and S gets
      // off-diagonal blocks only between tags that share a node.
      const auto& wl = Wk[k];
      for (size_t i = 0; i < wl.size(); ++i) {
        const cv::Matx66d WtUi = wl[i].second.t() * Uinv[k];
        const cv::Vec6d bb = WtUi * gc[k];
        for (int a2 = 0; a2 < 6; ++a2) b.at<double>(6 * wl[i].first + a2) += bb[a2];
        for (size_t j = 0; j < wl.size(); ++j) {
          const cv::Matx66d M = WtUi * wl[j].second;
          for (int a2 = 0; a2 < 6; ++a2)
            for (int c = 0; c < 6; ++c) S.at<double>(6 * wl[i].first + a2, 6 * wl[j].first + c) -= M(a2, c);
        }
      }
    }
  };

  // LM loop. Each iteration linearizes once, then tries up to 10 damping values: solve for the
  // tag steps dt, back-substitute the node steps dk, and accept when the robust cost drops
  // (lambda / 3), otherwise lambda * 5. Stops when no step helps or the relative decrease is
  // below 1e-8. Pass 0 is followed by outlier rejection and pass 1 solves again.
  double lambda = 1e-3;
  double cost = total_cost(kfpose, tagpose);
  for (int pass = 0; pass < 2; ++pass) {
    for (int it = 0; it < o.max_iterations; ++it) {
      linearize();
      bool improved = false, converged = false;
      for (int tries = 0; tries < 10; ++tries) {
        cv::Mat S, b, dt;
        std::vector<cv::Matx66d> Uinv;
        build(lambda, S, b, Uinv);
        if (NT > 0) {
          // S is symmetric positive (semi)definite; Cholesky is about twice as fast as LU and
          // fails cleanly when S is not positive definite, then SVD gives a least-norm step.
          if (!cv::solve(S, b, dt, cv::DECOMP_CHOLESKY)) cv::solve(S, b, dt, cv::DECOMP_SVD);
        } else {
          // only anchors are visible: no tag unknowns, each node is solved on its own (dk = -Uinv gc)
          dt = cv::Mat::zeros(0, 1, CV_64F);
        }
        // Trial state: the step is applied on the manifold (Pose::perturbed: R' = exp(d_rot) R,
        // t' = t + d_pos), never by adding to rotation matrix entries or Euler angles. KP/TP are
        // copies so a rejected step leaves kfpose/tagpose untouched.
        std::vector<Pose> KP = kfpose;
        std::map<int, Pose> TP = tagpose;
        for (int t = 0; t < NT; ++t) {
          const double* d = dt.ptr<double>(6 * t);
          TP[free_tags[t]] = tagpose[free_tags[t]].perturbed({d[0], d[1], d[2]}, {d[3], d[4], d[5]});
        }
        // back-substitution: dk = U^-1 (-gc - W dt)
        for (int k = 0; k < NK; ++k) {
          cv::Vec6d rhs = -gc[k];
          for (const auto& w : Wk[k]) {
            const double* d = dt.ptr<double>(6 * w.first);
            rhs -= w.second * cv::Vec6d(d[0], d[1], d[2], d[3], d[4], d[5]);
          }
          const cv::Vec6d dk = Uinv[k] * rhs;
          KP[kf_list[k]] = kfpose[kf_list[k]].perturbed({dk[0], dk[1], dk[2]}, {dk[3], dk[4], dk[5]});
        }
        // Accept on a decrease of the true robust cost (not of the quadratic model); there is no
        // gain-ratio test, the accept / reject rule alone drives lambda.
        const double c1 = total_cost(KP, TP);
        if (c1 < cost) {
          converged = (cost - c1) / std::max(cost, 1e-12) < 1e-8;
          kfpose = KP;
          tagpose = TP;
          cost = c1;
          lambda = std::max(lambda / 3.0, 1e-9);
          improved = true;
          break;
        }
        lambda *= 5.0;
      }
      res.iterations++;
      if (!improved || converged) break;
    }
    if (pass == 0) {
      // drop observations far off after the first solve (wrong id, moved tag, bad detection), then solve again
      // The test is the per-corner RMS of the whole observation (sqrt(sum r^2 / 4)) against
      // outlier_px. If nothing is dropped, the first solve is final.
      int dropped = 0;
      std::array<double, 8> r;
      for (auto& ob : obs) {
        if (!ob.active) continue;
        obs_error(ob, kfpose, tagpose, r);
        double s2 = 0;
        for (double e : r) s2 += e * e;
        // s2 = sum of the 4 squared corner distances, so sqrt(s2 / 4) is the RMS corner distance
        if (std::sqrt(s2 / 4) > o.outlier_px) { ob.active = false; ++dropped; }
      }
      res.outliers = dropped;
      if (dropped == 0) break;
      // tags left with too few views are taken out of the problem (reported as unmapped)
      std::map<int, int> left;
      for (const auto& ob : obs)
        if (ob.active) left[ob.tag]++;
      for (auto& ob : obs)
        if (ob.active && tag_index[ob.tag] >= 0 && left[ob.tag] < o.min_tag_observations) {
          ob.active = false;
          res.dropped_low_views++;
        }
      // Such tags (and nodes left without observations) stay in free_tags / kf_list with zero
      // information; the tiny diagonal terms in build() keep their blocks invertible and their
      // step is zero (zero gradient). They are filtered from the output by observations == 0.
      // The cost must be recomputed because the set of residuals changed.
      cost = total_cost(kfpose, tagpose);
      lambda = 1e-3;
    }
  }
  // undamped reduced information matrix at the solution (tag covariance)
  // Its inverse is the marginal covariance of the free tags with the node poses integrated
  // out (in units of sigma^2, rescaled below).
  // Laplace / Cramer-Rao approximation: near the minimum the cost is ~ quadratic with Hessian
  // H = J^T W_r J, so the posterior covariance of all unknowns is H^-1. The tag block of H^-1 is
  // the inverse of the Schur complement S = V - W^T U^-1 W, which is why S (lam = 0) is all we
  // need. The gauge (anchors fixed) is what makes S invertible; tag uncertainty is therefore
  // relative to the anchors and grows with the number of hops from them. The Huber weights
  // are still included, so down-weighted corners contribute less information.
  cv::Mat S_last;
  {
    linearize();
    cv::Mat b;
    std::vector<cv::Matx66d> Uinv;
    if (NT > 0) build(0.0, S_last, b, Uinv);
  }

  // ------------------------------------------------ statistics
  // Plain (non-robust) squared residuals of the active observations, summed overall, per tag
  // (first: sum of squares, second: number of corners) and per camera.
  std::array<double, 8> r;
  double s_all = 0;
  int n_all = 0;
  std::map<int, std::pair<double, int>> tag_err;
  std::vector<double> cam_s(cams.size(), 0.0);
  std::vector<int> cam_n(cams.size(), 0);
  std::set<int> kf_used;
  std::set<int> free_used;                   // free tags with active observations
  std::map<int, std::set<int>> node_cams;    // solved node -> cameras with active observations
  for (const auto& ob : obs) {
    if (!ob.active) continue;
    if (tag_index[ob.tag] >= 0) free_used.insert(ob.tag);
    node_cams[node_of[ob.kf]].insert(kfs[ob.kf].camera);
    obs_error(ob, kfpose, tagpose, r);
    double s = 0;
    for (double e : r) s += e * e;
    s_all += s;
    n_all += 4;
    tag_err[ob.tag].first += s;
    tag_err[ob.tag].second += 4;
    cam_s[kfs[ob.kf].camera] += s;
    cam_n[kfs[ob.kf].camera] += 4;
    kf_used.insert(ob.kf);
  }
  res.observations = n_all / 4;
  res.rms_px = n_all ? std::sqrt(s_all / n_all) : 0;
  res.keyframes_used = static_cast<int>(kf_used.size());
  for (size_t c = 0; c < cams.size(); ++c) res.camera_rms_px[c] = cam_n[c] ? std::sqrt(cam_s[c] / cam_n[c]) : 0;
  for (int k : kf_used) res.camera_keyframes[kfs[k].camera]++;
  // pose counts of the final problem (the set-up counts include nodes that later lost all
  // their observations to the outlier test)
  res.pose_nodes = static_cast<int>(node_cams.size());
  res.rig_nodes = 0;
  for (const auto& kv : node_cams)
    if (kv.second.size() > 1) res.rig_nodes++;
  // covariance of the tags: inverse of the reduced information matrix (scaled to the observed error)
  // degrees of freedom: 2 residuals per corner minus 6 unknowns per free tag and pose node that
  // still has observations (unknowns without observations carry no information and no residual)
  const int dof = std::max(1, 2 * n_all - 6 * static_cast<int>(free_used.size() + node_cams.size()));
  // a-posteriori noise level (observed residuals), not below 0.3 px, inflated for correlated corner errors
  // var_scale = max(chi2 / dof, (0.3 / sigma)^2) * corner_correlation, where chi2 / dof is the
  // reduced chi-square: about 1 when pixel_sigma matches the real noise, above 1 when the
  // residuals are larger than assumed. Since S already carries 1 / sigma^2, Sinv * var_scale is
  // the covariance with the noise estimated from the data. The corner_correlation factor (4 by
  // default) counts the 4 corners of one tag view as roughly one independent measurement.
  const double var_scale = std::max((s_all / (sig * sig)) / dof, std::pow(0.3 / sig, 2)) * std::max(1.0, o.corner_correlation);
  // Sinv is 6NT x 6NT; block (6 ti .. 6 ti + 5) is the covariance of tag ti in the world-side
  // perturbation coordinates [d_pos (m), d_rot (rad)] of Pose::perturbed. SVD gives a
  // pseudo-inverse if S is (near) singular.
  cv::Mat Sinv;
  if (NT > 0 && !S_last.empty()) cv::invert(S_last, Sinv, cv::DECOMP_SVD);
  // Output map: anchors and free tags with at least one active observation. position_std and
  // rotation_std are the root of the trace of the 3x3 position / rotation blocks (a combined
  // 3D 1-sigma value, not per axis).
  for (const auto& kv : tagpose) {
    // tags that were initialized but have too few views were never given a tag_index
    if (!tag_index.count(kv.first)) continue;
    TagEntry e;
    e.id = kv.first;
    e.size = sizes.at(kv.first);
    e.T_world_tag = kv.second;
    MappingTagStats st;
    st.id = kv.first;
    st.anchor = anchors.count(kv.first) > 0;
    st.observations = tag_err[kv.first].second / 4;
    st.rms_px = tag_err[kv.first].second ? std::sqrt(tag_err[kv.first].first / tag_err[kv.first].second) : 0;
    const int ti = tag_index[kv.first];
    if (ti >= 0 && !Sinv.empty()) {
      double pv = 0, rvv = 0;
      for (int a = 0; a < 3; ++a) {
        pv += Sinv.at<double>(6 * ti + a, 6 * ti + a);
        rvv += Sinv.at<double>(6 * ti + 3 + a, 6 * ti + 3 + a);
      }
      st.position_std = std::isfinite(pv) && pv > 0 ? std::sqrt(pv * var_scale) : 0.0;
      st.rotation_std = std::isfinite(rvv) && rvv > 0 ? std::sqrt(rvv * var_scale) : 0.0;
    }
    e.observations = st.observations;
    e.position_std = st.position_std;
    if (st.anchor) e.surface = "anchor";
    if (st.observations == 0 && !st.anchor) continue;
    res.map.tags[e.id] = e;
    res.tags.push_back(st);
  }
  for (const auto& kv : tag_views)
    if (!res.map.tags.count(kv.first)) res.unmapped.push_back(kv.first);
  res.ok = !res.map.tags.empty() && n_all > 0;
  res.message = res.ok ? "ok" : "nothing could be mapped";
  return res;
}

// Rigid transform (rotation + translation, no scale) that best maps points a onto b: b ~ T * a.
// Least squares (Kabsch / Umeyama without scale): SVD of the cross-covariance of the centred
// point sets, with the sign correction D that prevents a reflection. Points are paired by index.
inline Pose align_points(const std::vector<cv::Vec3d>& a, const std::vector<cv::Vec3d>& b) {
  const size_t n = std::min(a.size(), b.size());
  if (n == 0) return Pose();
  cv::Vec3d ca(0, 0, 0), cb(0, 0, 0);
  for (size_t i = 0; i < n; ++i) { ca += a[i]; cb += b[i]; }
  ca *= 1.0 / n;
  cb *= 1.0 / n;
  // Minimizes sum_i |R a_i + t - b_i|^2. For fixed R the best t is cb - R ca, so only the
  // centred points matter, and maximizing trace(R H) with H = sum (a_i - ca)(b_i - cb)^T (3x3)
  // gives, with the SVD H = U S V^T, R = V D U^T. D = diag(1, 1, det(V U^T)) flips the axis of
  // the smallest singular value if the unconstrained optimum would be a reflection (det = -1).
  cv::Matx33d H = cv::Matx33d::zeros();
  for (size_t i = 0; i < n; ++i) H += (a[i] - ca) * (b[i] - cb).t();
  cv::Mat w, u, vt;
  cv::SVD::compute(cv::Mat(H), w, u, vt);
  // copy the 3x3 CV_64F results into fixed-size matrices (u and vt are freshly allocated, so
  // their data is continuous)
  cv::Matx33d U(reinterpret_cast<double*>(u.data)), Vt(reinterpret_cast<double*>(vt.data));
  cv::Matx33d D = cv::Matx33d::eye();
  if (cv::determinant(Vt.t() * U.t()) < 0) D(2, 2) = -1;
  const cv::Matx33d R = Vt.t() * D * U.t();
  return Pose(R, cb - R * ca);
}

// Moves a map so that its tags best fit the poses of the same ids in `reference`
// (tag centres and corners). Returns the transform applied (T_reference_map).
// Typical use: express a vision-only map in the frame of an older or surveyed map so that the
// two can be compared tag by tag. `common` (optional) receives the number of shared tag ids.
// With no shared tag the map is left unchanged and the identity is returned.
inline Pose align_map_to(TagMap& m, const TagMap& reference, int* common = nullptr) {
  std::vector<cv::Vec3d> a, b;
  int n = 0;
  for (const auto& kv : m.tags) {
    const TagEntry* r = reference.find(kv.first);
    if (!r) continue;
    ++n;
    // Corners rather than centres only: 4 points per tag constrain the rotation even with a
    // single common tag (one point fixes only translation). Each tag uses its own size in m.
    for (const auto& c : tag_corners(kv.second.size)) {
      a.push_back(kv.second.T_world_tag * cv::Vec3d(c.x, c.y, c.z));
      b.push_back(r->T_world_tag * cv::Vec3d(c.x, c.y, c.z));
    }
  }
  if (common) *common = n;
  if (n == 0) return Pose();
  const Pose T = align_points(a, b);
  for (auto& kv : m.tags) kv.second.T_world_tag = T * kv.second.T_world_tag;
  return T;
}

// ------------------------------------------------ detection log (offline solving)
// Text format:   F <camera_name> <stamp> <n> [<group>]     followed by n lines
//                <id> x0 y0 x1 y1 x2 y2 x3 y3   (corners top-left, top-right, bottom-right, bottom-left)
// group (optional): rig frame id, images of different cameras taken together
// Stamps are written with 6 decimals (s), corners with 3 decimals (px). Lines starting with
// '#' are comments. The caller serializes concurrent writers to the same stream.
inline void write_keyframe(std::ostream& f, const std::string& camera, double stamp, const std::vector<Detection>& dets,
                           int group = -1) {
  // the caller's format flags and precision are restored before returning
  const std::ios::fmtflags old_flags = f.flags();
  const std::streamsize old_prec = f.precision();
  f.setf(std::ios::fixed);
  f.precision(6);
  f << "F " << camera << " " << stamp << " " << dets.size();
  if (group >= 0) f << " " << group;
  f << "\n";
  f.precision(3);
  for (const auto& d : dets) {
    f << d.id;
    for (const auto& c : d.corners) f << " " << c.x << " " << c.y;
    f << "\n";
  }
  f.flags(old_flags);
  f.precision(old_prec);
}

// Appends the keyframes of a log written by write_keyframe() to `out`. Camera names are
// mapped to indices through `camera_names`; keyframes of unknown cameras are read and
// skipped. Returns false (with *err) on a missing file or a malformed / truncated record.
inline bool read_keyframes(const std::string& path, const std::vector<std::string>& camera_names,
                           std::vector<MapKeyframe>& out, std::string* err = nullptr) {
  std::ifstream f(path);
  if (!f) { if (err) *err = "cannot open " + path; return false; }
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream s(line);
    std::string tag, cam;
    double stamp;
    int n;
    if (!(s >> tag >> cam >> stamp >> n) || tag != "F") { if (err) *err = "bad line: " + line; return false; }
    MapKeyframe kf;
    kf.stamp = stamp;
    kf.camera = -1;
    // optional 5th field: rig group id (absent in logs written without the rig)
    int g;
    if (s >> g) kf.group = g;
    for (size_t i = 0; i < camera_names.size(); ++i)
      if (camera_names[i] == cam) kf.camera = static_cast<int>(i);
    for (int i = 0; i < n; ++i) {
      if (!std::getline(f, line)) { if (err) *err = "truncated file"; return false; }
      std::istringstream d(line);
      Detection det;
      d >> det.id;
      for (auto& c : det.corners) d >> c.x >> c.y;
      if (!d) { if (err) *err = "bad detection line: " + line; return false; }
      // The log keeps only id and corners: margin and hamming stay at their defaults, and the
      // centre is approximated by the corner mean (the detector uses the homography centre,
      // which differs slightly under perspective).
      det.center = 0.25 * (det.corners[0] + det.corners[1] + det.corners[2] + det.corners[3]);
      kf.dets.push_back(det);
    }
    if (kf.camera >= 0) out.push_back(kf);
  }
  return true;
}

}  // namespace qd2v
