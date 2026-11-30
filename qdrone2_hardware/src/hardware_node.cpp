// Copyright 2026 Quanser Consulting Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// =============================================================================
// qdrone2_hardware_node
// =============================================================================
//
// WHAT IT IS
//   The ROS 2 replacement for the Simulink mission server (QD2_MissionCtrl_2021a) on the
//   stream link of the QUARC flight model QD2_DroneStack_PID_2021a. It runs on the QDrone 2,
//   next to the model. The ground-station nodes (qdrone2_mission_server) are unchanged: this
//   node subscribes to the topics they already publish.
//
// DATA FLOW
//
//   /mission/joystick/signals             --+
//   /mission/mocap/<tracker>/pose_6dof    --+--> 16 doubles --> model Stream Client
//   /mission/mocap/<tracker>/is_tracking  --+    (the model connects to -URI_Host = uri)
//   /mission/desired_pose                 --+
//                                         <-- 1 double (the timestamp, echoed back)
//                                              -> ~/loopback_latency
//
// HOW IT WORKS
//   * Subscription callbacks only store the latest value of each topic together with its
//     arrival time (steady clock). They never touch the stream.
//   * A wall timer at rate_hz (default 200 Hz) does all the work, see step():
//       1. compute how old each input is,
//       2. pass the inputs through protocol::TriggerGate (watchdogs, E-stop latch, arm
//          interlock) to get the 5 flag bits,
//       3. pack the 16-element packet (protocol::pack) with a fresh timestamp,
//       4. send it, read the echoed timestamp, track the stream state,
//       5. publish diagnostics.
//   * The packet layout and the gating rules live in include/qdrone2_hardware/stream_protocol.hpp
//     (header only, unit tested). The Quanser API is wrapped in StreamServer
//     (src/stream_interface.cpp). This file is the ROS glue between them.
//
// ROLE ON THE STREAM
//   The model is the Stream CLIENT, so this node is a persistent stream SERVER
//   (pstream_listen). Start the node before the model: the model flags a communication issue
//   when it cannot connect within ~3 s of starting and then stops itself. The launch file
//   handles this order (see launch/hardware.launch.py and docs/stream_protocol.md).
//
// COMPATIBILITY
//   Written for ROS 2 Eloquent (the QDrone 2 image) and newer: plain rclcpp::Node, no
//   RCLCPP_*_THROTTLE (a small every() helper instead), and the default single-threaded
//   executor, so callbacks and the timer never run at the same time and no mutex is needed.
// =============================================================================

#include <array>
#include <chrono>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/multi_array_dimension.hpp"
#include "std_msgs/msg/string.hpp"

#include "qdrone2_hardware/stream_interface.hpp"
#include "qdrone2_hardware/stream_protocol.hpp"

namespace qdrone2_hardware
{

using std_msgs::msg::Bool;
using std_msgs::msg::Float64;
using std_msgs::msg::Float64MultiArray;
using std_msgs::msg::String;
namespace p = protocol;

namespace
{
// Seconds on the steady (monotonic) clock. Used for message ages and the stream timestamp, so
// neither jumps when the system clock is adjusted (NTP, sim time).
double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Converts a 3-element parameter ([x, y, z]) to a fixed array; anything else is a config error.
std::array<double, 3> to3(const std::vector<double> & v, const char * name)
{
  if (v.size() != 3) {
    throw std::runtime_error(std::string(name) + " needs 3 values [x, y, z]");
  }
  return {{v[0], v[1], v[2]}};
}
}  // namespace

class DroneStackBridge : public rclcpp::Node
{
public:
  // Reads and checks the parameters, creates the subscriptions and publishers, opens the stream
  // server and starts the send timer. Any configuration error throws; main() reports it and
  // exits with code 1, so a misconfigured node never sends anything to the model.
  DroneStackBridge()
  : Node("qdrone2_hardware")
  {
    // ---------------------------------------------------------------- parameters
    // Stream URI: the node listens here and the launch passes the same string to the model
    // as -URI_Host, so the model's Stream Client connects to it.
    uri_ = declare_parameter<std::string>("uri", "tcpip://localhost:18001");
    // Packets per second to the model. The model runs at 1 kHz and always uses the most
    // recent packet, so this only sets how fresh the data is.
    const double rate_hz = declare_parameter<double>("rate_hz", 200.0);
    // Watchdogs: how old joystick / pose data may be before it is treated as lost.
    cfg_.joystick_timeout = declare_parameter<double>("watchdog.joystick_timeout", 0.5);
    cfg_.pose_timeout = declare_parameter<double>("watchdog.pose_timeout", 0.2);
    // The model flies to the desired pose after takeoff, so by default arming is blocked until
    // a valid desired pose has been received.
    cfg_.require_desired_pose_to_arm =
      declare_parameter<bool>("safety.require_desired_pose_to_arm", true);
    // Box (x, y, z in m) a desired pose must lie in to be accepted.
    des_min_ = to3(
      declare_parameter<std::vector<double>>("safety.desired_pose_min", {-2.0, -2.0, 0.0}),
      "safety.desired_pose_min");
    des_max_ = to3(
      declare_parameter<std::vector<double>>("safety.desired_pose_max", {2.0, 2.0, 2.5}),
      "safety.desired_pose_max");
    // Input topics; defaults match qdrone2_mission_server with tracker "RigidBody".
    const std::string t_joy = declare_parameter<std::string>(
      "topics.joystick", "/mission/joystick/signals");
    const std::string t_pose = declare_parameter<std::string>(
      "topics.pose", "/mission/mocap/RigidBody/pose_6dof");
    const std::string t_track = declare_parameter<std::string>(
      "topics.is_tracking", "/mission/mocap/RigidBody/is_tracking");
    const std::string t_des = declare_parameter<std::string>(
      "topics.desired_pose", "/mission/desired_pose");
    topic_pose_ = t_pose;
    topic_track_ = t_track;
    // Default desired pose while nothing is published on topics.desired_pose: hover this many
    // metres above the point where the drone is armed (see protocol::HoverHold).
    hover_enabled_ = declare_parameter<bool>("default_hover.enabled", true);
    hover_height_ = declare_parameter<double>("default_hover.height", 1.0);

    // Reject values that would make the watchdogs or the timer meaningless.
    if (!(rate_hz >= 10.0 && rate_hz <= 1000.0)) {
      throw std::runtime_error("rate_hz must be in [10, 1000]");
    }
    if (!(cfg_.joystick_timeout > 0.0) || !(cfg_.pose_timeout > 0.0)) {
      throw std::runtime_error("watchdog timeouts must be > 0");
    }
    for (int i = 0; i < 3; ++i) {
      if (!(des_min_[i] < des_max_[i])) {
        throw std::runtime_error("safety.desired_pose_min must be below safety.desired_pose_max");
      }
    }
    // The hover height must itself be an acceptable desired z.
    if (hover_enabled_ &&
      !(hover_height_ > 0.0 && hover_height_ >= des_min_[2] && hover_height_ <= des_max_[2]))
    {
      throw std::runtime_error(
              "default_hover.height must be > 0 and inside the z range of "
              "safety.desired_pose_min / safety.desired_pose_max");
    }

    // ---------------------------------------------------------------- subscriptions
    // Default QoS (reliable, depth 10), compatible with the mission server publishers.
    // Each callback validates its message and stores the values plus the arrival time.
    const rclcpp::QoS qos(10);
    sub_joy_ = create_subscription<Float64MultiArray>(
      t_joy, qos, [this](Float64MultiArray::SharedPtr m) {on_joystick(*m);});
    sub_pose_ = create_subscription<Float64MultiArray>(
      t_pose, qos, [this](Float64MultiArray::SharedPtr m) {on_pose(*m);});
    sub_track_ = create_subscription<Bool>(
      t_track, qos, [this](Bool::SharedPtr m) {
        // vrpn_server.py: true only while new samples arrive for this tracker
        in_.is_tracking = m->data;
        in_.tracking_received = true;
        t_track_ = mono();
      });
    sub_des_ = create_subscription<Float64MultiArray>(
      t_des, qos, [this](Float64MultiArray::SharedPtr m) {on_desired(*m);});

    // ---------------------------------------------------------------- publications
    // All private (~/): they describe this node, not the drone.
    pub_packet_ = create_publisher<Float64MultiArray>("~/packet", 10);           // what was sent
    pub_latency_ = create_publisher<Float64>("~/loopback_latency", 10);         // s, round trip
    pub_connected_ = create_publisher<Bool>("~/connected", 10);                 // 2 Hz
    pub_status_ = create_publisher<String>("~/status", 10);                     // 2 Hz, readable

    // ---------------------------------------------------------------- stream server
    // Opened before the timer starts so the server is listening by the time the launch file
    // starts the model. pstream_listen returns at once; the model is accepted later, during
    // send / receive calls. A failure here (port in use) is fatal.
    const int r = server_.listen(uri_);
    if (r != 0) {
      throw std::runtime_error(
              "pstream_listen(" + uri_ + ") failed with Quanser error " + std::to_string(r) +
              " (port in use? another instance running?)");
    }
    t_start_ = mono();

    RCLCPP_INFO(
      get_logger(), "listening on %s for QD2_DroneStack_PID_2021a (-URI_Host %s), %.0f Hz",
      uri_.c_str(), uri_.c_str(), rate_hz);
    RCLCPP_INFO(
      get_logger(), "joystick %s | pose %s | is_tracking %s | desired %s",
      t_joy.c_str(), t_pose.c_str(), t_track.c_str(), t_des.c_str());
    RCLCPP_INFO(
      get_logger(), "watchdogs: joystick %.2f s, pose %.2f s; arming %s a desired pose",
      cfg_.joystick_timeout, cfg_.pose_timeout,
      cfg_.require_desired_pose_to_arm ? "requires" : "does not require");
    if (hover_enabled_) {
      RCLCPP_INFO(
        get_logger(), "until %s is published: hover %.2f m above the arming point",
        t_des.c_str(), hover_height_);
    }

    // ---------------------------------------------------------------- send loop
    // Wall timer: runs on real time even if use_sim_time is set.
    period_ = 1.0 / rate_hz;
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz), [this]() {step();});
  }

  // Closing the stream disconnects the model. The model then sees a communication issue and
  // its own state machine goes to EMERGENCY STOP (see docs/stream_protocol.md).
  ~DroneStackBridge() override
  {
    server_.close();
  }

private:
  // Rate limiter for log messages and periodic publishing (Eloquent has no throttle macros):
  // true at most once per `period` seconds, using `last` as the per-caller memory.
  bool every(double & last, double period, double now)
  {
    if (now - last < period) {
      return false;
    }
    last = now;
    return true;
  }

  // /mission/joystick/signals from joytsick_node.py:
  //   [arm, takeoff, estop, issue, issue, forward, turn], booleans as 0.0 / 1.0.
  // Only the first four are used; forward / turn are not part of this model's packet.
  // Raw values are stored; the decisions (watchdog, latch, interlock) are made in step().
  void on_joystick(const Float64MultiArray & m)
  {
    if (m.data.size() < 4 || !p::finite_all(m.data.data(), 4)) {
      if (every(t_warn_joy_, 2.0, mono())) {
        RCLCPP_WARN(get_logger(), "joystick message ignored: need >= 4 finite values");
      }
      return;
    }
    in_.joy_arm = m.data[0];
    in_.joy_takeoff = m.data[1];
    in_.joy_estop = m.data[2];
    in_.joy_issue = m.data[3];
    in_.joystick_received = true;
    t_joy_ = mono();
  }

  // /mission/mocap/<tracker>/pose_6dof from vrpn_server.py:
  //   [x, y, z, roll, pitch, yaw] in m and rad, Research Studio Frame, already conditioned
  //   (height offset removed, yaw unwrapped). Passed to the model unchanged.
  // vrpn_server.py keeps republishing the last pose while the tracker is lost, so the tracking
  // flag sent to the model comes from is_tracking, not from the arrival of poses alone.
  void on_pose(const Float64MultiArray & m)
  {
    if (m.data.size() < p::POSE_LEN || !p::finite_all(m.data.data(), p::POSE_LEN)) {
      if (every(t_warn_pose_, 2.0, mono())) {
        RCLCPP_WARN(get_logger(), "pose message ignored: need 6 finite values");
      }
      return;
    }
    for (std::size_t i = 0; i < p::POSE_LEN; ++i) {
      in_.pose[i] = m.data[i];
    }
    in_.pose_received = true;
    t_pose_ = mono();
  }

  // /mission/desired_pose from circle_trajectory.py or any other planner:
  //   [x, y, z, yaw] in m and rad, Research Studio Frame.
  // A setpoint, so it has no watchdog: the last valid value is held for as long as needed.
  // Invalid messages (wrong size, NaN / inf, x y z outside the safety box) are dropped and the
  // previous valid setpoint stays in use. Yaw is not limited because upstream unwraps it.
  // The first valid message replaces the default hover setpoint for the rest of the run.
  void on_desired(const Float64MultiArray & m)
  {
    p::Pose4 d{{0.0, 0.0, 0.0, 0.0}};
    const bool size_ok = m.data.size() >= p::DESIRED_LEN;
    if (size_ok) {
      for (std::size_t i = 0; i < p::DESIRED_LEN; ++i) {
        d[i] = m.data[i];
      }
    }
    if (!size_ok || !p::desired_pose_valid(d, des_min_, des_max_)) {
      if (every(t_warn_des_, 1.0, mono())) {
        RCLCPP_WARN(
          get_logger(), "desired pose rejected (need 4 finite values, x y z inside "
          "[%.2f %.2f %.2f] .. [%.2f %.2f %.2f]); holding the last valid one",
          des_min_[0], des_min_[1], des_min_[2], des_max_[0], des_max_[1], des_max_[2]);
      }
      return;
    }
    if (!desired_from_topic_) {
      RCLCPP_INFO(
        get_logger(), "first desired pose: [%.2f %.2f %.2f %.2f]%s", d[0], d[1], d[2], d[3],
        hover_enabled_ ? " (replaces the default hover setpoint)" : "");
    }
    topic_desired_ = d;
    desired_from_topic_ = true;
  }

  // Chooses the desired pose for this cycle: the published one if any, else the default hover
  // setpoint (when enabled and known). in_.desired_received tells the gate whether one exists.
  void select_desired()
  {
    if (desired_from_topic_) {
      in_.desired = topic_desired_;
      in_.desired_received = true;
      return;
    }
    if (hover_enabled_) {
      // Uses last cycle's arm / tracking bits: follow the drone while disarmed, freeze on arm.
      hover_.update(in_.pose, prev_.arm, prev_.is_tracking, hover_height_);
      if (hover_.valid()) {
        in_.desired = hover_.setpoint();
        in_.desired_received = true;
        return;
      }
    }
    in_.desired_received = false;
  }

  const char * desired_source() const
  {
    if (desired_from_topic_) {
      return "topic";
    }
    return in_.desired_received ? "hover" : "none";
  }

  // One cycle of the send loop (timer callback, rate_hz).
  void step()
  {
    const double now = mono();

    // 1. Ages of the latest messages. Inputs never received keep their *_received flag false,
    //    so their (meaningless) age is ignored by the gate.
    in_.joystick_age = now - t_joy_;
    in_.pose_age = now - t_pose_;
    in_.tracking_age = now - t_track_;

    // 2. Timestamp sent in the last element: seconds since the node started, plus 1 s.
    //    The model echoes it back, and it flags "data loss" if the value stops changing while
    //    > 0, so it must be positive and strictly increasing.
    in_.timestamp = 1.0 + (now - t_start_);

    // 3. Gate: joystick watchdog, E-stop latch, arm interlock, takeoff-with-arm only, tracking
    //    watchdog (see TriggerGate in stream_protocol.hpp). Then pack the 16 doubles.
    select_desired();
    const p::Triggers trg = gate_.update(in_, cfg_);
    const p::SendPacket pkt = p::pack(trg, in_);
    if (trg.arm && !prev_.arm && !desired_from_topic_ && in_.desired_received) {
      RCLCPP_INFO(
        get_logger(), "armed with the default hover setpoint [%.2f %.2f %.2f %.2f]",
        in_.desired[0], in_.desired[1], in_.desired[2], in_.desired[3]);
    }
    log_transitions(trg);

    // 4a. To the model. pstream_send never blocks; with "send most recent" only the newest
    //     packet is kept if the model is slow. While no client is connected the send fails;
    //     that is expected before the model starts, so it is only logged after a drop of an
    //     established link.
    const IoStatus s = server_.send(pkt);
    if (s == IoStatus::ERROR) {
      if (!send_failing_ && link_ == LinkState::CONNECTED) {
        RCLCPP_WARN(get_logger(), "send to the model failed (%d)", server_.last_error());
      }
      send_failing_ = true;
    } else {
      send_failing_ = false;
    }

    // 4b. From the model: one double, the timestamp it received one model step (1 ms) earlier.
    //     Round-trip latency = current timestamp - echoed timestamp. A changed value marks a
    //     new echo, so a repeated read of the same value is not published twice.
    p::ReceivePacket rx{};
    if (server_.receive(rx) == IoStatus::OK) {
      const double echo = rx[p::ECHO_TIMESTAMP];
      if (echo > 0.0 && echo != last_echo_) {
        last_echo_ = echo;
        t_echo_ = now;
        Float64 lat;
        lat.data = in_.timestamp - echo;
        pub_latency_->publish(lat);
      }
    }

    // 4c. Stream state (NOT_CONNECTED / CONNECTING / CONNECTED ...), logged on every change.
    const LinkState ls = server_.state();
    if (ls != link_) {
      RCLCPP_INFO(get_logger(), "model link: %s -> %s", to_string(link_), to_string(ls));
      link_ = ls;
    }

    // 5. Diagnostics. ~/packet every cycle (the exact values sent, for logging / plotting);
    //    ~/connected and ~/status at 2 Hz.
    Float64MultiArray out;
    out.layout.dim.resize(1);
    out.layout.dim[0].label =
      "arm,takeoff,estop,joystick_issue,is_tracking,x,y,z,roll,pitch,yaw,"
      "x_des,y_des,z_des,yaw_des,timestamp";
    out.layout.dim[0].size = p::NUM_SEND_UNITS;
    out.layout.dim[0].stride = p::NUM_SEND_UNITS;
    out.data.assign(pkt.begin(), pkt.end());
    pub_packet_->publish(out);

    if (every(t_status_, 0.5, now)) {
      Bool c;
      c.data = link_ == LinkState::CONNECTED;
      pub_connected_->publish(c);
      publish_status(trg, now);
    }

    // 6. While isTracking is 0, say why every 5 s. The model only reports "Optitrack isn't
    //    tracking"; this tells the user which of the three conditions is failing. Silent for
    //    the first 3 s, while the subscriptions are still being matched with the publishers.
    if (!trg.is_tracking && now - t_start_ > 3.0 && every(t_warn_track_, 5.0, now)) {
      RCLCPP_WARN(get_logger(), "isTracking 0 sent to the model: %s", tracking_reason(now).c_str());
    }

    // 7. Longest step since the last status line. A step close to or above the timer period
    //    keeps the single-threaded executor busy with the timer, which can delay or starve the
    //    subscription callbacks.
    const double dt = mono() - now;
    if (dt > step_max_) {
      step_max_ = dt;
    }
  }

  // Why isTracking is 0, in the order a user should check it.
  std::string tracking_reason(double now) const
  {
    char buf[512];
    if (!in_.pose_received || !in_.tracking_received) {
      std::snprintf(
        buf, sizeof(buf),
        "no message received yet on %s%s%s. Check that the tracker name in the topic matches "
        "vrpn_server (launch argument tracker_name), that ROS_DOMAIN_ID is the same on both "
        "machines, and run 'ros2 topic hz <topic>' on the drone",
        !in_.pose_received ? topic_pose_.c_str() : "",
        (!in_.pose_received && !in_.tracking_received) ? " and " : "",
        !in_.tracking_received ? topic_track_.c_str() : "");
    } else if (!in_.is_tracking) {
      std::snprintf(
        buf, sizeof(buf),
        "vrpn_server publishes is_tracking = false on %s (tracker LOST / NOT_FOUND: rigid body "
        "not visible or not streamed by the mocap software). pose_6dof keeps the last pose "
        "while not tracking", topic_track_.c_str());
    } else {
      std::snprintf(
        buf, sizeof(buf),
        "messages arrive too slowly: pose %.2f s old, is_tracking %.2f s old "
        "(watchdog.pose_timeout %.2f s)",
        now - t_pose_, now - t_track_, cfg_.pose_timeout);
    }
    return buf;
  }

  // One human-readable line on ~/status, e.g.
  //   link=CONNECTED echo_age=0.00s | arm=0 takeoff=0 estop=0 joystick_issue=0 tracking=1 |
  //   arm_block=no desired pose yet | desired=none [0.00 0.00 0.00 0.00]
  // echo_age is the time since the last new echo (-1 = never): a growing value means the
  // model stopped answering even if the stream still reports CONNECTED.
  void publish_status(const p::Triggers & trg, double now)
  {
    char buf[640];
    const double echo_age = t_echo_ > 0.0 ? now - t_echo_ : -1.0;
    // -1 = never received
    const double pose_age = in_.pose_received ? now - t_pose_ : -1.0;
    const double track_age = in_.tracking_received ? now - t_track_ : -1.0;
    std::snprintf(
      buf, sizeof(buf),
      "link=%s echo_age=%.2fs | arm=%d takeoff=%d estop=%d joystick_issue=%d tracking=%d | "
      "arm_block=%s | mocap: is_tracking_msg=%d pose_age=%.2fs is_tracking_age=%.2fs | "
      "desired=%s [%.2f %.2f %.2f %.2f] | step_max=%.2fms period=%.2fms",
      to_string(link_), echo_age, trg.arm, trg.takeoff, trg.estop, trg.joystick_issue,
      trg.is_tracking, p::to_string(trg.arm_block), in_.is_tracking, pose_age, track_age,
      desired_source(),
      in_.desired[0], in_.desired[1], in_.desired[2], in_.desired[3],
      step_max_ * 1000.0, period_ * 1000.0);
    step_max_ = 0.0;
    String m;
    m.data = buf;
    pub_status_->publish(m);
  }

  // Logs only the changes of what is sent to the model (not every cycle), so the console shows
  // the sequence of events: arm / takeoff changes, E-stop latch, joystick issue, tracking
  // gained / lost, and the reason arming is withheld.
  void log_transitions(const p::Triggers & t)
  {
    if (first_log_ || t.arm != prev_.arm) {
      RCLCPP_INFO(get_logger(), "arm -> %d", t.arm);
    }
    if (first_log_ || t.takeoff != prev_.takeoff) {
      RCLCPP_INFO(get_logger(), "takeoff -> %d", t.takeoff);
    }
    if (t.estop && !prev_.estop) {
      RCLCPP_ERROR(
        get_logger(), "E-STOP latched: sent to the model until this node restarts "
        "(the model latches it too and stops)");
    }
    if (t.joystick_issue != prev_.joystick_issue) {
      if (t.joystick_issue) {
        RCLCPP_WARN(get_logger(), "joystick issue reported to the model (stale data or radio)");
      } else {
        RCLCPP_INFO(get_logger(), "joystick ok");
      }
    }
    if (!first_log_ && t.is_tracking != prev_.is_tracking) {
      if (t.is_tracking) {
        RCLCPP_INFO(get_logger(), "tracking");
      } else {
        RCLCPP_WARN(get_logger(), "tracking lost (no fresh pose / is_tracking false)");
      }
    }
    if (t.arm_block != prev_.arm_block) {
      RCLCPP_INFO(get_logger(), "arm gate: %s", p::to_string(t.arm_block));
    }
    prev_ = t;
    first_log_ = false;
  }

  // ---------------------------------------------------------------- configuration
  std::string uri_;                                // listen URI (= model -URI_Host)
  p::GateConfig cfg_;                              // watchdog timeouts, desired-pose rule
  std::array<double, 3> des_min_{{0.0, 0.0, 0.0}};  // desired pose box, m
  std::array<double, 3> des_max_{{0.0, 0.0, 0.0}};

  // ---------------------------------------------------------------- state
  StreamServer server_;      // Quanser persistent stream server
  p::TriggerGate gate_;      // E-stop latch + arm interlock (persist across cycles)
  p::Inputs in_;             // latest value of every input topic
  p::Triggers prev_;         // flags sent last cycle, for log_transitions()
  bool first_log_{true};
  LinkState link_{LinkState::NOT_CONNECTED};
  bool send_failing_{false};

  // Steady-clock times (s): node start, last message per input, last new echo, last status.
  double t_start_{0.0}, t_joy_{0.0}, t_pose_{0.0}, t_track_{0.0};
  double t_echo_{-1.0}, last_echo_{0.0}, t_status_{0.0};
  // Rate limiters for the "message ignored / rejected" and "not tracking" warnings.
  double t_warn_joy_{0.0}, t_warn_pose_{0.0}, t_warn_des_{0.0}, t_warn_track_{0.0};
  // Mocap topic names, for the "not tracking" warning.
  std::string topic_pose_, topic_track_;
  // Timer period and longest step since the last status line (s).
  double period_{0.0}, step_max_{0.0};
  // Desired pose: the last valid published one, or the default hover setpoint until then.
  bool desired_from_topic_{false};
  p::Pose4 topic_desired_{{0.0, 0.0, 0.0, 0.0}};
  bool hover_enabled_{true};
  double hover_height_{1.0};
  p::HoverHold hover_;

  rclcpp::Subscription<Float64MultiArray>::SharedPtr sub_joy_, sub_pose_, sub_des_;
  rclcpp::Subscription<Bool>::SharedPtr sub_track_;
  rclcpp::Publisher<Float64MultiArray>::SharedPtr pub_packet_;
  rclcpp::Publisher<Float64>::SharedPtr pub_latency_;
  rclcpp::Publisher<Bool>::SharedPtr pub_connected_;
  rclcpp::Publisher<String>::SharedPtr pub_status_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace qdrone2_hardware

// Entry point. A configuration or stream error in the constructor is printed and the process
// exits with code 1 (the launch file then shows the node as failed). On Ctrl-C, spin returns,
// the node is destroyed and its destructor closes the stream.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<qdrone2_hardware::DroneStackBridge>());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "qdrone2_hardware_node: %s\n", e.what());
    rc = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return rc;
}
