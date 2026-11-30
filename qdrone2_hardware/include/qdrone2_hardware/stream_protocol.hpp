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

// Wire protocol between this node (persistent stream SERVER) and the QUARC model
// QD2_DroneStack_PID_2021a (Stream Client in the "Communication" subsystem).
//
// Header only and free of ROS and Quanser includes, so the packing and the trigger
// gating can be unit tested without the SDK or a running model.
// See docs/stream_protocol.md for the model block behind every index.

#ifndef QDRONE2_HARDWARE__STREAM_PROTOCOL_HPP_
#define QDRONE2_HARDWARE__STREAM_PROTOCOL_HPP_

#include <array>
#include <cmath>
#include <cstddef>

namespace qdrone2_hardware
{
namespace protocol
{

// ROS -> RT: 16 doubles, little endian, no dimension header.
// Model: Stream Client default_value = zeros(1,16); root Demux Outputs = [4 1 6 4];
// Selector [16] picks the timestamp.
constexpr std::size_t NUM_SEND_UNITS = 16;
// RT -> ROS: 1 double, the received timestamp echoed back through a Memory block.
constexpr std::size_t NUM_RECEIVE_UNITS = 1;

// Triggers (0,1) [4]: COMMANDER > STATE MACHINE SIGNALS > Demux1 [1 1 1 1]
constexpr std::size_t ARM = 0;             // Arm/Disarm      -> SM_logic trigger_1
constexpr std::size_t TAKEOFF = 1;         // Takeoff/Land    -> SM_logic trigger_2
constexpr std::size_t ESTOP = 2;           // Emergency Stop  -> Latch E-Stop -> E_abort
constexpr std::size_t JOYSTICK_ISSUE = 3;  // Joystick Issue  -> SM_logic joystick_issue
// isTracking (0,1)
constexpr std::size_t IS_TRACKING = 4;
// IF Measured Pose (m, rad) [6]: x, y, z, roll, pitch, yaw (Research Studio Frame)
constexpr std::size_t POSE_X = 5;
constexpr std::size_t POSE_LEN = 6;
// IF Desired Pose (m, rad) [4]: x, y, z, yaw
constexpr std::size_t DESIRED_X = 11;
constexpr std::size_t DESIRED_LEN = 4;
// Mission server time (s). Must change every packet and be > 0: the model flags
// "data loss" when it stays constant (Detect Communication Loss, threshold 0.5 s).
constexpr std::size_t TIMESTAMP = 15;
constexpr std::size_t ECHO_TIMESTAMP = 0;  // index in the receive packet

static_assert(DESIRED_X + DESIRED_LEN == TIMESTAMP, "layout must be contiguous");
static_assert(TIMESTAMP + 1 == NUM_SEND_UNITS, "layout must cover 16 units");

using SendPacket = std::array<double, NUM_SEND_UNITS>;
using ReceivePacket = std::array<double, NUM_RECEIVE_UNITS>;
using Pose6 = std::array<double, POSE_LEN>;
using Pose4 = std::array<double, DESIRED_LEN>;

// Latest data from the ROS side. Ages are seconds since the message arrived.
struct Inputs
{
  // /mission/joystick/signals: [arm, takeoff, estop, issue, issue, forward, turn]
  bool joystick_received{false};
  double joystick_age{0.0};
  double joy_arm{0.0};
  double joy_takeoff{0.0};
  double joy_estop{0.0};
  double joy_issue{0.0};

  // /mission/mocap/<tracker>/pose_6dof and /is_tracking
  bool pose_received{false};
  double pose_age{0.0};
  Pose6 pose{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  bool tracking_received{false};
  double tracking_age{0.0};
  bool is_tracking{false};

  // /mission/desired_pose: [x, y, z, yaw]
  bool desired_received{false};
  Pose4 desired{{0.0, 0.0, 0.0, 0.0}};

  double timestamp{0.0};
};

struct GateConfig
{
  double joystick_timeout{0.5};  // s without joystick data -> joystick issue
  double pose_timeout{0.2};      // s without pose / is_tracking -> isTracking = 0
  bool require_desired_pose_to_arm{true};
};

// Why arming is currently withheld (for the status topic). NONE = arm passes through.
enum class ArmBlock
{
  NONE,
  NO_JOYSTICK,        // never received joystick data
  JOYSTICK_STALE,     // joystick data older than joystick_timeout
  JOYSTICK_ISSUE,     // joystick node reports an issue (radio off / receiver lost)
  ESTOP_LATCHED,      // E-stop seen; restart the node and the model
  NO_DESIRED_POSE,    // require_desired_pose_to_arm and no valid desired pose yet
  ARM_SWITCH_NOT_RESET,  // arm switch was on while blocked: switch it off, then on
};

inline const char * to_string(ArmBlock b)
{
  switch (b) {
    case ArmBlock::NONE: return "none";
    case ArmBlock::NO_JOYSTICK: return "no joystick data";
    case ArmBlock::JOYSTICK_STALE: return "joystick data stale";
    case ArmBlock::JOYSTICK_ISSUE: return "joystick issue";
    case ArmBlock::ESTOP_LATCHED: return "E-stop latched (restart node and model)";
    case ArmBlock::NO_DESIRED_POSE:
      return "no desired pose yet (none published, and no hover point without tracking)";
    case ArmBlock::ARM_SWITCH_NOT_RESET: return "arm switch must be turned off, then on";
  }
  return "?";
}

struct Triggers
{
  bool arm{false};
  bool takeoff{false};
  bool estop{false};
  bool joystick_issue{false};
  bool is_tracking{false};
  ArmBlock arm_block{ArmBlock::NO_JOYSTICK};
};

inline bool finite_all(const double * v, std::size_t n)
{
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(v[i])) {
      return false;
    }
  }
  return true;
}

// Desired pose accepted only when finite and x, y, z inside [lo, hi].
inline bool desired_pose_valid(
  const Pose4 & d, const std::array<double, 3> & lo, const std::array<double, 3> & hi)
{
  if (!finite_all(d.data(), d.size())) {
    return false;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    if (d[i] < lo[i] || d[i] > hi[i]) {
      return false;
    }
  }
  return true;
}

// Turns the joystick, pose and desired pose state into the four trigger bits and
// isTracking. Holds two pieces of state: the E-stop latch and the arm interlock.
//
//  * Before the first joystick message every trigger is 0, as joytsick_node.py sends
//    before its first valid sample: the model stays in IDLE and cannot arm.
//  * After that, joystick data older than joystick_timeout is reported as a joystick
//    issue with arm and takeoff forced to 0 (the model's own joystick-loss handling).
//  * E-stop latches in this node (the model also latches it).
//  * Arm passes only while nothing blocks it AND the arm switch has been seen OFF since
//    the last block, so lifting a block never arms the drone without a new arm action.
//  * Takeoff passes only together with arm.
class TriggerGate
{
public:
  Triggers update(const Inputs & in, const GateConfig & cfg)
  {
    Triggers t;
    const bool joy_fresh = in.joystick_received && in.joystick_age <= cfg.joystick_timeout;
    const bool raw_arm = joy_fresh && in.joy_arm >= 0.5;
    const bool raw_takeoff = joy_fresh && in.joy_takeoff >= 0.5;

    if (in.joystick_received && in.joy_estop >= 0.5) {
      estop_latched_ = true;
    }
    t.estop = estop_latched_;
    t.joystick_issue = in.joystick_received && (!joy_fresh || in.joy_issue >= 0.5);

    ArmBlock block = ArmBlock::NONE;
    if (!in.joystick_received) {
      block = ArmBlock::NO_JOYSTICK;
    } else if (!joy_fresh) {
      block = ArmBlock::JOYSTICK_STALE;
    } else if (in.joy_issue >= 0.5) {
      block = ArmBlock::JOYSTICK_ISSUE;
    } else if (estop_latched_) {
      block = ArmBlock::ESTOP_LATCHED;
    } else if (cfg.require_desired_pose_to_arm && !in.desired_received) {
      block = ArmBlock::NO_DESIRED_POSE;
    }

    if (block != ArmBlock::NONE) {
      arm_permitted_ = false;
    } else if (!raw_arm) {
      arm_permitted_ = true;
    }
    if (block == ArmBlock::NONE && !arm_permitted_) {
      block = ArmBlock::ARM_SWITCH_NOT_RESET;
    }

    t.arm = block == ArmBlock::NONE && raw_arm;
    t.takeoff = t.arm && raw_takeoff;
    t.arm_block = block;

    t.is_tracking = in.is_tracking &&
      in.pose_received && in.pose_age <= cfg.pose_timeout &&
      in.tracking_received && in.tracking_age <= cfg.pose_timeout;
    return t;
  }

  bool estop_latched() const {return estop_latched_;}

private:
  bool estop_latched_{false};
  // true once the arm switch has been seen off with nothing blocking; false while blocked
  bool arm_permitted_{false};
};

// Default desired pose used until a desired pose is published: hover `height` metres above
// the point where the drone is when it is armed, keeping its heading.
//
//  * While disarmed and tracking, the setpoint follows the measured pose:
//    [x_meas, y_meas, height, yaw_meas].
//  * Once arm is sent, the setpoint is frozen, so the drone takes off straight up and
//    holds that point.
//  * Without tracking it is never set, so arming stays blocked (no hover point known).
class HoverHold
{
public:
  // `armed` and `tracking` are the bits sent to the model on the previous cycle.
  void update(const Pose6 & measured, bool armed, bool tracking, double height)
  {
    if (!armed && tracking && finite_all(measured.data(), measured.size())) {
      setpoint_ = {{measured[0], measured[1], height, measured[5]}};
      valid_ = true;
    }
  }

  bool valid() const {return valid_;}
  const Pose4 & setpoint() const {return setpoint_;}

private:
  bool valid_{false};
  Pose4 setpoint_{{0.0, 0.0, 0.0, 0.0}};
};

inline SendPacket pack(const Triggers & t, const Inputs & in)
{
  SendPacket p{};
  p[ARM] = t.arm ? 1.0 : 0.0;
  p[TAKEOFF] = t.takeoff ? 1.0 : 0.0;
  p[ESTOP] = t.estop ? 1.0 : 0.0;
  p[JOYSTICK_ISSUE] = t.joystick_issue ? 1.0 : 0.0;
  p[IS_TRACKING] = t.is_tracking ? 1.0 : 0.0;
  for (std::size_t i = 0; i < POSE_LEN; ++i) {
    p[POSE_X + i] = in.pose[i];
  }
  for (std::size_t i = 0; i < DESIRED_LEN; ++i) {
    p[DESIRED_X + i] = in.desired[i];
  }
  p[TIMESTAMP] = in.timestamp;
  return p;
}

}  // namespace protocol
}  // namespace qdrone2_hardware

#endif  // QDRONE2_HARDWARE__STREAM_PROTOCOL_HPP_
