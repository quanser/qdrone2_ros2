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

// Packet layout and trigger gate tests. No ROS, Quanser SDK or model needed.

#include <gtest/gtest.h>

#include <limits>

#include "qdrone2_hardware/stream_protocol.hpp"

namespace p = qdrone2_hardware::protocol;

namespace
{
// Joystick fresh, no issue, desired pose received, tracking: arm switch state as given.
p::Inputs ready(bool arm, bool takeoff = false)
{
  p::Inputs in;
  in.joystick_received = true;
  in.joystick_age = 0.01;
  in.joy_arm = arm ? 1.0 : 0.0;
  in.joy_takeoff = takeoff ? 1.0 : 0.0;
  in.pose_received = true;
  in.pose_age = 0.01;
  in.tracking_received = true;
  in.tracking_age = 0.01;
  in.is_tracking = true;
  in.desired_received = true;
  in.desired = {{0.0, 0.0, 1.0, 0.0}};
  in.timestamp = 2.0;
  return in;
}
}  // namespace

TEST(Layout, SixteenUnitsInModelOrder)
{
  // Root Demux [4 1 6 4] + timestamp at index 16 (1-based) in the model
  EXPECT_EQ(p::NUM_SEND_UNITS, 16u);
  EXPECT_EQ(p::NUM_RECEIVE_UNITS, 1u);
  EXPECT_EQ(p::ARM, 0u);
  EXPECT_EQ(p::TAKEOFF, 1u);
  EXPECT_EQ(p::ESTOP, 2u);
  EXPECT_EQ(p::JOYSTICK_ISSUE, 3u);
  EXPECT_EQ(p::IS_TRACKING, 4u);
  EXPECT_EQ(p::POSE_X, 5u);
  EXPECT_EQ(p::DESIRED_X, 11u);
  EXPECT_EQ(p::TIMESTAMP, 15u);
  EXPECT_EQ(sizeof(p::SendPacket), 128u);
}

TEST(Pack, ValuesLandAtTheirIndices)
{
  p::Inputs in = ready(false);
  in.pose = {{1.0, 2.0, 3.0, 0.1, 0.2, 0.3}};
  in.desired = {{-1.0, -0.5, 1.2, 1.57}};
  in.timestamp = 42.5;
  p::Triggers t;
  t.arm = true;
  t.takeoff = false;
  t.estop = true;
  t.joystick_issue = false;
  t.is_tracking = true;
  const p::SendPacket pk = p::pack(t, in);
  const p::SendPacket expect{{1, 0, 1, 0, 1, 1.0, 2.0, 3.0, 0.1, 0.2, 0.3, -1.0, -0.5, 1.2, 1.57, 42.5}};
  for (std::size_t i = 0; i < pk.size(); ++i) {
    EXPECT_DOUBLE_EQ(pk[i], expect[i]) << "index " << i;
  }
}

TEST(Gate, AllZeroBeforeAnyJoystickMessage)
{
  p::TriggerGate g;
  p::Inputs in;  // nothing received
  const p::Triggers t = g.update(in, p::GateConfig());
  EXPECT_FALSE(t.arm);
  EXPECT_FALSE(t.takeoff);
  EXPECT_FALSE(t.estop);
  EXPECT_FALSE(t.joystick_issue);
  EXPECT_FALSE(t.is_tracking);
  EXPECT_EQ(t.arm_block, p::ArmBlock::NO_JOYSTICK);
}

TEST(Gate, ArmNeedsSwitchSeenOffFirst)
{
  p::TriggerGate g;
  p::GateConfig c;
  // Arm switch already on when the node starts: not passed through
  EXPECT_FALSE(g.update(ready(true), c).arm);
  EXPECT_EQ(g.update(ready(true), c).arm_block, p::ArmBlock::ARM_SWITCH_NOT_RESET);
  // Off, then on: armed
  EXPECT_FALSE(g.update(ready(false), c).arm);
  const p::Triggers t = g.update(ready(true), c);
  EXPECT_TRUE(t.arm);
  EXPECT_EQ(t.arm_block, p::ArmBlock::NONE);
}

TEST(Gate, TakeoffOnlyWithArm)
{
  p::TriggerGate g;
  p::GateConfig c;
  EXPECT_FALSE(g.update(ready(false, true), c).takeoff);
  g.update(ready(false), c);
  const p::Triggers t = g.update(ready(true, true), c);
  EXPECT_TRUE(t.arm);
  EXPECT_TRUE(t.takeoff);
}

TEST(Gate, StaleJoystickIsAnIssueAndDisarms)
{
  p::TriggerGate g;
  p::GateConfig c;
  g.update(ready(false), c);
  EXPECT_TRUE(g.update(ready(true, true), c).arm);
  p::Inputs stale = ready(true, true);
  stale.joystick_age = c.joystick_timeout + 0.01;
  const p::Triggers t = g.update(stale, c);
  EXPECT_FALSE(t.arm);
  EXPECT_FALSE(t.takeoff);
  EXPECT_TRUE(t.joystick_issue);
  EXPECT_EQ(t.arm_block, p::ArmBlock::JOYSTICK_STALE);
  // Data comes back with the switch still on: stays disarmed until switched off and on
  EXPECT_FALSE(g.update(ready(true), c).arm);
  EXPECT_FALSE(g.update(ready(false), c).arm);
  EXPECT_TRUE(g.update(ready(true), c).arm);
}

TEST(Gate, JoystickIssueFlagPassesThrough)
{
  p::TriggerGate g;
  p::GateConfig c;
  p::Inputs in = ready(false);
  in.joy_issue = 1.0;
  const p::Triggers t = g.update(in, c);
  EXPECT_TRUE(t.joystick_issue);
  EXPECT_EQ(t.arm_block, p::ArmBlock::JOYSTICK_ISSUE);
}

TEST(Gate, EstopLatches)
{
  p::TriggerGate g;
  p::GateConfig c;
  g.update(ready(false), c);
  p::Inputs in = ready(true);
  in.joy_estop = 1.0;
  p::Triggers t = g.update(in, c);
  EXPECT_TRUE(t.estop);
  EXPECT_FALSE(t.arm);
  // Button released, stale data, anything: still latched
  t = g.update(ready(false), c);
  EXPECT_TRUE(t.estop);
  p::Inputs stale = ready(false);
  stale.joystick_age = 10.0;
  EXPECT_TRUE(g.update(stale, c).estop);
  EXPECT_FALSE(g.update(ready(true), c).arm);
  EXPECT_TRUE(g.estop_latched());
}

TEST(Gate, DesiredPoseRequiredToArm)
{
  p::TriggerGate g;
  p::GateConfig c;
  p::Inputs in = ready(false);
  in.desired_received = false;
  g.update(in, c);
  in.joy_arm = 1.0;
  p::Triggers t = g.update(in, c);
  EXPECT_FALSE(t.arm);
  EXPECT_EQ(t.arm_block, p::ArmBlock::NO_DESIRED_POSE);
  c.require_desired_pose_to_arm = false;
  g = p::TriggerGate();
  in.joy_arm = 0.0;
  g.update(in, c);
  in.joy_arm = 1.0;
  EXPECT_TRUE(g.update(in, c).arm);
}

TEST(Gate, TrackingNeedsFreshPoseAndFlag)
{
  p::TriggerGate g;
  p::GateConfig c;
  EXPECT_TRUE(g.update(ready(false), c).is_tracking);
  p::Inputs in = ready(false);
  in.is_tracking = false;
  EXPECT_FALSE(g.update(in, c).is_tracking);
  in = ready(false);
  in.pose_age = c.pose_timeout + 0.01;
  EXPECT_FALSE(g.update(in, c).is_tracking);
  in = ready(false);
  in.tracking_age = c.pose_timeout + 0.01;
  EXPECT_FALSE(g.update(in, c).is_tracking);
  in = ready(false);
  in.pose_received = false;
  EXPECT_FALSE(g.update(in, c).is_tracking);
}

TEST(HoverHold, UnsetWithoutTracking)
{
  p::HoverHold h;
  h.update({{1.0, 2.0, 0.1, 0.0, 0.0, 0.5}}, false, false, 1.0);
  EXPECT_FALSE(h.valid());
}

TEST(HoverHold, FollowsWhileDisarmedThenFreezesOnArm)
{
  p::HoverHold h;
  h.update({{1.0, 2.0, 0.05, 0.1, 0.2, 0.5}}, false, true, 1.0);
  ASSERT_TRUE(h.valid());
  EXPECT_EQ(h.setpoint(), (p::Pose4{{1.0, 2.0, 1.0, 0.5}}));  // x, y, height, yaw
  // Drone moved on the ground: setpoint follows
  h.update({{-0.5, 0.3, 0.05, 0.0, 0.0, -1.0}}, false, true, 1.0);
  EXPECT_EQ(h.setpoint(), (p::Pose4{{-0.5, 0.3, 1.0, -1.0}}));
  // Armed: frozen even as the measured pose changes during takeoff
  h.update({{-0.4, 0.4, 0.8, 0.0, 0.0, -0.9}}, true, true, 1.0);
  EXPECT_EQ(h.setpoint(), (p::Pose4{{-0.5, 0.3, 1.0, -1.0}}));
  // Tracking lost while disarmed: keeps the last point
  h.update({{5.0, 5.0, 0.0, 0.0, 0.0, 0.0}}, false, false, 1.0);
  EXPECT_EQ(h.setpoint(), (p::Pose4{{-0.5, 0.3, 1.0, -1.0}}));
}

TEST(HoverHold, IgnoresNonFinitePose)
{
  p::HoverHold h;
  h.update({{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0, 0.0, 0.0}}, false, true, 1.0);
  EXPECT_FALSE(h.valid());
}

TEST(HoverHold, ValidSetpointLetsTheGateArm)
{
  // The node marks desired_received when the hover point is valid; the gate then arms.
  p::HoverHold h;
  h.update({{0.0, 0.0, 0.05, 0.0, 0.0, 0.0}}, false, true, 1.0);
  p::TriggerGate g;
  p::GateConfig c;
  p::Inputs in = ready(false);
  in.desired_received = h.valid();
  in.desired = h.setpoint();
  g.update(in, c);
  in.joy_arm = 1.0;
  EXPECT_TRUE(g.update(in, c).arm);
  EXPECT_DOUBLE_EQ(p::pack(g.update(in, c), in)[p::DESIRED_X + 2], 1.0);
}

TEST(DesiredPose, Validation)
{
  const std::array<double, 3> lo{{-2.0, -2.0, 0.0}};
  const std::array<double, 3> hi{{2.0, 2.0, 2.5}};
  EXPECT_TRUE(p::desired_pose_valid({{0.0, 0.0, 1.0, 3.0}}, lo, hi));
  EXPECT_TRUE(p::desired_pose_valid({{2.0, -2.0, 2.5, -10.0}}, lo, hi));  // yaw unbounded (unwrapped)
  EXPECT_FALSE(p::desired_pose_valid({{2.1, 0.0, 1.0, 0.0}}, lo, hi));
  EXPECT_FALSE(p::desired_pose_valid({{0.0, 0.0, -0.1, 0.0}}, lo, hi));
  EXPECT_FALSE(p::desired_pose_valid({{0.0, 0.0, 2.6, 0.0}}, lo, hi));
  EXPECT_FALSE(p::desired_pose_valid(
      {{0.0, 0.0, 1.0, std::numeric_limits<double>::quiet_NaN()}}, lo, hi));
  EXPECT_FALSE(p::desired_pose_valid(
      {{std::numeric_limits<double>::infinity(), 0.0, 1.0, 0.0}}, lo, hi));
}
