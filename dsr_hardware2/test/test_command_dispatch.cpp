// Copyright (c) 2026 Contributors to doosan-robot2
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

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

#include "dsr_hardware2/dsr_hw_interface2.h"

namespace
{
bool accept_command;
unsigned real_calls;
unsigned virtual_calls;
std::array<float, NUM_JOINT> submitted_positions;
RT_OUTPUT_DATA_LIST feedback;
enum class Feedback { advancing, missing, frozen, backwards };
Feedback feedback_mode;
}

namespace DRAFramework
{
extern "C" LPRT_OUTPUT_DATA_LIST _read_data_rt(LPROBOTCONTROL)
{
  if (feedback_mode == Feedback::missing) {
    return nullptr;
  }
  if (feedback_mode == Feedback::advancing) {
    feedback.time_stamp += 0.001;
  } else if (feedback_mode == Feedback::backwards) {
    feedback.time_stamp -= 0.001;
  }
  return &feedback;
}

extern "C" bool _servoj_rt(LPROBOTCONTROL, float pos[], float[], float[], float)
{
  ++real_calls;
  std::copy_n(pos, NUM_JOINT, submitted_positions.begin());
  return accept_command;
}

extern "C" bool _amovej_ex(
  LPROBOTCONTROL, float pos[], float[], float[], float, MOVE_MODE, BLENDING_SPEED_TYPE)
{
  ++virtual_calls;
  std::copy_n(pos, NUM_JOINT, submitted_positions.begin());
  return accept_command;
}
}

namespace dsr_hardware2
{
class CommandDispatchTestPeer : public ::testing::TestWithParam<std::string>
{
protected:
  void SetUp() override
  {
    // Exercise write() without running on_init(), which connects and enables the robot.
    hw.mode_ = GetParam();
    hw.update_rate_ = 200;
    hw.joint_position_.assign(NUM_JOINT, 0.0);
    hw.joint_position_command_.assign(NUM_JOINT, 0.0);
    hw.joint_velocities_command_.assign(NUM_JOINT, 0.0);
    hw.pre_joint_position_command_.assign(NUM_JOINT, 0.0);
    real_calls = virtual_calls = 0;
    accept_command = true;
    submitted_positions.fill(0.0f);
    feedback = {};
    feedback.time_stamp = 10.0;
    feedback_mode = Feedback::advancing;
    ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  }

  void tick(double period = 0.005)
  {
    ASSERT_EQ(hw.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(period)), return_type::OK);
  }

  void target(double value) {hw.joint_position_command_[0] = value;}
  double previous() const {return hw.pre_joint_position_command_[0];}
  unsigned calls() const {return real_calls + virtual_calls;}
  DRHWInterface hw;
};

TEST_P(CommandDispatchTestPeer, SmallIncrementsAccumulate)
{
  for (int i = 1; i <= 3; ++i) {
    target(i * 0.00003);
    tick();
  }
  EXPECT_EQ(calls(), 0u);
  EXPECT_DOUBLE_EQ(previous(), 0.0);
  target(0.00012);
  tick();
  EXPECT_EQ(calls(), 1u);
  EXPECT_DOUBLE_EQ(previous(), 0.00012);
  EXPECT_NEAR(submitted_positions[0], 0.00012 * 180.0 / M_PI, 1e-6);
  tick();
  EXPECT_EQ(calls(), 1u);
  EXPECT_EQ(real_calls, GetParam() == "real" ? 1u : 0u);
  EXPECT_EQ(virtual_calls, GetParam() == "virtual" ? 1u : 0u);
}

TEST_P(CommandDispatchTestPeer, FailedSubmissionDoesNotAdvanceReference)
{
  target(0.001);
  accept_command = false;
  tick();
  EXPECT_EQ(calls(), 1u);
  EXPECT_DOUBLE_EQ(previous(), 0.0);
  accept_command = true;
  tick();
  EXPECT_EQ(calls(), 2u);
  EXPECT_DOUBLE_EQ(previous(), 0.001);
  tick();
  EXPECT_EQ(calls(), 2u);
}

TEST_P(CommandDispatchTestPeer, RetryUsesCurrentTargetAndRespectsPeriodGuard)
{
  target(0.001);
  accept_command = false;
  tick();
  EXPECT_EQ(calls(), 1u);
  EXPECT_DOUBLE_EQ(previous(), 0.0);
  target(0.002);
  accept_command = true;
  tick(0.1);
  EXPECT_EQ(calls(), 1u);
  EXPECT_DOUBLE_EQ(previous(), 0.0);
  tick();
  EXPECT_EQ(calls(), 2u);
  EXPECT_DOUBLE_EQ(previous(), 0.002);
  EXPECT_NEAR(submitted_positions[0], 0.002 * 180.0 / M_PI, 1e-5);
}

TEST_P(CommandDispatchTestPeer, ReturningToPreviousTargetDoesNotResendFailedTarget)
{
  target(0.001);
  accept_command = false;
  tick();
  ASSERT_EQ(calls(), 1u);
  target(0.0);
  accept_command = true;
  tick();
  EXPECT_EQ(calls(), 1u);
  EXPECT_DOUBLE_EQ(previous(), 0.0);
}

INSTANTIATE_TEST_SUITE_P(
  Modes, CommandDispatchTestPeer, ::testing::Values("real", "virtual"));

class StartupSyncTestPeer : public ::testing::Test
{
protected:
  void SetUp() override
  {
    hw.mode_ = "real";
    hw.update_rate_ = 200;
    hw.ignored_joints_.insert(3);  // P3020's fixed joint.
    hw.joint_position_.assign(5, 0.0);
    hw.joint_position_command_.assign(5, 0.0);
    hw.pre_joint_position_command_.assign(5, 0.0);
    hw.joint_velocities_command_.assign(5, 0.0);
    for (const auto *name : {"joint_1", "joint_2", "joint_3", "joint_5", "joint_6"}) {
      hw.joint_interfaces["position"].push_back(name);
      hw.joint_comm_interfaces["position"].push_back(name);
    }

    feedback = {};
    feedback.time_stamp = 10.0;
    feedback_mode = Feedback::advancing;
    for (size_t i = 0; i < NUM_JOINT; ++i) {
      feedback.actual_joint_position[i] = -30.0f + 25.0f * i;
    }
    feedback.actual_joint_position[3] = std::numeric_limits<float>::quiet_NaN();
    real_calls = 0;
    accept_command = true;
  }

  void tick()
  {
    ASSERT_EQ(hw.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.005)), return_type::OK);
  }

  DRHWInterface hw;
};

TEST_F(StartupSyncTestPeer, ActivationSeedsExportedHandlesAndHoldDoesNotSend)
{
  auto commands = hw.export_command_interfaces();
  auto states = hw.export_state_interfaces();
  ASSERT_TRUE(commands[0].set_value(0.5));
  tick();
  EXPECT_EQ(real_calls, 0u);

  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  for (size_t i = 0; i < commands.size(); ++i) {
    const auto value = commands[i].get_optional();
    ASSERT_TRUE(value.has_value());
    EXPECT_NEAR(*value, feedback.actual_joint_position[i < 3 ? i : i + 1] * M_PI / 180.0, 1e-7);
    EXPECT_EQ(states[i].get_optional(), value);
  }
  tick();
  EXPECT_EQ(real_calls, 0u);

  ASSERT_EQ(hw.on_deactivate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(commands[0].set_value(0.5));
  tick();
  EXPECT_EQ(real_calls, 0u);
  feedback.actual_joint_position[0] = 12.0f;
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(commands[0].get_optional().has_value());
  EXPECT_NEAR(*commands[0].get_optional(), 12.0 * M_PI / 180.0, 1e-7);
  tick();
  EXPECT_EQ(real_calls, 0u);
}

TEST_F(StartupSyncTestPeer, UnusableFeedbackPreventsActivationAndDispatch)
{
  auto commands = hw.export_command_interfaces();
  ASSERT_TRUE(commands[0].set_value(0.5));
  for (auto mode : {Feedback::missing, Feedback::frozen, Feedback::backwards, Feedback::advancing}) {
    SCOPED_TRACE(static_cast<int>(mode));
    feedback_mode = mode;
    if (mode == Feedback::advancing) {
      feedback.actual_joint_position[0] = std::numeric_limits<float>::quiet_NaN();
    }
    EXPECT_EQ(hw.on_activate(rclcpp_lifecycle::State{}), CallbackReturn::FAILURE);
    EXPECT_EQ(commands[0].get_optional(), 0.5);
    tick();
    EXPECT_EQ(real_calls, 0u);
  }
}
}
