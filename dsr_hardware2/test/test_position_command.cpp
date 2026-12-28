// Copyright (c) 2026 Doosan Robotics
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

#include <gmock/gmock.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "dsr_hardware2/position_command.hpp"

using dsr_hardware2::positionCommandRunning;

namespace
{
// Stands in for write() and the robot: every cycle remembers its command, and only a running command is sent.
struct FakeRobot
{
  std::vector<double> previous = std::vector<double>(6, 0.0);
  std::vector<double> sent = std::vector<double>(6, 0.0);
  int sends = 0;

  void write(const std::vector<double> & command)
  {
    if (positionCommandRunning(previous, command)) {
      sent = command;
      ++sends;
    }
    previous = command;
  }
};

// Moves joint 1 at the given speed for the given time at 100 Hz, and returns the farthest the robot was left behind.
double farthest_behind(FakeRobot & robot, double rad_per_s, double seconds)
{
  std::vector<double> command = robot.previous;
  const double start = command[0];
  double behind = 0.0;
  for (int cycle = 1; cycle <= static_cast<int>(seconds * 100); ++cycle) {
    command[0] = start + rad_per_s * cycle / 100.0;
    robot.write(command);
    behind = std::max(behind, std::abs(command[0] - robot.sent[0]));
  }
  return behind;
}
}  // namespace

TEST(PositionCommand, SlowMoveReachesTheRobot)
{
  FakeRobot robot;
  EXPECT_LT(farthest_behind(robot, 0.005, 30.0), 0.001);
}

TEST(PositionCommand, UsualMoveReachesTheRobot)
{
  FakeRobot robot;
  EXPECT_LT(farthest_behind(robot, 0.5, 2.0), 0.001);
}

TEST(PositionCommand, NothingIsSentAtRest)
{
  FakeRobot robot;
  farthest_behind(robot, 0.5, 2.0);
  const int sends = robot.sends;
  const std::vector<double> held = robot.previous;
  for (int cycle = 0; cycle < 1000; ++cycle) {
    robot.write(held);
  }
  EXPECT_EQ(robot.sends, sends);
}
