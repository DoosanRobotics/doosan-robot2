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

#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

namespace dsr_hardware2
{
// True when the position command changed since the previous cycle, by however little. A lower limit here would lose a slow move:
// the caller remembers every new command, so changes that are too small to send never add up to one that is.
inline bool positionCommandRunning(const std::vector<double> & lhs, const std::vector<double> & rhs)
{
  double var = 0;
  for (size_t i = 0; i < lhs.size(); i++) {
    var += std::abs(lhs[i] - rhs[i]);
  }
  return var > 0;
}
}  // namespace dsr_hardware2
