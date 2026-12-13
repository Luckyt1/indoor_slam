// Copyright 2026 BXI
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

#ifndef SMALL_GICP_RELOCALIZATION__YAW_HYPOTHESES_HPP_
#define SMALL_GICP_RELOCALIZATION__YAW_HYPOTHESES_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace small_gicp_relocalization
{

inline bool cachedScanIsFresh(double age, double timeout)
{
  return std::isfinite(age) && age >= 0.0 && age < timeout;
}

// Compare fitness only inside the 2% band around the actual highest inlier ratio.
inline int selectYawHypothesis(
  const std::vector<std::pair<double, double>> & scores, double minimum_ratio)
{
  double peak_ratio = -1.0;
  for (const auto & score : scores) {
    if (std::isfinite(score.first) && std::isfinite(score.second) &&
      score.first >= minimum_ratio && score.second >= 0.0)
    {
      peak_ratio = std::max(peak_ratio, score.first);
    }
  }
  int best = -1;
  double best_fitness = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < scores.size(); ++i) {
    const auto & score = scores[i];
    if (std::isfinite(score.first) && score.first >= minimum_ratio &&
      score.first >= peak_ratio - 0.02 && score.second >= 0.0 && score.second < best_fitness)
    {
      best = static_cast<int>(i);
      best_fitness = score.second;
    }
  }
  return best;
}

}  // namespace small_gicp_relocalization
#endif  // SMALL_GICP_RELOCALIZATION__YAW_HYPOTHESES_HPP_
