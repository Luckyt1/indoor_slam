// Copyright 2025 Lihan Chen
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

#ifndef SMALL_GICP_RELOCALIZATION__TRANSFORM_SMOOTHING_HPP_
#define SMALL_GICP_RELOCALIZATION__TRANSFORM_SMOOTHING_HPP_

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{

inline Eigen::Isometry3d stepTowardTransform(
  const Eigen::Isometry3d & current, const Eigen::Isometry3d & target,
  double max_translation_step, double max_rotation_step)
{
  Eigen::Isometry3d next = current;
  const Eigen::Vector3d translation_delta = target.translation() - current.translation();
  const double translation_distance = translation_delta.norm();
  next.translation() += translation_distance > max_translation_step
    ? translation_delta * (max_translation_step / translation_distance)
    : translation_delta;

  Eigen::Quaterniond current_rotation(current.rotation());
  Eigen::Quaterniond target_rotation(target.rotation());
  current_rotation.normalize();
  target_rotation.normalize();
  const double rotation_distance = current_rotation.angularDistance(target_rotation);
  const double rotation_fraction = rotation_distance > max_rotation_step
    ? max_rotation_step / rotation_distance
    : 1.0;
  next.linear() = current_rotation.slerp(rotation_fraction, target_rotation)
    .normalized().toRotationMatrix();
  return next;
}

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__TRANSFORM_SMOOTHING_HPP_
