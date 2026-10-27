// Copyright 2026 The small_gicp_relocalization contributors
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

// SPDX-License-Identifier: Apache-2.0
// Independent implementation of the Scan Context algorithm (Kim and Kim, IROS 2018).
#ifndef SMALL_GICP_RELOCALIZATION__SCAN_CONTEXT_HPP_
#define SMALL_GICP_RELOCALIZATION__SCAN_CONTEXT_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace small_gicp_relocalization::scan_context
{

struct Config
{
  int rings = 20;
  int sectors = 60;
  double min_radius = 0.5;
  double max_radius = 20.0;
  double min_height = -2.0;
  double max_height = 4.0;
  int min_points = 100;
  int min_occupied_sectors = 10;
};

struct Descriptor
{
  Eigen::MatrixXf heights;
  Eigen::VectorXf ring_key;
};

struct Keyframe
{
  Eigen::Isometry3d map_T_anchor = Eigen::Isometry3d::Identity();
  Descriptor descriptor;
};

struct Match
{
  std::size_t index = 0;
  double distance = 1.0;
  // Rotation taking query-anchor points into the reference-anchor frame.
  double yaw = 0.0;
  double overlap = 0.0;
};

struct Database
{
  Config config;
  std::vector<Keyframe> keyframes;

  std::vector<Match> query(
    const Descriptor & descriptor, std::size_t max_candidates = 5,
    double max_distance = 0.2, double min_overlap = 0.35) const;
};

void validateConfig(const Config & config);
std::optional<Descriptor> describe(
  const std::vector<Eigen::Vector3f> & points, const Config & config);
Eigen::Isometry3d gravityAlignedPose(const Eigen::Isometry3d & world_T_body);
std::string databasePath(const std::string & pcd_path);
// The database is bound to the exact PCD bytes. Loading a stale, truncated or
// inconsistent database throws, allowing the caller to retain manual seeding.
void saveDatabase(
  const std::string & path, const Database & database, const std::string & pcd_path);
Database loadDatabase(const std::string & path, const std::string & pcd_path);

struct Query
{
  Descriptor descriptor;
  Eigen::Isometry3d odom_T_anchor = Eigen::Isometry3d::Identity();
  std::int64_t stamp_ns = 0;
};

// A bounded motion-compensated window. Both recording and localization use this
// path, with exact-stamp odom<-body TF and the untrimmed, deskewed body cloud.
class ScanWindow
{
public:
  explicit ScanWindow(double duration_seconds = 0.5, std::size_t max_points = 150000);
  void clear();
  void add(
    const std::vector<Eigen::Vector3f> & body_points,
    const Eigen::Isometry3d & odom_T_body, std::int64_t stamp_ns);
  std::optional<Query> query(const Config & config) const;

private:
  struct Scan
  {
    std::vector<Eigen::Vector3f> odom_points;
    std::int64_t stamp_ns;
  };
  std::deque<Scan> scans_;
  Eigen::Isometry3d latest_pose_ = Eigen::Isometry3d::Identity();
  std::int64_t duration_ns_;
  std::size_t max_points_;
  std::size_t point_count_ = 0;
};

}  // namespace small_gicp_relocalization::scan_context

#endif  // SMALL_GICP_RELOCALIZATION__SCAN_CONTEXT_HPP_
