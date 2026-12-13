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
#include "small_gicp_relocalization/scan_context.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace small_gicp_relocalization::scan_context
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr std::uint64_t kHashBasis = 14695981039346656037ULL;
constexpr std::uint64_t kHashPrime = 1099511628211ULL;
constexpr std::uint32_t kVersion = 1;
constexpr std::size_t kMaxKeyframes = 20000;
constexpr std::size_t kMaxCells = 24000000;
constexpr std::uint64_t kHeaderAndChecksumBytes = 88;
constexpr std::array<char, 8> kMagic = {'B', 'X', 'I', 'S', 'C', 'D', 'B', '\0'};

void hashBytes(std::uint64_t & hash, const char * bytes, std::size_t size)
{
  for (std::size_t i = 0; i < size; ++i) {
    hash ^= static_cast<unsigned char>(bytes[i]);
    hash *= kHashPrime;
  }
}

bool validPose(const Eigen::Isometry3d & pose)
{
  return pose.matrix().allFinite() &&
         pose.matrix().row(3).isApprox(Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0), 1e-9) &&
         (pose.linear().transpose() * pose.linear()).isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
         std::abs(pose.linear().determinant() - 1.0) <= 1e-6;
}

bool validDescriptor(const Descriptor & descriptor, const Config & config)
{
  if (descriptor.heights.rows() != config.rings ||
      descriptor.heights.cols() != config.sectors ||
      descriptor.ring_key.size() != config.rings ||
      !descriptor.heights.allFinite() || !descriptor.ring_key.allFinite()) {
    return false;
  }
  const float max_height = static_cast<float>(config.max_height - config.min_height + 0.001);
  if ((descriptor.heights.array() < 0.0f).any() ||
      (descriptor.heights.array() > max_height + 1e-5f).any()) {
    return false;
  }
  return descriptor.ring_key.isApprox(descriptor.heights.rowwise().mean(), 1e-5f);
}

int occupiedSectors(const Descriptor & descriptor)
{
  int occupied = 0;
  for (Eigen::Index col = 0; col < descriptor.heights.cols(); ++col) {
    if (descriptor.heights.col(col).squaredNorm() > 0.0f) {
      ++occupied;
    }
  }
  return occupied;
}

std::pair<std::uint64_t, std::uint64_t> fingerprint(const std::string & path)
{
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("Scan Context prior PCD is not a regular file: " + path);
  }
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("Cannot read Scan Context prior PCD: " + path);
  }
  std::array<char, 65536> buffer{};
  std::uint64_t bytes = 0;
  std::uint64_t hash = kHashBasis;
  while (stream) {
    stream.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const auto count = stream.gcount();
    if (count > 0) {
      hashBytes(hash, buffer.data(), static_cast<std::size_t>(count));
      bytes += static_cast<std::uint64_t>(count);
    }
  }
  if (!stream.eof() || stream.bad() || bytes == 0) {
    throw std::runtime_error("Cannot fingerprint empty or unreadable prior PCD: " + path);
  }
  return {bytes, hash};
}

// Fixed-width little-endian encoding avoids ABI, padding and Eigen layout dependencies.
class Writer
{
public:
  explicit Writer(const std::string & path) : stream_(path, std::ios::binary | std::ios::trunc)
  {
    if (!stream_) {
      throw std::runtime_error("Cannot create Scan Context database: " + path);
    }
  }

  void bytes(const char * data, std::size_t size, bool checksum = true)
  {
    stream_.write(data, static_cast<std::streamsize>(size));
    if (!stream_) {
      throw std::runtime_error("Failed writing Scan Context database");
    }
    if (checksum) {
      hashBytes(hash_, data, size);
    }
  }

  template<typename UInt>
  void integer(UInt value, bool checksum = true)
  {
    std::array<char, sizeof(UInt)> data{};
    for (std::size_t i = 0; i < sizeof(UInt); ++i) {
      data[i] = static_cast<char>((value >> (8 * i)) & 0xff);
    }
    bytes(data.data(), data.size(), checksum);
  }

  void number(double value)
  {
    std::uint64_t bits;
    static_assert(sizeof(value) == sizeof(bits));
    std::memcpy(&bits, &value, sizeof(bits));
    integer(bits);
  }

  void number(float value)
  {
    std::uint32_t bits;
    static_assert(sizeof(value) == sizeof(bits));
    std::memcpy(&bits, &value, sizeof(bits));
    integer(bits);
  }

  void finish()
  {
    integer(hash_, false);
    stream_.flush();
    if (!stream_) {
      throw std::runtime_error("Failed flushing Scan Context database");
    }
    stream_.close();
    if (stream_.fail()) {
      throw std::runtime_error("Failed closing Scan Context database");
    }
  }

private:
  std::ofstream stream_;
  std::uint64_t hash_ = kHashBasis;
};

class Reader
{
public:
  explicit Reader(const std::string & path) : stream_(path, std::ios::binary)
  {
    if (!stream_) {
      throw std::runtime_error("Cannot open Scan Context database: " + path);
    }
  }

  void bytes(char * data, std::size_t size, bool checksum = true)
  {
    stream_.read(data, static_cast<std::streamsize>(size));
    if (!stream_) {
      throw std::runtime_error("Truncated Scan Context database");
    }
    if (checksum) {
      hashBytes(hash_, data, size);
    }
  }

  template<typename UInt>
  UInt integer(bool checksum = true)
  {
    std::array<char, sizeof(UInt)> data{};
    bytes(data.data(), data.size(), checksum);
    UInt result = 0;
    for (std::size_t i = 0; i < sizeof(UInt); ++i) {
      result |= static_cast<UInt>(static_cast<unsigned char>(data[i])) << (8 * i);
    }
    return result;
  }

  double real64()
  {
    const auto bits = integer<std::uint64_t>();
    double value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
  }

  float real32()
  {
    const auto bits = integer<std::uint32_t>();
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
  }

  void finish()
  {
    const auto expected = integer<std::uint64_t>(false);
    if (expected != hash_) {
      throw std::runtime_error("Scan Context database checksum mismatch");
    }
    if (stream_.peek() != std::char_traits<char>::eof() || stream_.bad()) {
      throw std::runtime_error("Unexpected trailing bytes in Scan Context database");
    }
  }

private:
  std::ifstream stream_;
  std::uint64_t hash_ = kHashBasis;
};

void writeConfig(Writer & writer, const Config & config)
{
  writer.integer(static_cast<std::uint32_t>(config.rings));
  writer.integer(static_cast<std::uint32_t>(config.sectors));
  writer.number(config.min_radius);
  writer.number(config.max_radius);
  writer.number(config.min_height);
  writer.number(config.max_height);
  writer.integer(static_cast<std::uint32_t>(config.min_points));
  writer.integer(static_cast<std::uint32_t>(config.min_occupied_sectors));
}

Config readConfig(Reader & reader)
{
  Config config;
  const auto rings = reader.integer<std::uint32_t>();
  const auto sectors = reader.integer<std::uint32_t>();
  // Bound unsigned values before conversion or any matrix allocation.
  if (rings > 100 || sectors > 360) {
    throw std::runtime_error("Unsupported Scan Context database dimensions");
  }
  config.rings = static_cast<int>(rings);
  config.sectors = static_cast<int>(sectors);
  config.min_radius = reader.real64();
  config.max_radius = reader.real64();
  config.min_height = reader.real64();
  config.max_height = reader.real64();
  const auto min_points = reader.integer<std::uint32_t>();
  const auto min_sectors = reader.integer<std::uint32_t>();
  if (min_points > 10000000 || min_sectors > sectors) {
    throw std::runtime_error("Invalid Scan Context database occupancy limits");
  }
  config.min_points = static_cast<int>(min_points);
  config.min_occupied_sectors = static_cast<int>(min_sectors);
  validateConfig(config);
  return config;
}

void validateCapacity(const Config & config, std::size_t count)
{
  const auto cells = static_cast<std::size_t>(config.rings) * config.sectors;
  if (count > kMaxKeyframes || count > kMaxCells / cells) {
    throw std::runtime_error("Scan Context database exceeds capacity");
  }
}
}  // namespace

void validateConfig(const Config & config)
{
  if (config.rings < 1 || config.rings > 100 || config.sectors < 4 || config.sectors > 360 ||
      !std::isfinite(config.min_radius) || !std::isfinite(config.max_radius) ||
      config.min_radius < 0.0 || config.min_radius >= config.max_radius ||
      config.max_radius > 1000.0 || !std::isfinite(config.min_height) ||
      !std::isfinite(config.max_height) || config.min_height >= config.max_height ||
      std::abs(config.min_height) > 1000.0 || std::abs(config.max_height) > 1000.0 ||
      config.min_points < 1 || config.min_points > 10000000 ||
      config.min_occupied_sectors < 1 || config.min_occupied_sectors > config.sectors) {
    throw std::invalid_argument("Invalid Scan Context configuration");
  }
}

std::optional<Descriptor> describe(
  const std::vector<Eigen::Vector3f> & points, const Config & config)
{
  validateConfig(config);
  Descriptor result;
  result.heights = Eigen::MatrixXf::Zero(config.rings, config.sectors);
  std::size_t accepted = 0;
  for (const auto & point : points) {
    if (!point.allFinite() || point.z() < config.min_height || point.z() > config.max_height) {
      continue;
    }
    const double radius = std::hypot(static_cast<double>(point.x()), point.y());
    if (radius < config.min_radius || radius > config.max_radius) {
      continue;
    }
    double angle = std::atan2(point.y(), point.x());
    if (angle < 0.0) {
      angle += 2.0 * kPi;
    }
    const int ring = std::min(
      config.rings - 1, static_cast<int>(radius / config.max_radius * config.rings));
    const int sector = std::min(
      config.sectors - 1, static_cast<int>(angle / (2.0 * kPi) * config.sectors));
    // Zero exclusively means unobserved, including when a point lies at min_height.
    const float height = static_cast<float>(point.z() - config.min_height + 0.001);
    result.heights(ring, sector) = std::max(result.heights(ring, sector), height);
    ++accepted;
  }
  if (accepted < static_cast<std::size_t>(config.min_points) ||
      occupiedSectors(result) < config.min_occupied_sectors) {
    return std::nullopt;
  }
  result.ring_key = result.heights.rowwise().mean();
  return result;
}

std::vector<Match> Database::query(
  const Descriptor & descriptor, std::size_t max_candidates,
  double max_distance, double min_overlap) const
{
  validateConfig(config);
  if (!std::isfinite(max_distance) || max_distance < 0.0 || max_distance > 1.0 ||
      !std::isfinite(min_overlap) || min_overlap < 0.0 || min_overlap > 1.0 ||
      max_candidates > 100) {
    throw std::invalid_argument("Invalid Scan Context query limits");
  }
  if (max_candidates == 0 || keyframes.empty() || !validDescriptor(descriptor, config)) {
    return {};
  }
  const int query_occupied = occupiedSectors(descriptor);
  if (query_occupied < config.min_occupied_sectors) {
    return {};
  }

  std::vector<std::pair<double, std::size_t>> nearest;
  nearest.reserve(keyframes.size());
  for (std::size_t index = 0; index < keyframes.size(); ++index) {
    const auto & key = keyframes[index].descriptor.ring_key;
    if (key.size() == config.rings && key.allFinite()) {
      nearest.emplace_back((key - descriptor.ring_key).squaredNorm(), index);
    }
  }
  const std::size_t shortlist_size = std::min(
    nearest.size(), std::min<std::size_t>(100, std::max<std::size_t>(20, max_candidates * 4)));
  std::partial_sort(nearest.begin(), nearest.begin() + shortlist_size, nearest.end());

  std::vector<Match> matches;
  for (std::size_t candidate = 0; candidate < shortlist_size; ++candidate) {
    const auto index = nearest[candidate].second;
    const auto & reference = keyframes[index].descriptor;
    if (!validDescriptor(reference, config) || !validPose(keyframes[index].map_T_anchor)) {
      continue;
    }
    const int reference_occupied = occupiedSectors(reference);
    if (reference_occupied < config.min_occupied_sectors) {
      continue;
    }
    Match best;
    best.index = index;
    best.distance = std::numeric_limits<double>::infinity();
    for (int shift = 0; shift < config.sectors; ++shift) {
      double cosine_sum = 0.0;
      int common = 0;
      for (int col = 0; col < config.sectors; ++col) {
        const auto query_column = descriptor.heights.col(col);
        const auto reference_column = reference.heights.col((col + shift) % config.sectors);
        const double norm_product = static_cast<double>(query_column.norm()) * reference_column.norm();
        if (norm_product <= 0.0) {
          continue;
        }
        cosine_sum += std::clamp(
          static_cast<double>(query_column.dot(reference_column)) / norm_product, 0.0, 1.0);
        ++common;
      }
      const double overlap = static_cast<double>(common) /
        std::max(query_occupied, reference_occupied);
      if (common < config.min_occupied_sectors || overlap < min_overlap) {
        continue;
      }
      const double distance = std::clamp(1.0 - cosine_sum / common, 0.0, 1.0);
      if (distance < best.distance ||
          (std::abs(distance - best.distance) < 1e-12 && overlap > best.overlap)) {
        best.distance = distance;
        best.overlap = overlap;
        best.yaw = std::remainder(shift * (2.0 * kPi / config.sectors), 2.0 * kPi);
      }
    }
    if (best.distance <= max_distance) {
      matches.push_back(best);
    }
  }
  std::sort(matches.begin(), matches.end(), [](const Match & lhs, const Match & rhs) {
    if (lhs.distance != rhs.distance) {
      return lhs.distance < rhs.distance;
    }
    if (lhs.overlap != rhs.overlap) {
      return lhs.overlap > rhs.overlap;
    }
    return lhs.index < rhs.index;
  });
  if (matches.size() > max_candidates) {
    matches.resize(max_candidates);
  }
  return matches;
}

Eigen::Isometry3d gravityAlignedPose(const Eigen::Isometry3d & world_T_body)
{
  if (!validPose(world_T_body)) {
    throw std::invalid_argument("Invalid body pose for Scan Context");
  }
  const auto & rotation = world_T_body.linear();
  double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  if (std::hypot(rotation(0, 0), rotation(1, 0)) < 1e-8) {
    // Heading is singular when the body's x axis is vertical; use its y axis.
    yaw = std::atan2(rotation(1, 1), rotation(0, 1)) - kPi / 2.0;
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = world_T_body.translation();
  result.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return result;
}

std::string databasePath(const std::string & pcd_path)
{
  return pcd_path + ".scdb";
}

void saveDatabase(
  const std::string & path, const Database & database, const std::string & pcd_path)
{
  validateConfig(database.config);
  validateCapacity(database.config, database.keyframes.size());
  if (std::filesystem::weakly_canonical(path) == std::filesystem::weakly_canonical(pcd_path)) {
    throw std::invalid_argument("Scan Context database must not overwrite its prior PCD");
  }
  for (const auto & keyframe : database.keyframes) {
    if (!validPose(keyframe.map_T_anchor) || !validDescriptor(keyframe.descriptor, database.config) ||
        occupiedSectors(keyframe.descriptor) < database.config.min_occupied_sectors) {
      throw std::invalid_argument("Invalid keyframe in Scan Context database");
    }
  }
  const auto map_fingerprint = fingerprint(pcd_path);
  static std::atomic<std::uint64_t> serial{0};
  const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto temporary = path + ".tmp." + std::to_string(ticks) + "." +
    std::to_string(serial.fetch_add(1));
  try {
    Writer writer(temporary);
    writer.bytes(kMagic.data(), kMagic.size());
    writer.integer(kVersion);
    writeConfig(writer, database.config);
    writer.integer(map_fingerprint.first);
    writer.integer(map_fingerprint.second);
    writer.integer(static_cast<std::uint32_t>(database.keyframes.size()));
    for (const auto & keyframe : database.keyframes) {
      for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 4; ++col) {
          writer.number(keyframe.map_T_anchor.matrix()(row, col));
        }
      }
      for (int row = 0; row < database.config.rings; ++row) {
        for (int col = 0; col < database.config.sectors; ++col) {
          writer.number(keyframe.descriptor.heights(row, col));
        }
      }
    }
    writer.finish();
    std::filesystem::rename(temporary, path);
  } catch (...) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    throw;
  }
}

Database loadDatabase(const std::string & path, const std::string & pcd_path)
{
  Reader reader(path);
  std::array<char, kMagic.size()> magic{};
  reader.bytes(magic.data(), magic.size());
  if (magic != kMagic || reader.integer<std::uint32_t>() != kVersion) {
    throw std::runtime_error("Unsupported Scan Context database format/version");
  }
  Database result;
  result.config = readConfig(reader);
  const auto map_size = reader.integer<std::uint64_t>();
  const auto map_hash = reader.integer<std::uint64_t>();
  const auto count = reader.integer<std::uint32_t>();
  validateCapacity(result.config, count);
  const std::uint64_t cells = static_cast<std::uint64_t>(result.config.rings) * result.config.sectors;
  const auto expected_size = kHeaderAndChecksumBytes + count * (96 + cells * 4);
  if (std::filesystem::file_size(path) != expected_size) {
    throw std::runtime_error("Truncated or oversized Scan Context database");
  }
  if (fingerprint(pcd_path) != std::make_pair(map_size, map_hash)) {
    throw std::runtime_error("Scan Context database does not belong to this prior PCD");
  }
  result.keyframes.reserve(count);
  for (std::uint32_t index = 0; index < count; ++index) {
    Keyframe keyframe;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 4; ++col) {
        keyframe.map_T_anchor.matrix()(row, col) = reader.real64();
      }
    }
    keyframe.descriptor.heights.resize(result.config.rings, result.config.sectors);
    for (int row = 0; row < result.config.rings; ++row) {
      for (int col = 0; col < result.config.sectors; ++col) {
        keyframe.descriptor.heights(row, col) = reader.real32();
      }
    }
    keyframe.descriptor.ring_key = keyframe.descriptor.heights.rowwise().mean();
    if (!validPose(keyframe.map_T_anchor) || !validDescriptor(keyframe.descriptor, result.config) ||
        occupiedSectors(keyframe.descriptor) < result.config.min_occupied_sectors) {
      throw std::runtime_error("Invalid pose or descriptor in Scan Context database");
    }
    result.keyframes.push_back(std::move(keyframe));
  }
  reader.finish();
  return result;
}

ScanWindow::ScanWindow(double duration_seconds, std::size_t max_points)
: max_points_(max_points)
{
  if (!std::isfinite(duration_seconds) || duration_seconds <= 0.0 || duration_seconds > 10.0 ||
      max_points == 0 || max_points > 5000000) {
    throw std::invalid_argument("Invalid Scan Context accumulation window");
  }
  duration_ns_ = static_cast<std::int64_t>(duration_seconds * 1000000000.0);
  if (duration_ns_ < 2) {
    throw std::invalid_argument("Scan Context accumulation window is too short");
  }
}

void ScanWindow::clear()
{
  scans_.clear();
  point_count_ = 0;
  latest_pose_.setIdentity();
}

void ScanWindow::add(
  const std::vector<Eigen::Vector3f> & body_points,
  const Eigen::Isometry3d & odom_T_body, std::int64_t stamp_ns)
{
  if (stamp_ns < 0 || !validPose(odom_T_body)) {
    throw std::invalid_argument("Invalid Scan Context frame stamp or pose");
  }
  if (!scans_.empty()) {
    if (stamp_ns < scans_.back().stamp_ns) {
      clear();
    } else if (stamp_ns == scans_.back().stamp_ns) {
      return;
    }
  }
  while (!scans_.empty() && stamp_ns - scans_.front().stamp_ns > duration_ns_) {
    point_count_ -= scans_.front().odom_points.size();
    scans_.pop_front();
  }
  Scan scan;
  scan.stamp_ns = stamp_ns;
  const auto stride = std::max<std::size_t>(1, body_points.size() / max_points_ +
    static_cast<std::size_t>(body_points.size() % max_points_ != 0));
  scan.odom_points.reserve(std::min(body_points.size(), max_points_));
  const auto transform = odom_T_body.cast<float>();
  for (std::size_t i = 0; i < body_points.size(); i += stride) {
    if (!body_points[i].allFinite()) {
      continue;
    }
    const Eigen::Vector3f point = transform * body_points[i];
    if (point.allFinite()) {
      scan.odom_points.push_back(point);
    }
  }
  if (scan.odom_points.empty()) {
    return;
  }
  point_count_ += scan.odom_points.size();
  scans_.push_back(std::move(scan));
  latest_pose_ = odom_T_body;
  while (point_count_ > max_points_ || scans_.size() > 512) {
    point_count_ -= scans_.front().odom_points.size();
    scans_.pop_front();
  }
}

std::optional<Query> ScanWindow::query(const Config & config) const
{
  validateConfig(config);
  if (scans_.empty() || scans_.back().stamp_ns - scans_.front().stamp_ns < duration_ns_ / 2) {
    return std::nullopt;
  }
  Query result;
  result.stamp_ns = scans_.back().stamp_ns;
  result.odom_T_anchor = gravityAlignedPose(latest_pose_);
  const auto anchor_T_odom = result.odom_T_anchor.inverse().cast<float>();
  std::vector<Eigen::Vector3f> points;
  points.reserve(point_count_);
  for (const auto & scan : scans_) {
    for (const auto & point : scan.odom_points) {
      points.push_back(anchor_T_odom * point);
    }
  }
  auto descriptor = describe(points, config);
  if (!descriptor) {
    return std::nullopt;
  }
  result.descriptor = std::move(*descriptor);
  return result;
}

}  // namespace small_gicp_relocalization::scan_context
