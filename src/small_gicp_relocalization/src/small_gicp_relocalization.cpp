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

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"
#include "small_gicp_relocalization/transform_smoothing.hpp"
#include "small_gicp_relocalization/yaw_hypotheses.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

namespace
{

bool validPointCloudLayout(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (cloud.width == 0 || cloud.height == 0 || cloud.point_step < 3 * sizeof(float) ||
    cloud.is_bigendian || cloud.header.stamp.sec < 0 || cloud.header.stamp.nanosec >= 1000000000U ||
    static_cast<std::uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
    static_cast<std::uint64_t>(cloud.height) * cloud.row_step > cloud.data.size())
  {
    return false;
  }
  for (const auto * name : {"x", "y", "z"}) {
    const auto field = std::find_if(
      cloud.fields.begin(), cloud.fields.end(), [name](const auto & item) {
        return item.name == name;
      });
    if (field == cloud.fields.end() || field->count != 1 ||
      field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      field->offset > cloud.point_step - sizeof(float))
    {
      return false;
    }
  }
  return true;
}

}  // namespace

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  initial_pose_received_(false),
  has_global_map_msg_(false),
  last_published_reloc_required_(true),
  last_accepted_time_(0, 0, RCL_ROS_TIME),
  last_fitness_score_(0.0),
  last_inlier_ratio_(0.0),
  last_translation_update_(0.0),
  last_rotation_update_deg_(0.0),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity()),
  target_transform_(Eigen::Isometry3d::Identity()),
  published_transform_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("min_source_points", 200);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("min_inlier_ratio", 0.35);
  this->declare_parameter("max_fitness_score", 2.0);
  this->declare_parameter("max_translation_update", 0.35);
  this->declare_parameter("max_rotation_update_deg", 5.0);
  this->declare_parameter("initial_pose_yaw_hypotheses", 8);
  this->declare_parameter("initial_pose_search_iterations", 8);
  this->declare_parameter("degeneracy_min_eigen_ratio", 0.05);
  this->declare_parameter("require_initial_pose", false);
  this->declare_parameter("publish_debug_clouds", false);
  this->declare_parameter("localized_timeout", 10.0);
  this->declare_parameter("transform_publish_tolerance", 0.5);
  this->declare_parameter("max_translation_correction_step", 0.025);
  this->declare_parameter("max_rotation_correction_step_deg", 0.5);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{});
  this->declare_parameter("input_cloud_topic", "registered_scan");
  this->declare_parameter("scan_context_enabled", true);
  this->declare_parameter("scan_context_input_topic", "cloud_registered_body");
  this->declare_parameter("scan_context_query_interval", 1.0);
  this->declare_parameter("scan_context_max_candidates", 5);
  this->declare_parameter("scan_context_max_distance", 0.2);
  this->declare_parameter("scan_context_min_overlap", 0.35);
  this->declare_parameter("scan_context_min_inlier_ratio", 0.55);
  this->declare_parameter("scan_context_max_fitness_score", 1.0);
  this->declare_parameter("scan_context_min_translation_eigen_ratio", 0.01);
  this->declare_parameter("scan_context_confirmation_count", 2);
  this->declare_parameter("scan_context_confirmation_translation", 0.5);
  this->declare_parameter("scan_context_confirmation_rotation_deg", 10.0);

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("min_source_points", min_source_points_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("min_inlier_ratio", min_inlier_ratio_);
  this->get_parameter("max_fitness_score", max_fitness_score_);
  this->get_parameter("max_translation_update", max_translation_update_);
  this->get_parameter("max_rotation_update_deg", max_rotation_update_);
  this->get_parameter("initial_pose_yaw_hypotheses", initial_pose_yaw_hypotheses_);
  this->get_parameter("initial_pose_search_iterations", initial_pose_search_iterations_);
  this->get_parameter("degeneracy_min_eigen_ratio", degeneracy_min_eigen_ratio_);
  this->get_parameter("require_initial_pose", require_initial_pose_);
  this->get_parameter("publish_debug_clouds", publish_debug_clouds_);
  this->get_parameter("localized_timeout", localized_timeout_);
  this->get_parameter("transform_publish_tolerance", transform_publish_tolerance_);
  this->get_parameter("max_translation_correction_step", max_translation_correction_step_);
  this->get_parameter("max_rotation_correction_step_deg", max_rotation_correction_step_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);
  this->get_parameter("scan_context_enabled", scan_context_enabled_);
  this->get_parameter("scan_context_input_topic", scan_context_input_topic_);
  this->get_parameter("scan_context_query_interval", scan_context_query_interval_);
  this->get_parameter("scan_context_max_candidates", scan_context_max_candidates_);
  this->get_parameter("scan_context_max_distance", scan_context_max_distance_);
  this->get_parameter("scan_context_min_overlap", scan_context_min_overlap_);
  this->get_parameter("scan_context_min_inlier_ratio", scan_context_min_inlier_ratio_);
  this->get_parameter("scan_context_max_fitness_score", scan_context_max_fitness_score_);
  this->get_parameter(
    "scan_context_min_translation_eigen_ratio", scan_context_min_translation_eigen_ratio_);
  this->get_parameter("scan_context_confirmation_count", scan_context_confirmation_count_);
  this->get_parameter(
    "scan_context_confirmation_translation", scan_context_confirmation_translation_);
  this->get_parameter(
    "scan_context_confirmation_rotation_deg", scan_context_confirmation_rotation_);

  if (num_threads_ <= 0 || num_neighbors_ < 3 || min_source_points_ <= 0) {
    throw std::invalid_argument("GICP thread, neighbor and point limits must be positive");
  }
  if (
    !std::isfinite(global_leaf_size_) || global_leaf_size_ <= 0.0F ||
    !std::isfinite(registered_leaf_size_) || registered_leaf_size_ <= 0.0F) {
    throw std::invalid_argument("GICP voxel leaf sizes must be finite and positive");
  }
  if (
    !std::isfinite(transform_publish_tolerance_) || transform_publish_tolerance_ < 0.0 ||
    transform_publish_tolerance_ > 2.0) {
    throw std::invalid_argument("transform_publish_tolerance must be finite and in [0, 2]");
  }
  if (
    !std::isfinite(max_translation_correction_step_) || max_translation_correction_step_ <= 0.0 ||
    !std::isfinite(max_rotation_correction_step_) || max_rotation_correction_step_ <= 0.0 ||
    max_rotation_correction_step_ > 180.0) {
    throw std::invalid_argument("map-to-odom correction steps must be finite and positive");
  }
  if (
    !std::isfinite(scan_context_query_interval_) || scan_context_query_interval_ < 0.1 ||
    scan_context_max_candidates_ < 1 || scan_context_max_candidates_ > 50 ||
    !std::isfinite(scan_context_max_distance_) || scan_context_max_distance_ <= 0.0 ||
    scan_context_max_distance_ > 1.0 ||
    !std::isfinite(scan_context_min_overlap_) || scan_context_min_overlap_ <= 0.0 ||
    scan_context_min_overlap_ > 1.0 ||
    !std::isfinite(scan_context_min_inlier_ratio_) || scan_context_min_inlier_ratio_ <= 0.0 ||
    scan_context_min_inlier_ratio_ > 1.0 ||
    !std::isfinite(scan_context_max_fitness_score_) || scan_context_max_fitness_score_ <= 0.0 ||
    !std::isfinite(scan_context_min_translation_eigen_ratio_) ||
    scan_context_min_translation_eigen_ratio_ <= 0.0 ||
    scan_context_min_translation_eigen_ratio_ > 1.0 ||
    scan_context_confirmation_count_ < 2 || scan_context_confirmation_count_ > 10 ||
    !std::isfinite(scan_context_confirmation_translation_) ||
    scan_context_confirmation_translation_ <= 0.0 ||
    !std::isfinite(scan_context_confirmation_rotation_) ||
    scan_context_confirmation_rotation_ <= 0.0 || scan_context_confirmation_rotation_ > 180.0 ||
    (scan_context_enabled_ && scan_context_input_topic_.empty()))
  {
    throw std::invalid_argument("invalid Scan Context search or confirmation limits");
  }

  max_rotation_update_ = max_rotation_update_ * std::acos(-1.0) / 180.0;
  max_rotation_correction_step_ =
    max_rotation_correction_step_ * std::acos(-1.0) / 180.0;
  scan_context_confirmation_rotation_ *= std::acos(-1.0) / 180.0;

  scan_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  global_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    "relocalization/global_map", rclcpp::QoS(1).transient_local().reliable());
  if (publish_debug_clouds_) {
    current_scan_pub_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("relocalization/current_scan", 2);
    aligned_scan_pub_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("relocalization/aligned_scan", 2);
  }

  // 定位健康度信号: true=需要重定位。App 网关 (bxi_rc_ros2) 订阅后转发成
  // WS `nav.reloc_required`, App 以此为权威判定 (代替"收到 pose 流就算已定位")。
  // "已定位"标准 = 人工或 SC 已提供有效初值，且最近 localized_timeout 秒内至少一次
  // "被接受的 GICP 更新" (converged + 内点率/fitness/步长全部过门槛)。
  // transient_local 让晚起的网关立即拿到当前值; 定时器 1Hz 周期重发, 保证
  // 中途重连的 WS 客户端也能在 1 秒内收敛。
  reloc_required_pub_ = this->create_publisher<std_msgs::msg::Bool>(
    "/nav/reloc_required", rclcpp::QoS(1).reliable().transient_local());
  reloc_status_pub_ =
    this->create_publisher<bxi_nav_interfaces::msg::RelocalizationStatus>(
    "/nav/relocalization_status", rclcpp::QoS(1).reliable().transient_local());

  resolvePriorMapTransform();
  loadPriorMap(prior_pcd_file_);

  // [x, y, z, roll, pitch, yaw] - init_pose parameters。必须在 loadPriorMap
  // 之后应用: 加载会把位姿状态重置成"等待 /initialpose"。
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
    initial_pose_received_ = true;
    last_manual_seed_time_ = this->now();
  }
  previous_result_t_ = result_t_;
  if (initial_pose_received_) {
    setTransformTarget(result_t_, true);
  }

  // slam_manager 的 navigation→navigation 热换图入口 (见 onLoadMapService)。
  load_map_srv_ = this->create_service<nav2_msgs::srv::LoadMap>(
    "relocalization/load_map",
    std::bind(
      &SmallGicpRelocalizationNode::onLoadMapService, this, std::placeholders::_1,
      std::placeholders::_2));

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, rclcpp::SensorDataQoS().keep_last(2),
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  if (scan_context_enabled_) {
    scan_context_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_context_input_topic_, rclcpp::SensorDataQoS().keep_last(2),
      std::bind(&SmallGicpRelocalizationNode::scanContextPcdCallback, this, std::placeholders::_1));
  }

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),  // 2 Hz
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_callback_group_ = this->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this),
    transform_callback_group_);

  reloc_state_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(1000),
    std::bind(&SmallGicpRelocalizationNode::publishRelocState, this));
}

void SmallGicpRelocalizationNode::publishRelocState()
{
  // nanoseconds()==0 = 从未有过被接受的更新 (或刚被 /initialpose 重置),
  // 先判空再做减法, 避免与默认构造的 Time 混用时钟类型抛异常。
  const bool fix_fresh = last_accepted_time_.nanoseconds() != 0 &&
                         (this->now() - last_accepted_time_).seconds() < localized_timeout_;
  const bool required = !(initial_pose_received_ && fix_fresh);
  if (required != last_published_reloc_required_) {
    RCLCPP_INFO(
      this->get_logger(), "Relocalization state -> %s",
      required ? "RELOC REQUIRED" : "LOCALIZED");
    last_published_reloc_required_ = required;
  }
  std_msgs::msg::Bool msg;
  msg.data = required;
  reloc_required_pub_->publish(msg);

  bxi_nav_interfaces::msg::RelocalizationStatus status;
  status.header.stamp = this->now();
  status.header.frame_id = map_frame_;
  status.localized = !required;
  status.fitness_score = static_cast<float>(last_fitness_score_);
  status.inlier_ratio = static_cast<float>(last_inlier_ratio_);
  status.translation_update = static_cast<float>(last_translation_update_);
  status.rotation_update_deg = static_cast<float>(last_rotation_update_deg_);
  reloc_status_pub_->publish(status);
}

void SmallGicpRelocalizationNode::resolvePriorMapTransform()
{
  // Transform global pcd_map into the odom frame when a base/lidar offset is configured.
  prior_map_transform_ = Eigen::Affine3d::Identity();
  if (base_frame_.empty() || lidar_frame_.empty()) {
    RCLCPP_INFO(
      this->get_logger(),
      "base_frame or lidar_frame is empty; using identity transform for the prior map");
    return;
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (true) {
    try {
      auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
      prior_map_transform_ = tf2::transformToEigen(tf_stamped.transform);
      RCLCPP_INFO_STREAM(
        this->get_logger(), "odom_to_lidar_odom: translation = "
                              << prior_map_transform_.translation().transpose() << ", rpy = "
                              << prior_map_transform_.rotation().eulerAngles(0, 1, 2).transpose());
      return;
    } catch (tf2::TransformException & ex) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error(
                "timed out resolving prior-map frame transform " + base_frame_ + " <- " +
                lidar_frame_ + ": " + ex.what());
      }
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }
}

void SmallGicpRelocalizationNode::loadPriorMap(const std::string & file_name)
{
  if (file_name.empty()) {
    throw std::runtime_error("prior PCD path is empty");
  }
  pcl::PointCloud<pcl::PointXYZ>::Ptr raw_map(new pcl::PointCloud<pcl::PointXYZ>());
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *raw_map) == -1) {
    throw std::runtime_error("could not read prior PCD file: " + file_name);
  }
  if (raw_map->empty()) {
    throw std::runtime_error("prior PCD contains no points: " + file_name);
  }
  RCLCPP_INFO(
    this->get_logger(), "Loaded global map with %zu points from %s", raw_map->points.size(),
    file_name.c_str());

  pcl::transformPointCloud(*raw_map, *raw_map, prior_map_transform_);

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  auto target = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *raw_map, global_leaf_size_, num_threads_);

  const auto minimum_target_points = static_cast<size_t>(
    std::max(min_source_points_, num_neighbors_ + 1));
  if (!target || target->size() < minimum_target_points) {
    throw std::runtime_error(
            "prior PCD has too few usable points after downsampling: " +
            std::to_string(target ? target->size() : 0) + " < " +
            std::to_string(minimum_target_points));
  }

  // Build the target KdTree once, then reuse it for covariance estimation.
  // The tree-less estimate_covariances_omp overload would build a second,
  // throwaway KdTree over the same (potentially multi-million point) map.
  auto target_tree =
    std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target, small_gicp::KdTreeBuilderOMP(num_threads_));
  small_gicp::estimate_covariances_omp(*target, *target_tree, num_neighbors_, num_threads_);

  std::optional<scan_context::Database> scan_context_database;
  if (scan_context_enabled_) {
    try {
      scan_context_database = scan_context::loadDatabase(
        scan_context::databasePath(file_name), file_name);
      if (scan_context_database->keyframes.empty()) {
        throw std::runtime_error("Scan Context database contains no keyframes");
      }
      RCLCPP_INFO(
        this->get_logger(), "Loaded %zu Scan Context keyframes for %s",
        scan_context_database->keyframes.size(), file_name.c_str());
    } catch (const std::exception & error) {
      scan_context_database.reset();
      RCLCPP_WARN(
        this->get_logger(),
        "Scan Context unavailable for %s: %s. Waiting for a manual initial pose.",
        file_name.c_str(), error.what());
    }
  }

  // 全部构建成功后才换入成员: 热换图中途失败时旧地图保持完好可用。
  // 全分辨率先验地图此后不再使用 (target 已采样, 展示消息已缓存到
  // global_map_msg_), raw_map 出栈即释放, 避免整张公司级地图常驻内存。
  pcl::toROSMsg(*raw_map, global_map_msg_);
  global_map_msg_.header.frame_id = map_frame_;
  has_global_map_msg_ = true;
  target_ = std::move(target);
  target_tree_ = std::move(target_tree);
  prior_pcd_file_ = file_name;
  scan_context_database_ = std::move(scan_context_database);
  scan_context_window_.clear();
  clearScanContextConfirmation();
  last_scan_context_attempt_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  last_scan_context_query_stamp_ = 0;
  last_manual_seed_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  scan_->clear();
  accumulated_cloud_->clear();
  source_.reset();
  last_source_.reset();
  last_source_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  last_scan_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

  // 新地图上旧的 map->odom 毫无意义。与进程重启后的语义保持一致: 回到
  // 等待 SC 验证或新的 /initialpose，定位健康度立即翻回"需要重定位"。
  // 尚无初值时不广播一个虚假的 map 原点。
  result_t_ = previous_result_t_ = Eigen::Isometry3d::Identity();
  {
    std::lock_guard<std::mutex> lock(transform_mutex_);
    target_transform_ = published_transform_ = Eigen::Isometry3d::Identity();
    has_transform_ = false;
  }
  initial_pose_received_ = false;
  last_accepted_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

  publishGlobalMap();
  publishRelocState();
}

void SmallGicpRelocalizationNode::onLoadMapService(
  const std::shared_ptr<nav2_msgs::srv::LoadMap::Request> request,
  std::shared_ptr<nav2_msgs::srv::LoadMap::Response> response)
{
  // slam_manager 在 navigation→navigation 换图时调用: 进程不重启、雷达不断
  // 流, 原地换先验地图。地图加载与配准仍在默认回调组串行执行；独立 TF 回调组
  // 在加载期间继续广播旧地图变换，服务成功后再原子回到 identity 并等待
  // /initialpose。
  try {
    loadPriorMap(request->map_url);
    response->result = nav2_msgs::srv::LoadMap::Response::RESULT_SUCCESS;
    RCLCPP_INFO(
      this->get_logger(), "Hot-swapped prior map: %s", request->map_url.c_str());
  } catch (const std::exception & error) {
    response->result = nav2_msgs::srv::LoadMap::Response::RESULT_UNDEFINED_FAILURE;
    RCLCPP_ERROR(
      this->get_logger(), "Prior map hot-swap failed (%s): %s", request->map_url.c_str(),
      error.what());
  }
}

void SmallGicpRelocalizationNode::publishGlobalMap()
{
  if (!has_global_map_msg_) {
    return;
  }

  global_map_msg_.header.stamp = this->now();
  global_map_pub_->publish(global_map_msg_);
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (msg->header.frame_id != odom_frame_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Ignoring registered cloud in frame '%s'; expected '%s'.",
      msg->header.frame_id.c_str(), odom_frame_.c_str());
    return;
  }
  if (!validPointCloudLayout(*msg)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Ignoring registered cloud with an invalid XYZ point layout.");
    return;
  }
  pcl::fromROSMsg(*msg, *scan_);
  scan_->erase(
    std::remove_if(scan_->begin(), scan_->end(), [](const auto & point) {
      return !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z);
    }), scan_->end());
  if (scan_->empty()) {
    return;
  }
  scan_->is_dense = true;
  if (accumulated_cloud_->empty()) {
    accumulated_cloud_->swap(*scan_);
  } else {
    *accumulated_cloud_ += *scan_;
  }
  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;

  if (publish_debug_clouds_) {
    current_scan_pub_->publish(*msg);
  }
}

void SmallGicpRelocalizationNode::scanContextPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!scan_context_database_) {
    return;
  }
  if (msg->header.frame_id.empty() || msg->header.frame_id == odom_frame_ ||
    msg->header.frame_id == map_frame_ || !validPointCloudLayout(*msg))
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Ignoring Scan Context cloud without a body frame and valid XYZ point layout.");
    return;
  }
  const rclcpp::Time stamp(msg->header.stamp);
  if (stamp.nanoseconds() <= 0) {
    return;  // TF stamp zero means "latest", which must not seed this scan.
  }
  try {
    const auto transform = tf_buffer_->lookupTransform(
      odom_frame_, msg->header.frame_id, stamp, rclcpp::Duration::from_seconds(0.02));
    const Eigen::Isometry3d odom_T_body = tf2::transformToEigen(transform.transform);
    if (!odom_T_body.matrix().allFinite()) {
      return;
    }
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);
    std::vector<Eigen::Vector3f> points;
    points.reserve(cloud.size());
    for (const auto & point : cloud) {
      if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
        points.emplace_back(point.x, point.y, point.z);
      }
    }
    scan_context_window_.add(points, odom_T_body, stamp.nanoseconds());
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Skipping Scan Context scan without a valid same-stamp transform: %s", error.what());
  }
}

void SmallGicpRelocalizationNode::clearScanContextConfirmation()
{
  pending_scan_context_correction_.reset();
  pending_scan_context_stamp_ = 0;
  pending_scan_context_confirmations_ = 0;
}

void SmallGicpRelocalizationNode::attemptScanContextRelocalization()
{
  const auto now = this->now();
  if (last_scan_context_attempt_.nanoseconds() != 0) {
    const double elapsed = (now - last_scan_context_attempt_).seconds();
    if (elapsed >= 0.0 && elapsed < scan_context_query_interval_) {
      return;
    }
  }
  if (!scan_context_database_ || !source_ || source_->empty()) {
    return;
  }
  const auto query = scan_context_window_.query(scan_context_database_->config);
  if (!query || query->stamp_ns <= last_scan_context_query_stamp_) {
    return;
  }
  // SC and GICP observe the same moving robot. Never combine a fresh descriptor
  // with a cached source from another moment, even if each is valid on its own.
  const double query_age = static_cast<double>(now.nanoseconds() - query->stamp_ns) * 1e-9;
  if (query_age < -0.1 || query_age > 2.0 ||
    std::abs(query->stamp_ns - last_scan_time_.nanoseconds()) > 500000000LL)
  {
    clearScanContextConfirmation();
    return;
  }
  last_scan_context_attempt_ = now;
  last_scan_context_query_stamp_ = query->stamp_ns;
  const auto matches = scan_context_database_->query(
    query->descriptor, static_cast<std::size_t>(scan_context_max_candidates_),
    scan_context_max_distance_, scan_context_min_overlap_);

  struct Candidate
  {
    Eigen::Isometry3d correction;
    double inlier_ratio;
    double fitness;
    std::size_t keyframe;
  };
  std::vector<Candidate> candidates;
  register_->reduction.num_threads = num_threads_;
  for (const auto & match : matches) {
    Eigen::Isometry3d relative_yaw = Eigen::Isometry3d::Identity();
    relative_yaw.linear() =
      Eigen::AngleAxisd(match.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Isometry3d seed = Eigen::Isometry3d(prior_map_transform_.matrix()) *
      scan_context_database_->keyframes.at(match.index).map_T_anchor * relative_yaw *
      query->odom_T_anchor.inverse();

    // The SC keyframe is only a place proposal. A wider first pass tolerates its
    // translation/yaw discretization, then normal-distance GICP verifies it.
    register_->rejector.max_dist_sq = std::max(4.0F, max_dist_sq_);
    register_->optimizer.max_iterations = std::max(8, initial_pose_search_iterations_);
    auto coarse = register_->align(*target_, *source_, *target_tree_, seed);
    publishTransform();
    publishRelocState();
    if (!coarse.T_target_source.matrix().allFinite()) {
      continue;
    }
    register_->rejector.max_dist_sq = max_dist_sq_;
    register_->optimizer.max_iterations = 20;
    auto refined = register_->align(
      *target_, *source_, *target_tree_, coarse.T_target_source);
    publishTransform();
    publishRelocState();
    if (!refined.converged || !refined.T_target_source.matrix().allFinite()) {
      RCLCPP_DEBUG(
        this->get_logger(), "Scan Context keyframe %zu: GICP did not converge.", match.index);
      continue;
    }
    evaluateRegistration(*source_, refined);
    if (refined.num_inliers == 0) {
      continue;
    }
    // Global initialization has no trustworthy previous position along a weak
    // axis. Unlike tracking, it must reject such geometry instead of freezing it.
    const Eigen::Matrix3d translation_hessian = refined.H.block<3, 3>(3, 3);
    if (!translation_hessian.allFinite()) {
      continue;
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(translation_hessian);
    if (eigen_solver.info() != Eigen::Success || !eigen_solver.eigenvalues().allFinite() ||
      eigen_solver.eigenvalues()(2) <= 0.0 ||
      eigen_solver.eigenvalues()(0) / eigen_solver.eigenvalues()(2) <
      scan_context_min_translation_eigen_ratio_)
    {
      RCLCPP_DEBUG(
        this->get_logger(), "Scan Context keyframe %zu: translation is not constrained.",
        match.index);
      continue;
    }
    const double inlier_ratio =
      static_cast<double>(refined.num_inliers) / static_cast<double>(source_->size());
    const double fitness = refined.error / static_cast<double>(refined.num_inliers);
    if (!std::isfinite(fitness) || fitness > scan_context_max_fitness_score_ ||
      inlier_ratio < scan_context_min_inlier_ratio_)
    {
      RCLCPP_DEBUG(
        this->get_logger(), "Scan Context keyframe %zu: fitness %.3f, inlier ratio %.3f.",
        match.index, fitness, inlier_ratio);
      continue;
    }
    candidates.push_back({refined.T_target_source, inlier_ratio, fitness, match.index});
  }
  register_->rejector.max_dist_sq = max_dist_sq_;
  if (candidates.empty()) {
    clearScanContextConfirmation();
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Scan Context found no candidate passing global GICP quality gates.");
    return;
  }

  const double highest_inlier_ratio = std::max_element(
    candidates.begin(), candidates.end(), [](const Candidate & a, const Candidate & b) {
      return a.inlier_ratio < b.inlier_ratio;
    })->inlier_ratio;
  const Candidate * best = nullptr;
  for (const auto & candidate : candidates) {
    if (candidate.inlier_ratio >= highest_inlier_ratio - 0.02 &&
      (best == nullptr || candidate.fitness < best->fitness))
    {
      best = &candidate;
    }
  }

  // Compare the predicted CURRENT anchor positions, not map->odom translation:
  // the latter depends on the arbitrary odom origin, especially after a turn.
  const Eigen::Isometry3d best_pose = best->correction * query->odom_T_anchor;
  for (const auto & candidate : candidates) {
    const Eigen::Isometry3d pose = candidate.correction * query->odom_T_anchor;
    const double separation = (pose.translation() - best_pose.translation()).norm();
    const double rotation = Eigen::AngleAxisd(
      best_pose.rotation().transpose() * pose.rotation()).angle();
    const bool different_place = separation > 2.0 * scan_context_confirmation_translation_ ||
      rotation > 2.0 * scan_context_confirmation_rotation_;
    const bool similar_quality = candidate.inlier_ratio >= best->inlier_ratio - 0.05 &&
      candidate.fitness <= best->fitness + std::max(0.05, 0.2 * best->fitness);
    if (different_place && similar_quality) {
      clearScanContextConfirmation();
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Ambiguous Scan Context locations pass GICP; waiting for another observation.");
      return;
    }
  }

  bool agrees = false;
  if (pending_scan_context_correction_) {
    const Eigen::Isometry3d previous_pose =
      *pending_scan_context_correction_ * query->odom_T_anchor;
    const double separation = (previous_pose.translation() - best_pose.translation()).norm();
    const double rotation = Eigen::AngleAxisd(
      previous_pose.rotation().transpose() * best_pose.rotation()).angle();
    const double elapsed =
      static_cast<double>(query->stamp_ns - pending_scan_context_stamp_) * 1e-9;
    agrees = elapsed > 0.0 && elapsed <= 3.0 * scan_context_query_interval_ &&
      separation <= scan_context_confirmation_translation_ &&
      rotation <= scan_context_confirmation_rotation_;
  }
  pending_scan_context_confirmations_ = agrees ? pending_scan_context_confirmations_ + 1 : 1;
  pending_scan_context_correction_ = best->correction;
  pending_scan_context_stamp_ = query->stamp_ns;
  RCLCPP_INFO(
    this->get_logger(),
    "Scan Context keyframe %zu: confirmation %d/%d, inliers %.3f, fitness %.3f",
    best->keyframe, pending_scan_context_confirmations_, scan_context_confirmation_count_,
    best->inlier_ratio, best->fitness);
  if (pending_scan_context_confirmations_ < scan_context_confirmation_count_) {
    return;
  }

  const Eigen::Isometry3d old_pose = previous_result_t_ * query->odom_T_anchor;
  last_translation_update_ = (old_pose.translation() - best_pose.translation()).norm();
  last_rotation_update_deg_ = Eigen::AngleAxisd(
    old_pose.rotation().transpose() * best_pose.rotation()).angle() * 180.0 / std::acos(-1.0);
  last_inlier_ratio_ = best->inlier_ratio;
  last_fitness_score_ = best->fitness;
  previous_result_t_ = result_t_ = best->correction;
  initial_pose_received_ = true;
  last_accepted_time_ = this->now();
  last_manual_seed_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  clearScanContextConfirmation();
  setTransformTarget(result_t_, true);
  publishRelocState();
  RCLCPP_INFO(this->get_logger(), "Scan Context global localization confirmed.");
}

void SmallGicpRelocalizationNode::performRegistration()
{
  const bool waiting_for_initial_pose = !initial_pose_received_ &&
    (require_initial_pose_ || scan_context_enabled_);
  if (waiting_for_initial_pose && !scan_context_database_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Waiting for /initialpose before accepting GICP updates.");
    // 不配准, 但继续走降采样+协方差把 last_source_ 备好: 首次 /initialpose
    // 到达时朝向假设搜索才有扫描可用 (否则最常见的"冷启动后第一次重定位"
    // 反而享受不到搜索)。
  }

  if (accumulated_cloud_->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *accumulated_cloud_, registered_leaf_size_, num_threads_);

  accumulated_cloud_->clear();

  if (source_->size() < static_cast<size_t>(std::max(min_source_points_, 0))) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Rejecting GICP input: too few source points after downsampling (%zu < %d).",
      source_->size(), min_source_points_);
    return;
  }

  // align() 只查询 target KdTree; source 侧仅协方差估计需要近邻,
  // 交给 estimate_covariances_omp 内部的一次性树, 不再重复显式建树。
  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);
  // 协方差就绪的最近源云 —— /initialpose 的朝向假设搜索直接复用。
  last_source_ = source_;
  last_source_time_ = last_scan_time_;
  const auto now = this->now();
  const bool fix_fresh = last_accepted_time_.nanoseconds() != 0 &&
    (now - last_accepted_time_).seconds() >= 0.0 &&
    (now - last_accepted_time_).seconds() < localized_timeout_;
  const bool manual_seed_pending = initial_pose_received_ &&
    last_accepted_time_.nanoseconds() == 0 && last_manual_seed_time_.nanoseconds() != 0 &&
    (now - last_manual_seed_time_).seconds() >= 0.0 &&
    (now - last_manual_seed_time_).seconds() < localized_timeout_;
  if (scan_context_database_ && !fix_fresh && !manual_seed_pending) {
    attemptScanContextRelocalization();
    return;
  }
  if (waiting_for_initial_pose) {
    return;
  }

  refineRegistration();
}

void SmallGicpRelocalizationNode::refineRegistration()
{
  if (!source_ || source_->empty() || last_source_time_.nanoseconds() == 0 ||
    !cachedScanIsFresh((this->now() - last_source_time_).seconds(), localized_timeout_))
  {
    return;
  }
  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  // 上限而非固定迭代数: 稳态跟踪一两次内收敛即提前退出, 放宽上限只帮助
  // /initialpose 之后初始误差较大的首次配准。
  register_->optimizer.max_iterations = 20;

  auto result = register_->align(*target_, *source_, *target_tree_, previous_result_t_);

  if (!result.T_target_source.matrix().allFinite()) {
    last_fitness_score_ = std::numeric_limits<double>::infinity();
    last_inlier_ratio_ = 0.0;
    last_translation_update_ = std::numeric_limits<double>::infinity();
    last_rotation_update_deg_ = std::numeric_limits<double>::infinity();
    RCLCPP_WARN(this->get_logger(), "Rejected GICP update: non-finite 3D transform.");
    return;
  }
  // 重新计算最终三维候选的对应点、协方差和残差，避免复用优化器上一轮线性化的评分。
  evaluateRegistration(*source_, result);

  // 三维平移退化检测：只抑制缺乏几何约束方向的增量，不清零绝对 z/roll/pitch。
  // H 在当前候选的右乘扰动坐标系中 (J 平移列为 -T.linear())，因此先把
  // map 系平移增量转入该坐标系再投影；弱方向沿用上次 map->odom 校正。
  const Eigen::Matrix3d translation_hessian = result.H.block<3, 3>(3, 3);
  if (result.converged && degeneracy_min_eigen_ratio_ > 0.0 &&
    translation_hessian.allFinite())
  {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(translation_hessian);
    const double weak_eigenvalue = eigen_solver.eigenvalues()(0);
    const double strong_eigenvalue = eigen_solver.eigenvalues()(2);
    if (
      eigen_solver.info() == Eigen::Success &&
      strong_eigenvalue > 0.0 && std::isfinite(weak_eigenvalue) &&
      weak_eigenvalue / strong_eigenvalue < degeneracy_min_eigen_ratio_) {
      const Eigen::Vector3d translation_delta = result.T_target_source.rotation().transpose() *
        (result.T_target_source.translation() - previous_result_t_.translation());
      Eigen::Vector3d projected_translation = Eigen::Vector3d::Zero();
      for (int axis = 0; axis < 3; ++axis) {
        if (eigen_solver.eigenvalues()(axis) / strong_eigenvalue >= degeneracy_min_eigen_ratio_) {
          const Eigen::Vector3d direction = eigen_solver.eigenvectors().col(axis);
          projected_translation += direction * direction.dot(translation_delta);
        }
      }
      result.T_target_source.translation() = previous_result_t_.translation() +
        result.T_target_source.rotation() * projected_translation;
      // 质量门槛必须检查修正后真正会接受的位姿。
      evaluateRegistration(*source_, result);
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Degenerate GICP geometry (eigen ratio %.4f < %.4f): weak-axis 3D translation suppressed.",
        weak_eigenvalue / strong_eigenvalue, degeneracy_min_eigen_ratio_);
    }
  }

  const double inlier_ratio =
    source_->empty() ? 0.0 : static_cast<double>(result.num_inliers) / source_->size();
  const double fitness_score = result.num_inliers == 0
                                ? std::numeric_limits<double>::infinity()
                                : result.error / static_cast<double>(result.num_inliers);
  const Eigen::Isometry3d delta = previous_result_t_.inverse() * result.T_target_source;
  const double translation_update = delta.translation().norm();
  const double rotation_update = Eigen::AngleAxisd(delta.rotation()).angle();
  last_fitness_score_ = fitness_score;
  last_inlier_ratio_ = inlier_ratio;
  last_translation_update_ = translation_update;
  last_rotation_update_deg_ = rotation_update * 180.0 / std::acos(-1.0);

  if (!result.converged) {
    RCLCPP_WARN(this->get_logger(), "GICP did not converge.");
    return;
  }

  if (
    !std::isfinite(fitness_score) || !std::isfinite(translation_update) ||
    !std::isfinite(rotation_update) || inlier_ratio < min_inlier_ratio_ ||
    fitness_score > max_fitness_score_ || translation_update > max_translation_update_ ||
    rotation_update > max_rotation_update_) {
    RCLCPP_WARN(
      this->get_logger(),
      "Rejected GICP update: inliers=%zu/%zu ratio=%.3f fitness=%.3f d_trans=%.3f "
      "d_rot=%.1fdeg",
      result.num_inliers, source_->size(), inlier_ratio, fitness_score, translation_update,
      rotation_update * 180.0 / std::acos(-1.0));
    return;
  }

  result_t_ = previous_result_t_ = result.T_target_source;
  // /initialpose 会清空接受时间：第一次通过质量门槛的精配准已是重定位结果，
  // 必须立即生效；只对后续连续跟踪修正保留平滑，避免正常导航时 TF 突跳。
  const bool first_fix_after_initial_pose = last_accepted_time_.nanoseconds() == 0;
  setTransformTarget(result_t_, first_fix_after_initial_pose);
  // "被接受的更新"即定位成功的权威证据 (匹配点数/内点率已过门槛)。
  last_accepted_time_ = this->now();
  publishRelocState();

  if (publish_debug_clouds_) {
    pcl::PointCloud<pcl::PointXYZ> source_xyz;
    source_xyz.reserve(source_->size());
    for (const auto & point : source_->points) {
      source_xyz.emplace_back(point.x, point.y, point.z);
    }

    pcl::PointCloud<pcl::PointXYZ> aligned_scan;
    pcl::transformPointCloud(source_xyz, aligned_scan, result.T_target_source.matrix());

    sensor_msgs::msg::PointCloud2 aligned_msg;
    pcl::toROSMsg(aligned_scan, aligned_msg);
    aligned_msg.header.stamp = last_source_time_;
    aligned_msg.header.frame_id = map_frame_;
    aligned_scan_pub_->publish(aligned_msg);
  }

  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 2000,
    "Accepted GICP update: inliers=%zu/%zu ratio=%.3f fitness=%.3f d_trans=%.3f "
    "d_rot=%.1fdeg",
    result.num_inliers, source_->size(), inlier_ratio, fitness_score, translation_update,
    rotation_update * 180.0 / std::acos(-1.0));
}

void SmallGicpRelocalizationNode::evaluateRegistration(
  const pcl::PointCloud<pcl::PointCovariance> & source, small_gicp::RegistrationResult & result)
{
  std::vector<small_gicp::GICPFactor> factors(
    source.size(), small_gicp::GICPFactor(register_->point_factor));
  std::tie(result.H, result.b, result.error) = register_->reduction.linearize(
    *target_, source, *target_tree_, register_->rejector, result.T_target_source, factors);
  result.num_inliers = static_cast<size_t>(std::count_if(
    factors.begin(), factors.end(), [](const auto & factor) {return factor.inlier();}));
  // converged / iterations 仍描述 align() 的优化过程；重评分不改变其语义。
}

void SmallGicpRelocalizationNode::publishTransform()
{
  std::lock_guard<std::mutex> lock(transform_mutex_);
  if (!has_transform_) {
    return;
  }
  published_transform_ = stepTowardTransform(
    published_transform_, target_transform_, max_translation_correction_step_,
    max_rotation_correction_step_);

  geometry_msgs::msg::TransformStamped transform_stamped;
  // GICP updates target_transform_ after a potentially long registration. This
  // independent callback advances the published TF by a bounded step while
  // odom->base continues updating at sensor rate. Re-publish at
  // wall/ROS "now" and future-date it like AMCL. Stamping it with the delayed
  // input scan made Nav2 Rotation Shim's lookup at now fail continuously with
  // "extrapolation into the future", so required turns were silently skipped.
  transform_stamped.header.stamp = this->now() +
    rclcpp::Duration::from_seconds(transform_publish_tolerance_);
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = published_transform_.translation();
  const Eigen::Quaterniond rotation(published_transform_.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::setTransformTarget(
  const Eigen::Isometry3d & transform, bool snap)
{
  std::lock_guard<std::mutex> lock(transform_mutex_);
  target_transform_ = transform;
  has_transform_ = true;
  if (snap) {
    published_transform_ = transform;
  }
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  const auto & pose = msg->pose.pose;
  if (
    !std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
    !std::isfinite(pose.position.z) || !std::isfinite(pose.orientation.x) ||
    !std::isfinite(pose.orientation.y) || !std::isfinite(pose.orientation.z) ||
    !std::isfinite(pose.orientation.w)) {
    RCLCPP_ERROR(this->get_logger(), "Rejecting initial pose with non-finite values");
    return;
  }
  Eigen::Quaterniond map_to_robot_base_rotation(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  const double quaternion_norm = map_to_robot_base_rotation.norm();
  if (!std::isfinite(quaternion_norm) || quaternion_norm < 1e-6) {
    RCLCPP_ERROR(this->get_logger(), "Rejecting initial pose with invalid quaternion");
    return;
  }
  map_to_robot_base_rotation.normalize();
  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << pose.position.x, pose.position.y, pose.position.z;
  map_to_robot_base.linear() = map_to_robot_base_rotation.toRotationMatrix();

  try {
    auto transform =
      tf_buffer_->lookupTransform(odom_frame_, robot_base_frame_, tf2::TimePointZero);
    const Eigen::Isometry3d odom_to_robot_base = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * odom_to_robot_base.inverse();
    // 多假设朝向搜索: 用户在 App 里只需要点准位置, 朝向给错也能被纠正
    // (最优假设由粗配准内点率选出); 搜索失败/无缓存扫描时按给定朝向种子。
    map_to_odom = searchYawHypotheses(map_to_odom, map_to_robot_base, odom_to_robot_base);

    clearScanContextConfirmation();
    last_manual_seed_time_ = this->now();
    initial_pose_received_ = true;
    previous_result_t_ = result_t_ = map_to_odom;
    setTransformTarget(result_t_, true);
    // App 以 required=true -> false 确认本次人工重定位。先发布待确认状态，
    // 精配准留给下一轮有效扫描；同一回调内快速成功会覆盖深度为 1 的 DDS
    // 订阅队列，让忙碌的网关漏掉 true。给定 TF 立即生效，健康度仍需几何验证。
    last_accepted_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    publishRelocState();
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      odom_frame_.c_str(), robot_base_frame_.c_str(), ex.what());
  }
}

Eigen::Isometry3d SmallGicpRelocalizationNode::searchYawHypotheses(
  const Eigen::Isometry3d & map_to_odom_guess, const Eigen::Isometry3d & map_to_robot_base,
  const Eigen::Isometry3d & odom_to_robot_base)
{
  if (initial_pose_yaw_hypotheses_ <= 1) {
    return map_to_odom_guess;
  }
  const auto minimum_points = static_cast<size_t>(std::max(min_source_points_, 0));
  if (!last_source_ || last_source_->size() < minimum_points ||
    last_source_time_.nanoseconds() == 0 ||
    !cachedScanIsFresh((this->now() - last_source_time_).seconds(), localized_timeout_))
  {
    RCLCPP_INFO(
      this->get_logger(), "Yaw hypothesis search skipped: no fresh cached scan, seeding as given.");
    return map_to_odom_guess;
  }

  constexpr double kTwoPi = 2.0 * 3.14159265358979323846;

  // 一次性突发: 每个假设一轮少迭代的粗配准，结果只用来挑种子；下一轮
  // 有效扫描的 refineRegistration 会重设精配准迭代上限。
  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = std::max(2, initial_pose_search_iterations_);

  std::vector<std::pair<double, double>> scores(
    initial_pose_yaw_hypotheses_, {-1.0, std::numeric_limits<double>::infinity()});
  std::vector<Eigen::Isometry3d> transforms(initial_pose_yaw_hypotheses_);
  const Eigen::Isometry3d robot_base_to_odom = odom_to_robot_base.inverse();
  for (int hypothesis = 0; hypothesis < initial_pose_yaw_hypotheses_; ++hypothesis) {
    // 只改变绕 map Z 轴的朝向假设，保留输入位置、高度和倾斜姿态。
    const double yaw_offset =
      kTwoPi * static_cast<double>(hypothesis) / static_cast<double>(initial_pose_yaw_hypotheses_);
    Eigen::Isometry3d hypothesis_pose = map_to_robot_base;
    hypothesis_pose.linear() =
      Eigen::AngleAxisd(yaw_offset, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
      map_to_robot_base.rotation();
    const Eigen::Isometry3d seed = hypothesis_pose * robot_base_to_odom;
    auto result = register_->align(*target_, *last_source_, *target_tree_, seed);
    // 逐假设重发一次当前估计；独立 TF 回调通常也会保持 20Hz，这里同时兼容
    // 组件被装入单线程容器的场景，避免 Nav2/位姿流出现 TF 空窗。
    publishTransform();
    if (!result.converged || !result.T_target_source.matrix().allFinite()) {
      continue;
    }
    evaluateRegistration(*last_source_, result);
    if (result.num_inliers == 0) {
      continue;
    }
    const double inlier_ratio =
      static_cast<double>(result.num_inliers) / static_cast<double>(last_source_->size());
    const double fitness = result.error / static_cast<double>(result.num_inliers);
    if (!std::isfinite(fitness) || fitness > max_fitness_score_ ||
      inlier_ratio < min_inlier_ratio_)
    {
      continue;
    }
    scores[hypothesis] = {inlier_ratio, fitness};
    transforms[hypothesis] = result.T_target_source;
  }

  // 以所有有效候选的真实最高内点率为基准，在 2% 范围内挑最低误差；
  // 完全平手时保留最早候选 (给定朝向先评估)。
  const int best_index = selectYawHypothesis(scores, min_inlier_ratio_);
  if (best_index < 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "Yaw hypothesis search found no hypothesis passing 3D quality gates; seeding as given.");
    return map_to_odom_guess;
  }
  RCLCPP_INFO(
    this->get_logger(),
    "Yaw hypothesis search: hypothesis %d/%d wins (offset %.0f deg, inliers %.3f, fitness %.3f).",
    best_index, initial_pose_yaw_hypotheses_,
    360.0 * static_cast<double>(best_index) / static_cast<double>(initial_pose_yaw_hypotheses_),
    scores[best_index].first, scores[best_index].second);
  return transforms[best_index];
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
