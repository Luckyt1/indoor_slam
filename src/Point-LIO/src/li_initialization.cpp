#include "li_initialization.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <stdexcept>
bool data_accum_finished = false, data_accum_start = false, online_calib_finish = false,
     refine_print = false;
int frame_num_init = 0;
double time_lag_IMU_wtr_lidar = 0.0, move_start_time = 0.0,
       online_calib_starts_time = 0.0;  //, mean_acc_norm = 9.81;
double imu_first_time = 0.0;
bool lose_lid = false;
double timediff_imu_wrt_lidar = 0.0;
bool timediff_set_flg = false;
V3D gravity_lio = V3D::Zero();
mutex mtx_buffer;
sensor_msgs::msg::Imu imu_last, imu_next;
// sensor_msgs::msg::Imu::ConstSharedPtr imu_last_ptr;
PointCloudXYZI::Ptr ptr_con(new PointCloudXYZI());

condition_variable sig_buffer;
int scan_count = 0;
int frame_ct = 0, wait_num = 0;
std::mutex m_time;
bool lidar_pushed = false, imu_pushed = false;
std::deque<PointCloudXYZI::Ptr> lidar_buffer;
std::deque<double> time_buffer;
std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_deque;

namespace
{

constexpr double kTimestampJitterToleranceSec = 0.05;
using LivoxCloud = livox_ros_driver2::msg::CustomMsg;
using SteadyClock = std::chrono::steady_clock;
constexpr auto kSecondaryWait = std::chrono::milliseconds(12);
constexpr int64_t kCoverageToleranceNs = 5000000;
constexpr std::size_t kPendingScans = 4;

struct FusionScan
{
  int64_t start_ns;
  int64_t end_ns;
  PointCloudXYZI::Ptr cloud;
  SteadyClock::time_point received;
  std::size_t next_point{0};
};

bool dual_livox = false;
Eigen::Isometry3f base_from_right_livox = Eigen::Isometry3f::Identity();
Eigen::Isometry3f base_from_left_livox = Eigen::Isometry3f::Identity();
Eigen::Isometry3f right_from_left_livox = Eigen::Isometry3f::Identity();
std::deque<FusionScan> right_scans, left_scans;
int64_t last_left_start_ns = 0;
int64_t last_right_end_ns = 0;
uint64_t fused_count = 0, right_only_count = 0, right_overflow = 0;
rclcpp::Clock fusion_log_clock(RCL_STEADY_TIME);

int64_t pointStamp(const FusionScan & scan, const PointType & point)
{
  return scan.start_ns + std::llround(point.curvature * 1e6);
}

void bufferLivoxScan(const LivoxCloud::SharedPtr & message, int64_t start_ns, bool left)
{
  if (message->points.empty() || message->point_num != message->points.size() || start_ns <= 0) {
    return;
  }
  const auto max_offset = std::max_element(message->points.begin(), message->points.end(),
    [](const auto & a, const auto & b) {return a.offset_time < b.offset_time;})->offset_time;
  if (max_offset > 120000000U) return;

  FusionScan scan{start_ns, start_ns + max_offset, std::make_shared<PointCloudXYZI>(),
                  SteadyClock::now()};
  p_pre->process(message, scan.cloud);
  const auto & base_from_sensor = left ? base_from_left_livox : base_from_right_livox;
  auto & points = scan.cloud->points;
  points.erase(std::remove_if(points.begin(), points.end(), [&](const PointType & point) {
    const Eigen::Vector3f base = base_from_sensor * point.getVector3fMap();
    return !base.allFinite() || (std::abs(base.x()) <= 0.40F && std::abs(base.y()) <= 0.43F);
  }), points.end());
  for (auto & point : points) {
    point.normal_x = left ? 1.0F : 0.0F;
    point.normal_y = left ? 0.0F : 1.0F;
    point.normal_z = 0.0F;
    if (left) point.getVector3fMap() = right_from_left_livox * point.getVector3fMap();
  }
  std::sort(points.begin(), points.end(), time_list_cut_frame);
  auto & queue = left ? left_scans : right_scans;
  if (queue.size() == kPendingScans) {
    queue.pop_front();
    if (!left) ++right_overflow;
  }
  queue.push_back(std::move(scan));
}

void resetSensorInputs()
{
  lidar_buffer.clear();
  time_buffer.clear();
  imu_deque.clear();
  right_scans.clear();
  left_scans.clear();
  last_left_start_ns = last_right_end_ns = 0;
  ptr_con->clear();
  frame_ct = 0;
  lidar_pushed = false;
  imu_pushed = false;
  lose_lid = false;
  last_timestamp_lidar = -1.0;
  last_timestamp_imu = -1.0;
  flg_reset = true;
}

}  // namespace

void configureDualLivox(const Eigen::Isometry3f & base_from_right,
                        const Eigen::Isometry3f & base_from_left)
{
  if (lidar_type != AVIA || !imu_en || con_frame || cut_frame || cut_frame_init || extrinsic_est_en) {
    throw std::invalid_argument("dual Livox needs AVIA, IMU and fixed extrinsics without frame cutting");
  }
  base_from_right_livox = base_from_right;
  base_from_left_livox = base_from_left;
  right_from_left_livox = base_from_right.inverse() * base_from_left;
  dual_livox = true;
}

bool dualLivoxEnabled() {return dual_livox;}
bool isLeftLivoxPoint(const PointType & point) {return dual_livox && point.normal_x > 0.5F;}
Eigen::Vector3f leftLivoxOrigin() {return right_from_left_livox.translation();}

void left_livox_cbk(const LivoxCloud::SharedPtr & msg)
{
  if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U) return;
  const int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
  if (stamp == 0) return;
  if (stamp <= last_left_start_ns) {
    if (last_left_start_ns - stamp <= 50000000) return;
    left_scans.clear();
  }
  last_left_start_ns = stamp;
  bufferLivoxScan(msg, stamp, true);
}

void enqueueDualLivox()
{
  if (right_scans.empty() || !lidar_buffer.empty()) return;
  const auto & right = right_scans.front();
  const bool covered = !left_scans.empty() &&
    left_scans.back().end_ns >= right.end_ns - kCoverageToleranceNs;
  if (!covered && SteadyClock::now() - right.received < kSecondaryWait) return;

  const int64_t end_ns = right.end_ns;
  const int64_t start_ns = std::max(right.start_ns, last_right_end_ns + 1000);
  auto output = std::make_shared<PointCloudXYZI>();
  output->reserve(right.cloud->size() * 2);
  const auto append = [&](const FusionScan & scan, const PointType & point) {
    const int64_t stamp_ns = pointStamp(scan, point);
    if (stamp_ns < start_ns || stamp_ns > end_ns) return;
    output->push_back(point);
    output->back().curvature = static_cast<float>((stamp_ns - start_ns) * 1e-6);
  };
  for (const auto & point : *right.cloud) append(right, point);
  const std::size_t right_count = output->size();
  right_scans.pop_front();
  // Consume each left point at most once. A scan can straddle two right scans.
  while (!left_scans.empty() && left_scans.front().start_ns <= end_ns) {
    auto & scan = left_scans.front();
    while (scan.next_point < scan.cloud->size()) {
      const auto & point = (*scan.cloud)[scan.next_point];
      if (pointStamp(scan, point) > end_ns) break;
      append(scan, point);
      ++scan.next_point;
    }
    if (scan.next_point < scan.cloud->size()) break;
    left_scans.pop_front();
  }
  if (output->empty()) return;
  last_right_end_ns = end_ns;
  std::sort(output->begin(), output->end(), time_list_cut_frame);
  if (output->size() > right_count) ++fused_count;
  else ++right_only_count;
  RCLCPP_INFO_THROTTLE(rclcpp::get_logger("li_initialization"), fusion_log_clock, 5000,
    "Dual Livox odometry fused=%llu right_only=%llu right_overflow=%llu right=%zu left=%zu",
    static_cast<unsigned long long>(fused_count), static_cast<unsigned long long>(right_only_count),
    static_cast<unsigned long long>(right_overflow), right_count, output->size() - right_count);
  time_buffer.push_back(static_cast<double>(start_ns) * 1e-9);
  lidar_buffer.push_back(std::move(output));
}

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::SharedPtr & msg)
{
  // mtx_buffer.lock();
  scan_count++;
  const double timestamp = rclcpp::Time(msg->header.stamp).seconds();
  if (timestamp < last_timestamp_lidar) {
    if (last_timestamp_lidar - timestamp <= kTimestampJitterToleranceSec) {
      return;
    }
    RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "lidar loop back, clear buffer");
    resetSensorInputs();
  }

  last_timestamp_lidar = timestamp;
  // printf("check lidar time %f\n", last_timestamp_lidar);
  // if (abs(last_timestamp_imu - last_timestamp_lidar) > 1.0 && !timediff_set_flg && !imu_deque.empty()) {
  //     timediff_set_flg = true;
  //     timediff_imu_wrt_lidar = last_timestamp_imu - last_timestamp_lidar;
  //     printf("Self sync IMU and LiDAR, HARD time lag is %.10lf \n \n", timediff_imu_wrt_lidar);
  // }

  if ((lidar_type == VELO16 || lidar_type == OUST64 || lidar_type == HESAIxt32) && cut_frame_init) {
    deque<PointCloudXYZI::Ptr> ptr;
    deque<double> timestamp_lidar;
    p_pre->process_cut_frame_pcl2(msg, ptr, timestamp_lidar, cut_frame_num, scan_count);
    while (!ptr.empty() && !timestamp_lidar.empty()) {
      lidar_buffer.push_back(ptr.front());
      ptr.pop_front();
      time_buffer.push_back(timestamp_lidar.front() / double(1000));  //unit:s
      timestamp_lidar.pop_front();
    }
  } else {
    PointCloudXYZI::Ptr ptr(new PointCloudXYZI(20000, 1));
    p_pre->process(msg, ptr);
    if (con_frame) {
      if (frame_ct == 0) {
        time_con = last_timestamp_lidar;  //msg->header.stamp.toSec();
      }
      if (frame_ct < 10) {
        for (int i = 0; i < ptr->size(); i++) {
          ptr->points[i].curvature += (last_timestamp_lidar - time_con) * 1000;
          ptr_con->push_back(ptr->points[i]);
        }
        frame_ct++;
      } else {
        PointCloudXYZI::Ptr ptr_con_i(new PointCloudXYZI(10000, 1));
        // std::cout << "ptr div num:" << ptr_div->size() << '\n';
        *ptr_con_i = *ptr_con;
        lidar_buffer.push_back(ptr_con_i);
        double time_con_i = time_con;
        time_buffer.push_back(time_con_i);
        ptr_con->clear();
        frame_ct = 0;
      }
    } else {
      if (!ptr->points.empty()) {
        lidar_buffer.emplace_back(ptr);
        time_buffer.emplace_back(rclcpp::Time(msg->header.stamp).seconds());
      }
    }
  }
  // mtx_buffer.unlock();
  // sig_buffer.notify_all();
}

void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::SharedPtr & msg)
{
  // mtx_buffer.lock();
  scan_count++;
  const double timestamp = rclcpp::Time(msg->header.stamp).seconds();
  if (timestamp < last_timestamp_lidar) {
    if (last_timestamp_lidar - timestamp <= kTimestampJitterToleranceSec) {
      return;
    }
    RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "lidar loop back, clear buffer");
    resetSensorInputs();
  }

  last_timestamp_lidar = timestamp;
  if (dual_livox) {
    bufferLivoxScan(msg, rclcpp::Time(msg->header.stamp).nanoseconds(), false);
    return;
  }
  // if (abs(last_timestamp_imu - last_timestamp_lidar) > 1.0 && !timediff_set_flg && !imu_deque.empty()) {
  //     timediff_set_flg = true;
  //     timediff_imu_wrt_lidar = last_timestamp_imu - last_timestamp_lidar;
  //     printf("Self sync IMU and LiDAR, HARD time lag is %.10lf \n \n", timediff_imu_wrt_lidar);
  // }

  if (cut_frame_init) {
    deque<PointCloudXYZI::Ptr> ptr;
    deque<double> timestamp_lidar;
    p_pre->process_cut_frame_livox(msg, ptr, timestamp_lidar, cut_frame_num, scan_count);

    while (!ptr.empty() && !timestamp_lidar.empty()) {
      lidar_buffer.push_back(ptr.front());
      ptr.pop_front();
      time_buffer.push_back(timestamp_lidar.front() / double(1000));  //unit:s
      timestamp_lidar.pop_front();
    }
  } else {
    PointCloudXYZI::Ptr ptr(new PointCloudXYZI(10000, 1));
    p_pre->process(msg, ptr);
    if (con_frame) {
      if (frame_ct == 0) {
        time_con = last_timestamp_lidar;  //msg->header.stamp.toSec();
      }
      if (frame_ct < 10) {
        for (int i = 0; i < ptr->size(); i++) {
          ptr->points[i].curvature += (last_timestamp_lidar - time_con) * 1000;
          ptr_con->push_back(ptr->points[i]);
        }
        frame_ct++;
      } else {
        PointCloudXYZI::Ptr ptr_con_i(new PointCloudXYZI(10000, 1));
        // std::cout << "ptr div num:" << ptr_div->size() << '\n';
        *ptr_con_i = *ptr_con;
        double time_con_i = time_con;
        lidar_buffer.push_back(ptr_con_i);
        time_buffer.push_back(time_con_i);
        ptr_con->clear();
        frame_ct = 0;
      }
    } else {
      if (!ptr->points.empty()) {
        lidar_buffer.emplace_back(ptr);
        time_buffer.emplace_back(rclcpp::Time(msg->header.stamp).seconds());
      }
    }
  }
  // mtx_buffer.unlock();
  // sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr & msg_in)
{
  // mtx_buffer.lock();

  sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
  // publish_count ++;

  msg->header.stamp = get_ros_time(
    get_time_sec(msg_in->header.stamp) - timediff_imu_wrt_lidar - time_lag_IMU_wtr_lidar);

  double timestamp = get_time_sec(msg->header.stamp);
  // printf("time_diff%f, %f, %f\n", last_timestamp_imu - timestamp, last_timestamp_imu, timestamp);

  if (timestamp < last_timestamp_imu) {
    if (last_timestamp_imu - timestamp <= kTimestampJitterToleranceSec) {
      return;
    }
    RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "imu loop back, clear deque");
    resetSensorInputs();
  }
  imu_deque.emplace_back(msg);
  last_timestamp_imu = timestamp;
  // mtx_buffer.unlock();
  // sig_buffer.notify_all();
}

bool sync_packages(MeasureGroup & meas)
{
  {
    if (!imu_en) {
      if (!lidar_buffer.empty()) {
        if (!lidar_pushed) {
          meas.lidar = lidar_buffer.front();
          meas.lidar_beg_time = time_buffer.front();
          lose_lid = false;
          if (meas.lidar->points.empty()) {
            std::cout << "lose lidar" << '\n';
            // return false;
            lose_lid = true;
          } else {
            double end_time = meas.lidar->points.back().curvature;
            for (auto pt : meas.lidar->points) {
              if (pt.curvature > end_time) {
                end_time = pt.curvature;
              }
            }
            lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
            meas.lidar_last_time = lidar_end_time;
          }
          lidar_pushed = true;
        }

        time_buffer.pop_front();
        lidar_buffer.pop_front();
        lidar_pushed = false;
        if (!lose_lid) {
          return true;
        } else {
          return false;
        }
      }
      return false;
    }

    if (lidar_buffer.empty() || imu_deque.empty()) {
      return false;
    }
    /*** push a lidar scan ***/
    if (!lidar_pushed) {
      lose_lid = false;
      meas.lidar = lidar_buffer.front();
      meas.lidar_beg_time = time_buffer.front();
      if (meas.lidar->points.size() < 1) {
        std::cout << "lose lidar" << '\n';
        lose_lid = true;
        // lidar_buffer.pop_front();
        // time_buffer.pop_front();
        // return false;
      } else {
        double end_time = meas.lidar->points.back().curvature;
        for (auto pt : meas.lidar->points) {
          if (pt.curvature > end_time) {
            end_time = pt.curvature;
          }
        }
        lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
        // std::cout << "check time lidar:" << end_time << '\n';
        meas.lidar_last_time = lidar_end_time;
      }
      lidar_pushed = true;
    }

    if (!lose_lid && (last_timestamp_imu < lidar_end_time)) {
      return false;
    }
    if (lose_lid && last_timestamp_imu < meas.lidar_beg_time + lidar_time_inte) {
      return false;
    }

    if (!lose_lid && !imu_pushed) {
      /*** push imu data, and pop from imu buffer ***/
      if (p_imu->imu_need_init_) {
        double imu_time = get_time_sec(imu_deque.front()->header.stamp);
        imu_next = *(imu_deque.front());
        // Measures is reused: only count the newly received startup samples.
        meas.imu.clear();
        while (imu_time < lidar_end_time) {
          meas.imu.emplace_back(imu_deque.front());
          imu_last = imu_next;
          imu_deque.pop_front();
          if (imu_deque.empty()) break;
          imu_time = get_time_sec(imu_deque.front()->header.stamp);  // can be changed
          imu_next = *(imu_deque.front());
        }
      }
      imu_pushed = true;
    }

    if (lose_lid && !imu_pushed) {
      /*** push imu data, and pop from imu buffer ***/
      if (p_imu->imu_need_init_) {
        double imu_time = get_time_sec(imu_deque.front()->header.stamp);
        meas.imu.clear();

        imu_next = *(imu_deque.front());
        while (imu_time < meas.lidar_beg_time + lidar_time_inte) {
          meas.imu.emplace_back(imu_deque.front());
          imu_last = imu_next;
          imu_deque.pop_front();
          if (imu_deque.empty()) break;
          imu_time = get_time_sec(imu_deque.front()->header.stamp);  // can be changed
          imu_next = *(imu_deque.front());
        }
      }
      imu_pushed = true;
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    imu_pushed = false;
    return true;
  }
}
