#include "IMU_Processing.h"

const bool time_list(PointType & x, PointType & y) { return (x.curvature < y.curvature); };

void ImuProcess::set_gyr_cov(const V3D & scaler) { cov_gyr_scale = scaler; }

void ImuProcess::set_acc_cov(const V3D & scaler) { cov_vel_scale = scaler; }

ImuProcess::ImuProcess()
: b_first_frame_(true), imu_need_init_(true), logger(rclcpp::get_logger("ImuProcess"))
{
  imu_en = true;
  init_iter_num = 1;
  mean_acc = V3D(0, 0, 0.0);
  mean_gyr = V3D(0, 0, 0);
  after_imu_init_ = false;
  state_cov.setIdentity();
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset()
{
  RCLCPP_WARN(logger, "reset ImuProcess");
  b_first_frame_ = true;
  mean_acc = V3D(0, 0, 0.0);
  mean_gyr = V3D(0, 0, 0);
  imu_need_init_ = true;
  init_iter_num = 1;
  after_imu_init_ = false;

  time_last_scan = 0.0;
}

bool ImuProcess::initialize_gravity(
  const std::vector<double> & configured_gravity, Eigen::Matrix3d & rot)
{
  const double gravity_norm = gravity_.norm();
  if (!gravity_.allFinite() || !std::isfinite(gravity_norm) || gravity_norm < 1e-6) {
    RCLCPP_ERROR(logger, "Cannot initialize gravity: invalid mapping.gravity");
    return false;
  }

  V3D body_gravity;
  if (imu_en) {
    const double acc_norm = mean_acc.norm();
    if (!mean_acc.allFinite() || !std::isfinite(acc_norm) || acc_norm < 1e-6) {
      RCLCPP_ERROR(logger, "Cannot initialize gravity: invalid IMU mean acceleration");
      return false;
    }
    // A fixed mounting direction cannot account for the actual startup tilt.
    // Accelerometers measure specific force, opposite to gravity at rest.
    body_gravity = -mean_acc / acc_norm * gravity_norm;
  } else {
    if (configured_gravity.size() != 3) {
      RCLCPP_ERROR(logger, "mapping.gravity_init must contain three values without IMU");
      return false;
    }
    body_gravity << VEC_FROM_ARRAY(configured_gravity);
    const double configured_norm = body_gravity.norm();
    if (!body_gravity.allFinite() || !std::isfinite(configured_norm) ||
      configured_norm < 1e-6)
    {
      RCLCPP_ERROR(logger, "Cannot initialize gravity: invalid mapping.gravity_init");
      return false;
    }
  }

  Set_init(body_gravity, rot);
  const double degrees = 180.0 / PI_M;
  RCLCPP_INFO(
    logger,
    "Gravity initialized: source=%s samples=%d mean_acc=[%.6f, %.6f, %.6f] "
    "body_gravity=[%.6f, %.6f, %.6f] initial_rpy_deg=[%.3f, %.3f, %.3f]",
    imu_en ? "imu_mean_acc" : "configured", imu_en ? init_iter_num - 1 : 0,
    mean_acc.x(), mean_acc.y(), mean_acc.z(),
    body_gravity.x(), body_gravity.y(), body_gravity.z(),
    std::atan2(rot(2, 1), rot(2, 2)) * degrees,
    std::atan2(-rot(2, 0), std::hypot(rot(0, 0), rot(1, 0))) * degrees,
    std::atan2(rot(1, 0), rot(0, 0)) * degrees);
  return true;
}

void ImuProcess::Set_init(Eigen::Vector3d & tmp_gravity, Eigen::Matrix3d & rot)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  rot = Eigen::Quaterniond::FromTwoVectors(tmp_gravity, gravity_).normalized().toRotationMatrix();

  // Accelerometers constrain roll/pitch but not yaw.  The upside-down MID360
  // starts near the anti-parallel singularity, where tiny startup
  // acceleration used to choose either 0 or 180 degrees of yaw.  Pin that
  // unobservable gauge to zero while preserving the gravity alignment.
  const Eigen::Vector3d world_gravity = gravity_.normalized();
  if (std::abs(world_gravity.z()) > 1.0 - 1e-6) {
    const double yaw = std::atan2(rot(1, 0), rot(0, 0));
    rot =
      Eigen::AngleAxisd(-yaw * world_gravity.z(), world_gravity).toRotationMatrix() * rot;
  }
}

void ImuProcess::IMU_init(const MeasureGroup & meas, int & N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  RCLCPP_INFO(logger, "IMU Initializing: %.1f %%", double(N) / MAX_INI_COUNT * 100);
  V3D cur_acc, cur_gyr;

  if (b_first_frame_) {
    Reset();
    N = 1;
    b_first_frame_ = false;
    const auto & imu_acc = meas.imu.front()->linear_acceleration;
    const auto & gyr_acc = meas.imu.front()->angular_velocity;
    
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    
  }

  for (const auto & imu : meas.imu) {
    const auto & imu_acc = imu->linear_acceleration;
    const auto & gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc += (cur_acc - mean_acc) / N;
    mean_gyr += (cur_gyr - mean_gyr) / N;

    N++;
  }
}

/**
 * @brief 处理IMU和激光雷达数据的函数
 * @param meas 测量组，包含IMU和激光雷达数据
 * @param cur_pcl_un_ 未处理的点云指针，用于存储处理后的点云数据
 */
void ImuProcess::Process(const MeasureGroup & meas, PointCloudXYZI::Ptr cur_pcl_un_)
{
  // 检查IMU是否启用
  if (imu_en) {
    // 如果IMU数据为空，则直接返回
    if (meas.imu.empty()) return;

    // 如果需要初始化IMU
    if (imu_need_init_) {
      {
        /// The very first lidar frame
        IMU_init(meas, init_iter_num);

        imu_need_init_ = true;

        if (init_iter_num > MAX_INI_COUNT) {
          RCLCPP_INFO(logger, "IMU Initializing: %.1f %%", 100.0);
          imu_need_init_ = false;
          *cur_pcl_un_ = *(meas.lidar);
        }
        // *cur_pcl_un_ = *(meas.lidar);
      }
      return;
    }
    if (!after_imu_init_) after_imu_init_ = true;
    *cur_pcl_un_ = *(meas.lidar);
    return;
  } else {
    *cur_pcl_un_ = *(meas.lidar);
    return;
  }
}
