#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <vector>

#include "msf_localization_ros2/msf_localization_ros2.hpp"

#include "filters/ekf.hpp"
#include "filters/filter.hpp"
#include "filters/filter_creator.hpp"
#include "filters/lkf.hpp"
#include "filters/ukf.hpp"
#include "filters/eskf.hpp"

#include <rclcpp/logging.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

namespace msf_localization {
MSFLocalization::MSFLocalization(const rclcpp::NodeOptions &options)
    : rclcpp::Node("msf_localization_ros2_node", options) {

  RCLCPP_WARN(get_logger(),
              "====> [Multi Sensor Fusion Localization] Node Started! ====");

  declare_parameters();
  load_parameters();
  print_parameters();

  initial_state_ = Filter::StateVector::Zero();

  initial_covariance_.setZero();
  initial_covariance_.diagonal() << 1, 1, 1, 0.1, 0.1, 0.1, 0.5, 0.5, 0.5;

  // The kalman filter is created on the first valid GNSS fix (see initialize())

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&MSFLocalization::imu_callback, this, std::placeholders::_1));

  gnss_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      gnss_topic_, rclcpp::SensorDataQoS(),
      std::bind(&MSFLocalization::gnss_callback, this, std::placeholders::_1));

  odom_pub_ =
      create_publisher<nav_msgs::msg::Odometry>(odom_topic_, rclcpp::QoS(30));

  path_pub_ =
      create_publisher<nav_msgs::msg::Path>(trajectory_topic_, rclcpp::QoS(30));

  fused_gnss_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(
      fused_gnss_topic_, rclcpp::QoS(10));

  pub_timer_ =
      create_wall_timer(std::chrono::milliseconds(100),
                        std::bind(&MSFLocalization::timer_callback, this));

  origin_stb_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

  body_tb_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

void MSFLocalization::declare_parameters() {
  declare_parameter<std::string>("filter_type", "LKF");

  declare_parameter<std::string>("gnss_topic", "/imu/nav_sat_fix");
  declare_parameter<std::string>("imu_topic", "/imu/topic");

  declare_parameter<std::string>("odometry_topic", "/odometry/topic");
  declare_parameter<std::string>("trajectory_topic", "/trajectory/topic");
  declare_parameter<std::string>("fused_gnss_topic", "/fused/trajectory/topic");

  declare_parameter<std::string>("world_frame", "earth");
  declare_parameter<std::string>("map_frame", "map");
  declare_parameter<std::string>("body_frame", "base_link");

  declare_parameter<bool>("use_datum", false);
  declare_parameter<std::vector<double>>("datum", {0.0, 0.0, 0.0});

  declare_parameter<bool>("save_trajectory", false);
  declare_parameter<std::string>("trajectory_output_dir", "");
}

void MSFLocalization::load_parameters() {
  filter_type_ = get_parameter("filter_type").as_string();

  gnss_topic_ = get_parameter("gnss_topic").as_string();
  imu_topic_ = get_parameter("imu_topic").as_string();

  odom_topic_ = get_parameter("odometry_topic").as_string();
  trajectory_topic_ = get_parameter("trajectory_topic").as_string();
  fused_gnss_topic_ = get_parameter("fused_gnss_topic").as_string();

  world_frame_ = get_parameter("world_frame").as_string();
  map_frame_ = get_parameter("map_frame").as_string();
  body_frame_ = get_parameter("body_frame").as_string();

  use_datum_ = get_parameter("use_datum").as_bool();
  datum_ = get_parameter("datum").as_double_array();

  save_trajectory_ = get_parameter("save_trajectory").as_bool();
  trajectory_output_dir_ = get_parameter("trajectory_output_dir").as_string();

  // empty: <msf_localization_ros2 source directory>/output
  if (trajectory_output_dir_.empty()) {
    trajectory_output_dir_ =
        std::string(MSF_LOCALIZATION_ROS2_SOURCE_DIR) + "/output";
  }

  // validate parameters at startup instead of failing later in a callback
  if (filter_type_ != "LKF" && filter_type_ != "EKF" && filter_type_ != "UKF" &&
      filter_type_ != "ESKF") {
    RCLCPP_FATAL_STREAM(get_logger(), "Unknown filter_type: '"
                                          << filter_type_
                                          << "'. Supported: LKF, EKF, UKF, ESKF");
    throw std::invalid_argument("Unknown filter_type: " + filter_type_);
  }

  if (datum_.size() != 3) {
    RCLCPP_FATAL(get_logger(),
                 "Parameter 'datum' must have 3 elements [lat, lon, alt].");
    throw std::invalid_argument("Parameter 'datum' must have 3 elements");
  }
}

void MSFLocalization::print_parameters() const {
  RCLCPP_INFO(get_logger(), "================= Filter Type =================");
  RCLCPP_INFO_STREAM(get_logger(),
                     "----> Filter Type       : " << filter_type_);

  RCLCPP_INFO(get_logger(), "================= Topic Names =================");
  RCLCPP_INFO_STREAM(get_logger(), "----> GNSS Topic        : " << gnss_topic_);
  RCLCPP_INFO_STREAM(get_logger(), "----> IMU Topic         : " << imu_topic_);
  RCLCPP_INFO_STREAM(get_logger(), "----> Odometry Topic    : " << odom_topic_);
  RCLCPP_INFO_STREAM(get_logger(),
                     "----> Trajectory Topic  : " << trajectory_topic_);
  RCLCPP_INFO_STREAM(get_logger(),
                     "----> Fused GNSS Topic  : " << fused_gnss_topic_);

  RCLCPP_INFO(get_logger(), "================= Frame Names =================");
  RCLCPP_INFO_STREAM(get_logger(),
                     "----> World Frame       : " << world_frame_);
  RCLCPP_INFO_STREAM(get_logger(), "----> Map Frame         : " << map_frame_);
  RCLCPP_INFO_STREAM(get_logger(), "----> Body Frame        : " << body_frame_);

  RCLCPP_INFO(get_logger(), "================= Datum =================");
  RCLCPP_INFO_STREAM(get_logger(), "----> Use Datum         : "
                                       << std::boolalpha << use_datum_);
  RCLCPP_INFO_STREAM(get_logger(), "----> Datum             : "
                                       << "[ " << datum_[0] << ", " << datum_[1]
                                       << ", " << datum_[2] << " ]");

  RCLCPP_INFO(get_logger(), "================= Trajectory Saver =================");
  RCLCPP_INFO_STREAM(get_logger(), "----> Save Trajectory   : "
                                       << std::boolalpha << save_trajectory_);
  RCLCPP_INFO_STREAM(get_logger(),
                     "----> Output Directory  : " << trajectory_output_dir_);
}

void MSFLocalization::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {

  Filter::ControlVector input;
  input(0) = msg->linear_acceleration.x;
  input(1) = msg->linear_acceleration.y;
  input(2) = msg->linear_acceleration.z - 9.81; // gravity compensation
  input(3) = msg->angular_velocity.x;
  input(4) = msg->angular_velocity.y;
  input(5) = msg->angular_velocity.z;

  // time elapsed since the previous IMU message
  const rclcpp::Time stamp(msg->header.stamp);
  const std::optional<rclcpp::Time> last_stamp = last_imu_stamp_;
  last_imu_stamp_ = stamp;

  // check if the kalman filter is initialized or not
  if (!filter_ || !last_stamp) {
    return;
  }

  const double dt = (stamp - *last_stamp).seconds();

  if (dt <= 0.0 || dt > max_imu_dt_) {
    RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(), 5000,
                                "Skipping IMU sample with invalid dt: "
                                    << dt << " s");
    return;
  }

  filter_->predict(input, dt);
  last_filter_stamp_ = stamp;
  RCLCPP_DEBUG_ONCE(this->get_logger(), "IMU start.");
}

void MSFLocalization::gnss_callback(
    const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
  RCLCPP_DEBUG_ONCE(this->get_logger(), "GNSS start.");

  // Reject messages without a valid fix
  if (msg->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX ||
      !std::isfinite(msg->latitude) || !std::isfinite(msg->longitude) ||
      !std::isfinite(msg->altitude)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Invalid GNSS fix received, skipping.");
    return;
  }

  // Check first message: Is initialized the kalman filter?
  if (!filter_) {
    initialize(*msg);
    return;
  }

  // convert new messages to ENU
  double east, north, up;
  enu_frame_->Forward(msg->latitude, msg->longitude, msg->altitude, east, north,
                      up);

  Filter::MeasurementVector measurement;
  measurement << east, north, up;

  last_filter_stamp_ = rclcpp::Time(msg->header.stamp);

  // Use the receiver's covariance (ENU, row-major) when it is reported
  const auto cov_type = msg->position_covariance_type;
  if (cov_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
    const auto &c = msg->position_covariance;
    Filter::MeasurementCovarianceMatrix R;

    if (cov_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN) {
      R << c[0], c[1], c[2],
           c[3], c[4], c[5],
           c[6], c[7], c[8];
    } else { // APPROXIMATED / DIAGONAL_KNOWN: use the diagonal only
      R.setZero();
      R.diagonal() << c[0], c[4], c[8];
    }

    if (R.allFinite() && R.diagonal().minCoeff() > 0.0) {
      filter_->update(measurement, R);
      return;
    }

    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Invalid GNSS covariance, using default R.");
  }

  filter_->update(measurement);
}

void MSFLocalization::initialize(const sensor_msgs::msg::NavSatFix &msg) {
  // Is datum used?
  // YES: use config datum
  if (use_datum_) {
    latitude_ = datum_[0];
    longitude_ = datum_[1];
    altitude_ = datum_[2];
  }
  // NO: use first GNSS message
  else {
    latitude_ = msg.latitude;
    longitude_ = msg.longitude;
    altitude_ = msg.altitude;
  }

  enu_frame_.emplace(latitude_, longitude_, altitude_,
                     GeographicLib::Geocentric::WGS84());

  RCLCPP_WARN_STREAM(get_logger(), "=== Origin set ===> lat: "
                                       << latitude_ << " lon: " << longitude_
                                       << " alt: " << altitude_);

  // Initial position is the first fix expressed in the map (ENU) frame.
  // It is zero without datum, and the offset from the datum otherwise.
  double east, north, up;
  enu_frame_->Forward(msg.latitude, msg.longitude, msg.altitude, east, north,
                      up);

  initial_state_.setZero();
  initial_state_.head<3>() << east, north, up;

  /// Create kalman filter
  filter_ = msf_localization_core::FilterCreator::create_filter(
      filter_type_, initial_state_, initial_covariance_);

  last_filter_stamp_ = rclcpp::Time(msg.header.stamp);

  if (save_trajectory_) {
    open_trajectory_file();
  }

  // ECEF position of the origin and rotation matrix M (row-major) that
  // transforms ENU vectors to ECEF, i.e. the orientation of map in earth.
  const GeographicLib::Geocentric &earth = GeographicLib::Geocentric::WGS84();
  double ecef_x, ecef_y, ecef_z;
  std::vector<double> M(9);
  earth.Forward(latitude_, longitude_, altitude_, ecef_x, ecef_y, ecef_z, M);

  const tf2::Matrix3x3 enu_to_ecef(M[0], M[1], M[2],
                                   M[3], M[4], M[5],
                                   M[6], M[7], M[8]);
  tf2::Quaternion q;
  enu_to_ecef.getRotation(q);

  // publish origin as map frame (earth -> map)
  geometry_msgs::msg::TransformStamped t;

  t.header.stamp = now();
  t.header.frame_id = world_frame_;
  t.child_frame_id = map_frame_;

  t.transform.translation.x = ecef_x;
  t.transform.translation.y = ecef_y;
  t.transform.translation.z = ecef_z;
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  origin_stb_->sendTransform(t);
}

void MSFLocalization::timer_callback() {

  // Nothing to publish before the first valid GNSS fix
  if (!filter_ || !enu_frame_.has_value()) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Waiting for first valid GNSS fix...");
    return;
  }

  const rclcpp::Time stamp = now();

  Filter::StateVector current_state_ = filter_->get_state();

  // std::cout << "\n---- State: ----\n" << current_state_ << '\n';

  Filter::StateCovarianceMatrix current_covariance_ = filter_->get_covariance();

  tf2::Quaternion q;
  q.setRPY(current_state_(3), current_state_(4), current_state_(5));

  double qx = q.x();
  double qy = q.y();
  double qz = q.z();
  double qw = q.w();

  // ---- Trajectory saver ----
  if (save_trajectory_) {
    save_trajectory_pose(current_state_, q);
  }

  // ---- map -> base_link transform ----
  geometry_msgs::msg::TransformStamped current_t;
  current_t.header.stamp = stamp;
  current_t.header.frame_id = map_frame_;
  current_t.child_frame_id = body_frame_;

  current_t.transform.translation.x = current_state_(0);
  current_t.transform.translation.y = current_state_(1);
  current_t.transform.translation.z = current_state_(2);
  current_t.transform.rotation.x = qx;
  current_t.transform.rotation.y = qy;
  current_t.transform.rotation.z = qz;
  current_t.transform.rotation.w = qw;

  body_tb_->sendTransform(current_t);

  // ---- Publish Odometry ----
  auto odom = nav_msgs::msg::Odometry();
  odom.header.stamp = stamp;
  odom.header.frame_id = map_frame_;
  odom.child_frame_id = body_frame_;
  odom.pose.pose.position.x = current_state_(0);
  odom.pose.pose.position.y = current_state_(1);
  odom.pose.pose.position.z = current_state_(2);

  odom.pose.pose.orientation.x = qx;
  odom.pose.pose.orientation.y = qy;
  odom.pose.pose.orientation.z = qz;
  odom.pose.pose.orientation.w = qw;

  odom.pose.covariance[0] = current_covariance_(0, 0);
  odom.pose.covariance[7] = current_covariance_(1, 1);
  odom.pose.covariance[14] = current_covariance_(2, 2);
  odom.pose.covariance[21] = current_covariance_(3, 3);
  odom.pose.covariance[28] = current_covariance_(4, 4);
  odom.pose.covariance[35] = current_covariance_(5, 5);

  odom.twist.twist.linear.x = current_state_(6);
  odom.twist.twist.linear.y = current_state_(7);
  odom.twist.twist.linear.z = current_state_(8);

  odom.twist.covariance[0] = current_covariance_(6, 6);
  odom.twist.covariance[7] = current_covariance_(7, 7);
  odom.twist.covariance[14] = current_covariance_(8, 8);

  odom_pub_->publish(odom);

  // ---- Global path publish ----
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = map_frame_;
  pose.pose.position.x = current_state_(0);
  pose.pose.position.y = current_state_(1);
  pose.pose.position.z = current_state_(2);

  pose.pose.orientation.x = qx;
  pose.pose.orientation.y = qy;
  pose.pose.orientation.z = qz;
  pose.pose.orientation.w = qw;

  global_path_.header.stamp = stamp;
  global_path_.header.frame_id = map_frame_;
  global_path_.poses.push_back(pose);

  // keep the trajectory bounded (drop the oldest poses)
  if (global_path_.poses.size() > max_path_size_) {
    global_path_.poses.erase(global_path_.poses.begin(),
                             global_path_.poses.end() -
                                 static_cast<std::ptrdiff_t>(max_path_size_));
  }

  path_pub_->publish(global_path_);

  // ---- Fused GNSS / INS publish ----
  auto fused_gnss = sensor_msgs::msg::NavSatFix();
  fused_gnss.header.stamp = stamp;
  fused_gnss.header.frame_id = body_frame_;
  fused_gnss.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  fused_gnss.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;

  enu_frame_->Reverse(current_state_(0), current_state_(1), current_state_(2),
                      fused_gnss.latitude, fused_gnss.longitude,
                      fused_gnss.altitude);

  // NavSatFix covariance is expressed in ENU, which matches the map frame
  fused_gnss.position_covariance = {
      current_covariance_(0, 0), current_covariance_(0, 1), current_covariance_(0, 2),
      current_covariance_(1, 0), current_covariance_(1, 1), current_covariance_(1, 2),
      current_covariance_(2, 0), current_covariance_(2, 1), current_covariance_(2, 2)};
  fused_gnss.position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN;

  fused_gnss_pub_->publish(fused_gnss);
}

void MSFLocalization::open_trajectory_file() {
  namespace fs = std::filesystem;

  std::error_code ec;
  fs::create_directories(trajectory_output_dir_, ec);

  if (ec) {
    RCLCPP_ERROR_STREAM(get_logger(),
                        "Cannot create trajectory output directory '"
                            << trajectory_output_dir_ << "': " << ec.message()
                            << ". Trajectory will not be saved.");
    save_trajectory_ = false;
    return;
  }

  // file name: <filter_type>_trajectory_<YYYYmmdd_HHMMSS>.txt
  const std::time_t now_time = std::time(nullptr);
  std::tm local_time{};
  localtime_r(&now_time, &local_time);

  std::ostringstream file_name;
  file_name << filter_type_ << "_trajectory_"
            << std::put_time(&local_time, "%Y%m%d_%H%M%S") << ".txt";

  const fs::path file_path = fs::path(trajectory_output_dir_) / file_name.str();

  trajectory_file_.open(file_path);

  if (!trajectory_file_.is_open()) {
    RCLCPP_ERROR_STREAM(get_logger(), "Cannot open trajectory file '"
                                          << file_path.string()
                                          << "'. Trajectory will not be saved.");
    save_trajectory_ = false;
    return;
  }

  trajectory_file_ << "# TUM format, poses of '" << body_frame_ << "' in '"
                   << map_frame_ << "' (ENU)\n"
                   << "# timestamp x y z qx qy qz qw\n";
  trajectory_file_.flush();

  RCLCPP_WARN_STREAM(get_logger(),
                     "=== Saving trajectory to ===> " << file_path.string());
}

void MSFLocalization::save_trajectory_pose(const Filter::StateVector &state,
                                           const tf2::Quaternion &q) {
  if (!trajectory_file_.is_open() || !last_filter_stamp_) {
    return;
  }

  // write only if the filter processed a new measurement
  const std::int64_t stamp_ns = last_filter_stamp_->nanoseconds();
  if (last_saved_stamp_ns_ && *last_saved_stamp_ns_ == stamp_ns) {
    return;
  }
  last_saved_stamp_ns_ = stamp_ns;

  trajectory_file_ << std::fixed << std::setprecision(9)
                   << last_filter_stamp_->seconds() << ' '
                   << std::setprecision(6)
                   << state(0) << ' ' << state(1) << ' ' << state(2) << ' '
                   << std::setprecision(9)
                   << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w()
                   << '\n';

  // flush each pose so the file is complete even if the node is killed
  trajectory_file_.flush();
}

} // namespace msf_localization