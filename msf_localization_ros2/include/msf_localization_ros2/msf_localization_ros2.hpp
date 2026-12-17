#pragma once

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

#include "GeographicLib/Geocentric.hpp"
#include "GeographicLib/LocalCartesian.hpp"

#include "filters/filter.hpp"
#include "filters/lkf.hpp"
#include "filters/ekf.hpp"
#include "filters/ukf.hpp"
#include "filters/eskf.hpp"
#include "filters/filter_creator.hpp"

namespace msf_localization {

using msf_localization_core::Filter;

/**
 * @brief ROS2 API for State Estimation.
 *
 * Subscribes GNSS and IMU topics and calls related kalman filter step
 * as prediction or update.
 */
class MSFLocalization : public rclcpp::Node {
public:
  explicit MSFLocalization(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  /**
   * @brief Declare package parameters
   */
  void declare_parameters();

  /**
   * @brief Load package parameters
   */
  void load_parameters();

  /**
   * @brief Print package parameters
   */
  void print_parameters() const;

  /**
   * @brief IMU subscriber callback.
   *
   * @param msg IMU sensor data
   */
  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /**
   * @brief GNSS subscriber callback.
   *
   * @param msg GNSS sensor data
   */
  void gnss_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);

  /**
   * @brief Sets the ENU origin, publishes earth -> map and creates the filter
   * at the position of the first GNSS fix.
   *
   * @param msg first valid GNSS fix
   */
  void initialize(const sensor_msgs::msg::NavSatFix &msg);

  /**
   * @brief Timer for publishers.
   */
  void timer_callback();

  /**
   * @brief Creates the output directory and opens a new trajectory file
   * named <filter_type>_trajectory_<YYYYmmdd_HHMMSS>.txt.
   */
  void open_trajectory_file();

  /**
   * @brief Appends the current pose to the trajectory file in TUM format
   * (timestamp x y z qx qy qz qw). A pose is written only if the filter
   * processed a new measurement since the last written pose.
   *
   * @param state current filter state
   * @param q current orientation
   */
  void save_trajectory_pose(const Filter::StateVector &state,
                            const tf2::Quaternion &q);

  /// Filter type parameter
  std::string filter_type_;

  /// GNSS topic to subscribe
  std::string gnss_topic_;

  /// IMU topic to subscribe
  std::string imu_topic_;

  /// Odometry topic to publish
  std::string odom_topic_;

  /// Trajectory topic to publish
  std::string trajectory_topic_;

  /// GNSS/INS topic to publish
  std::string fused_gnss_topic_;

  /// World frame
  std::string world_frame_;

  /// Map frame
  std::string map_frame_;

  /// Body frame
  std::string body_frame_;

  /// Datum is used or not
  bool use_datum_;

  //// Datum information
  std::vector<double> datum_;

  /// Origin latitude
  double latitude_;

  /// Origin longitude
  double longitude_;

  /// Origin altitude
  double altitude_;

  /// Trajectory saver is enabled or not
  bool save_trajectory_;

  /// Directory of the saved trajectory files
  std::string trajectory_output_dir_;

  /// Trajectory output file (TUM format)
  std::ofstream trajectory_file_;

  /// Sensor stamp of the last measurement processed by the filter
  std::optional<rclcpp::Time> last_filter_stamp_;

  /// Sensor stamp [ns] of the last pose written to the trajectory file
  std::optional<std::int64_t> last_saved_stamp_ns_;

  /// Stamp of the previous IMU message, used to compute dt
  std::optional<rclcpp::Time> last_imu_stamp_;

  /// Maximum accepted time between IMU messages [s]; larger gaps are skipped
  static constexpr double max_imu_dt_ = 0.5;

  /// Global trajectory
  nav_msgs::msg::Path global_path_;

  /// Maximum number of poses kept in the published trajectory
  static constexpr std::size_t max_path_size_ = 10000;

  /// Static transform publisher for earth to map (earth -> map)
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> origin_stb_;

  /// Dynamic transform publisher for map to base_link ( map -> base_link)
  std::unique_ptr<tf2_ros::TransformBroadcaster> body_tb_;

  /// GNSS subscriber
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;

  /// IMU subscriber
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  /// Odometry publisher
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  /// Path publisher
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

  /// GNSS / INS publisher
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fused_gnss_pub_;

  /// Publisher Timer
  rclcpp::TimerBase::SharedPtr pub_timer_;

  /// GeographicLib ENU frame
  std::optional<GeographicLib::LocalCartesian> enu_frame_;

  // initial state for bayes filter
  Filter::StateVector initial_state_;

  // initial covariance for bayes filter
  Filter::StateCovarianceMatrix initial_covariance_;

  // Filter object (created on the first valid GNSS fix)
  std::unique_ptr<Filter> filter_;
};
} // namespace msf_localization