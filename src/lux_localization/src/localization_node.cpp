#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "lux_interfaces/msg/gnss_heading.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/transform_broadcaster.h"

namespace
{
constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84E2 = 0.00669437999014;
constexpr double kDegToRad = M_PI / 180.0;

double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
}  // namespace

/**
 * Dual-antenna RTK + IMU + Wheel Odometry fusion node.
 *
 * Responsibilities:
 *   1. Projects WGS84 /gnss/main/fix into fixed station ENU map frame.
 *   2. Applies 3D antenna lever-arm compensation using IMU roll/pitch and dual-antenna yaw.
 *   3. Applies RTK quality gating (FIXED / FLOAT / SINGLE / LOST) to smoothly update the
 *      map -> odom transform while preserving continuous local odometry for controllers.
 *   4. Broadcasts dynamic TF (map -> odom) and publishes /odometry/global + /localization/path.
 */
class LocalizationNode : public rclcpp::Node
{
public:
  LocalizationNode()
  : Node("lux_localization_node")
  {
    this->declare_parameter<double>("origin_lat", 36.402150);
    this->declare_parameter<double>("origin_lon", 94.903210);
    this->declare_parameter<double>("origin_alt", 2810.5);
    this->declare_parameter<double>("table_height_m", 1.20);
    this->declare_parameter<double>("lever_arm_x", 0.30);
    this->declare_parameter<double>("lever_arm_y", 0.00);
    this->declare_parameter<double>("lever_arm_z", 0.40);
    this->declare_parameter<double>("fixed_gain", 0.30);
    this->declare_parameter<double>("float_gain", 0.02);

    origin_lat_ = this->get_parameter("origin_lat").as_double();
    origin_lon_ = this->get_parameter("origin_lon").as_double();
    table_z_ = this->get_parameter("table_height_m").as_double();
    arm_x_ = this->get_parameter("lever_arm_x").as_double();
    arm_y_ = this->get_parameter("lever_arm_y").as_double();
    arm_z_ = this->get_parameter("lever_arm_z").as_double();
    fixed_gain_ = this->get_parameter("fixed_gain").as_double();
    float_gain_ = this->get_parameter("float_gain").as_double();

    // Initialize map -> odom directly on the PV table surface
    mo_z_ = table_z_;

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    auto sensor_qos = rclcpp::SensorDataQoS();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      std::bind(&LocalizationNode::odomCb, this, std::placeholders::_1));
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", sensor_qos,
      std::bind(&LocalizationNode::imuCb, this, std::placeholders::_1));
    fix_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      "/gnss/main/fix", 10,
      std::bind(&LocalizationNode::fixCb, this, std::placeholders::_1));
    heading_sub_ = this->create_subscription<lux_interfaces::msg::GnssHeading>(
      "/gnss/heading", 10,
      std::bind(&LocalizationNode::headingCb, this, std::placeholders::_1));

    global_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odometry/global", 10);
    trail_pub_ = this->create_publisher<nav_msgs::msg::Path>("/localization/path", 10);
    trail_msg_.header.frame_id = "map";

    // Broadcast map -> odom & global pose at 30 Hz (bound to ROS clock for sim/real consistency)
    timer_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration(std::chrono::milliseconds(33)),
      std::bind(&LocalizationNode::publishEstimate, this));

    RCLCPP_INFO(
      this->get_logger(),
      "lux_localization_node active (ENU origin=[%.6f, %.6f], z=%.2fm, lever_arm=[%.2f,%.2f,%.2f]).",
      origin_lat_, origin_lon_, table_z_, arm_x_, arm_y_, arm_z_);
  }

private:
  void imuCb(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    tf2::Quaternion q(
      msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);
    imu_roll_ = r;
    imu_pitch_ = p;
  }

  void odomCb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    odom_x_ = msg->pose.pose.position.x;
    odom_y_ = msg->pose.pose.position.y;
    tf2::Quaternion q(
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z,
      msg->pose.pose.orientation.w);
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);
    odom_yaw_ = y;
    odom_vx_ = msg->twist.twist.linear.x;
    odom_wz_ = msg->twist.twist.angular.z;
    has_odom_ = true;
  }

  void headingCb(const lux_interfaces::msg::GnssHeading::SharedPtr msg)
  {
    rtk_mode_ = msg->rtk_mode;
    if (msg->heading_valid && std::isfinite(msg->heading_enu_rad)) {
      rtk_yaw_ = msg->heading_enu_rad;
      has_heading_ = true;
    } else {
      has_heading_ = false;
    }
  }

  void fixCb(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    if (!has_odom_ || !std::isfinite(msg->latitude) || !std::isfinite(msg->longitude)) {
      return;
    }

    // Dynamic covariance / mode gating
    double gain = 0.0;
    if (rtk_mode_ == lux_interfaces::msg::GnssHeading::MODE_FIXED) {
      gain = fixed_gain_;
    } else if (rtk_mode_ == lux_interfaces::msg::GnssHeading::MODE_FLOAT) {
      gain = float_gain_;
    } else {
      // SINGLE or LOST -> reject GNSS update, rely purely on local odometry dead-reckoning
      return;
    }

    // WGS84 -> local ENU (East = +X, North = +Y) using exact ellipsoid radii
    const double lat_ref = origin_lat_ * kDegToRad;
    const double sin_lat = std::sin(lat_ref);
    const double denom = std::sqrt(1.0 - kWgs84E2 * sin_lat * sin_lat);
    const double rn = kWgs84A / denom;
    const double rm = kWgs84A * (1.0 - kWgs84E2) / (denom * denom * denom);
    const double ant_e = (msg->longitude - origin_lon_) * kDegToRad * rn * std::cos(lat_ref);
    const double ant_n = (msg->latitude - origin_lat_) * kDegToRad * rm;

    // Sanity innovation gate: reject absurd GNSS outliers (>500m from station origin)
    if (std::hypot(ant_e, ant_n) > 500.0) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Rejected extreme GNSS outlier: ENU=(%.1f, %.1f) m", ant_e, ant_n);
      return;
    }

    // Current fused yaw estimate (use dual-antenna RTK yaw when valid)
    const double cur_yaw = wrapAngle(mo_yaw_ + odom_yaw_);
    const double yaw_for_arm = has_heading_ ? rtk_yaw_ : cur_yaw;

    // 3D lever-arm compensation: p_base_enu = p_ant_enu - R(roll, pitch, yaw) * r_arm
    tf2::Matrix3x3 rot;
    rot.setRPY(imu_roll_, imu_pitch_, yaw_for_arm);
    tf2::Vector3 arm_world = rot * tf2::Vector3(arm_x_, arm_y_, arm_z_);
    const double meas_base_x = ant_e - arm_world.x();
    const double meas_base_y = ant_n - arm_world.y();

    // Update map -> odom yaw first when dual-antenna heading is valid
    if (has_heading_) {
      const double target_mo_yaw = wrapAngle(rtk_yaw_ - odom_yaw_);
      if (!initialized_) {
        mo_yaw_ = target_mo_yaw;
      } else {
        mo_yaw_ = wrapAngle(mo_yaw_ + gain * wrapAngle(target_mo_yaw - mo_yaw_));
      }
    }

    // Solve map -> odom translation so that T(map->odom) * p_odom == p_base_meas
    const double cy = std::cos(mo_yaw_);
    const double sy = std::sin(mo_yaw_);
    const double pred_x = cy * odom_x_ - sy * odom_y_;
    const double pred_y = sy * odom_x_ + cy * odom_y_;
    const double target_mo_x = meas_base_x - pred_x;
    const double target_mo_y = meas_base_y - pred_y;

    if (!initialized_) {
      mo_x_ = target_mo_x;
      mo_y_ = target_mo_y;
      initialized_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "RTK localization locked: map->odom=[%.3f, %.3f, %.2f], yaw=%.1f deg",
        mo_x_, mo_y_, mo_z_, mo_yaw_ / kDegToRad);
    } else {
      mo_x_ += gain * (target_mo_x - mo_x_);
      mo_y_ += gain * (target_mo_y - mo_y_);
    }
  }

  void publishEstimate()
  {
    const auto now = this->get_clock()->now();

    // 1. Broadcast dynamic TF: map -> odom
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = now;
    tf_msg.header.frame_id = "map";
    tf_msg.child_frame_id = "odom";
    tf_msg.transform.translation.x = mo_x_;
    tf_msg.transform.translation.y = mo_y_;
    tf_msg.transform.translation.z = mo_z_;
    tf2::Quaternion q_mo;
    q_mo.setRPY(0.0, 0.0, mo_yaw_);
    tf_msg.transform.rotation.x = q_mo.x();
    tf_msg.transform.rotation.y = q_mo.y();
    tf_msg.transform.rotation.z = q_mo.z();
    tf_msg.transform.rotation.w = q_mo.w();
    tf_broadcaster_->sendTransform(tf_msg);

    if (!has_odom_) {
      return;
    }

    // 2. Compute fused global pose in map frame
    const double cy = std::cos(mo_yaw_);
    const double sy = std::sin(mo_yaw_);
    const double gx = mo_x_ + cy * odom_x_ - sy * odom_y_;
    const double gy = mo_y_ + sy * odom_x_ + cy * odom_y_;
    const double gyaw = wrapAngle(mo_yaw_ + odom_yaw_);

    nav_msgs::msg::Odometry odom_out;
    odom_out.header.stamp = now;
    odom_out.header.frame_id = "map";
    odom_out.child_frame_id = "base_footprint";
    odom_out.pose.pose.position.x = gx;
    odom_out.pose.pose.position.y = gy;
    odom_out.pose.pose.position.z = table_z_;

    tf2::Quaternion q_g;
    q_g.setRPY(imu_roll_, imu_pitch_, gyaw);
    odom_out.pose.pose.orientation.x = q_g.x();
    odom_out.pose.pose.orientation.y = q_g.y();
    odom_out.pose.pose.orientation.z = q_g.z();
    odom_out.pose.pose.orientation.w = q_g.w();
    odom_out.twist.twist.linear.x = odom_vx_;
    odom_out.twist.twist.angular.z = odom_wz_;
    global_odom_pub_->publish(odom_out);

    // 3. Append to driven trail path every 0.15 m once RTK has locked
    if (initialized_ && std::hypot(gx - last_trail_x_, gy - last_trail_y_) >= 0.15) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.stamp = now;
      ps.header.frame_id = "map";
      ps.pose = odom_out.pose.pose;
      ps.pose.position.z = table_z_ + 0.05;
      trail_msg_.header.stamp = now;
      trail_msg_.poses.push_back(ps);
      if (trail_msg_.poses.size() > 2000) {
        trail_msg_.poses.erase(trail_msg_.poses.begin());
      }
      trail_pub_->publish(trail_msg_);
      last_trail_x_ = gx;
      last_trail_y_ = gy;
    }
  }

  double origin_lat_{36.402150};
  double origin_lon_{94.903210};
  double table_z_{1.20};
  double arm_x_{0.30};
  double arm_y_{0.0};
  double arm_z_{0.40};
  double fixed_gain_{0.30};
  double float_gain_{0.02};

  // Current map -> odom estimate
  double mo_x_{0.0}, mo_y_{0.0}, mo_z_{1.20}, mo_yaw_{0.0};
  bool initialized_{false};

  // Latest sensor values
  double odom_x_{0.0}, odom_y_{0.0}, odom_yaw_{0.0}, odom_vx_{0.0}, odom_wz_{0.0};
  bool has_odom_{false};
  double imu_roll_{0.0}, imu_pitch_{0.0};
  double rtk_yaw_{0.0};
  bool has_heading_{false};
  uint8_t rtk_mode_{lux_interfaces::msg::GnssHeading::MODE_LOST};

  double last_trail_x_{1e9}, last_trail_y_{1e9};
  nav_msgs::msg::Path trail_msg_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  rclcpp::Subscription<lux_interfaces::msg::GnssHeading>::SharedPtr heading_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr global_odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trail_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
