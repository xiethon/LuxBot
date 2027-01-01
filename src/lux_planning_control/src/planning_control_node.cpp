#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lux_interfaces/msg/safety_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

namespace
{
struct Waypoint
{
  double x{0.0};
  double y{0.0};
  bool is_turn_corner{false};
};

double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
}  // namespace

/**
 * Boustrophedon (弓字形) Coverage Path Planner & Safe Trajectory Tracker.
 *
 * Workflow:
 *   1. Subscribes to /map/work_area (safety-inset polygon from lux_map_server) and generates
 *      parallel swaths along the long X-axis with configurable brush width & overlap.
 *   2. Publishes /plan/coverage_path (nav_msgs/Path) for Foxglove 3D visualization.
 *   3. Exposes /planning/start_cleaning and /planning/stop_cleaning services.
 *   4. Tracks waypoints cleanly with in-place heading alignment at corners (zero-radius turns)
 *      and outputs /cmd_vel_nav (which is vetted by sim_safety_mcu_node before reaching chassis).
 */
class PlanningControlNode : public rclcpp::Node
{
public:
  PlanningControlNode()
  : Node("lux_planning_control_node")
  {
    this->declare_parameter<double>("brush_width_m", 0.82);
    this->declare_parameter<double>("overlap_ratio", 0.15);
    this->declare_parameter<double>("cruise_speed_mps", 0.38);
    this->declare_parameter<double>("turn_approach_speed_mps", 0.18);
    this->declare_parameter<double>("max_angular_rps", 0.55);
    this->declare_parameter<double>("waypoint_tol_m", 0.18);
    this->declare_parameter<double>("align_enter_rad", 0.30);   // ~17 deg -> stop & pivot
    this->declare_parameter<double>("align_exit_rad", 0.08);    // ~4.5 deg -> resume driving
    this->declare_parameter<double>("kp_yaw", 1.6);

    brush_width_ = this->get_parameter("brush_width_m").as_double();
    overlap_ratio_ = this->get_parameter("overlap_ratio").as_double();
    cruise_speed_ = this->get_parameter("cruise_speed_mps").as_double();
    approach_speed_ = this->get_parameter("turn_approach_speed_mps").as_double();
    max_angular_ = this->get_parameter("max_angular_rps").as_double();
    wp_tol_ = this->get_parameter("waypoint_tol_m").as_double();
    align_enter_rad_ = this->get_parameter("align_enter_rad").as_double();
    align_exit_rad_ = this->get_parameter("align_exit_rad").as_double();
    kp_yaw_ = this->get_parameter("kp_yaw").as_double();

    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    work_area_sub_ = this->create_subscription<geometry_msgs::msg::PolygonStamped>(
      "/map/work_area", map_qos,
      std::bind(&PlanningControlNode::workAreaCb, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/global", 10,
      std::bind(&PlanningControlNode::odomCb, this, std::placeholders::_1));

    safety_sub_ = this->create_subscription<lux_interfaces::msg::SafetyStatus>(
      "/safety/status", 10,
      std::bind(&PlanningControlNode::safetyCb, this, std::placeholders::_1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav", 10);
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/plan/coverage_path", map_qos);

    start_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/planning/start_cleaning",
      std::bind(&PlanningControlNode::startCb, this, std::placeholders::_1, std::placeholders::_2));
    stop_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/planning/stop_cleaning",
      std::bind(&PlanningControlNode::stopCb, this, std::placeholders::_1, std::placeholders::_2));

    ctrl_timer_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration(std::chrono::milliseconds(50)),  // 20 Hz control loop
      std::bind(&PlanningControlNode::controlLoop, this));

    path_timer_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration(std::chrono::seconds(1)),
      std::bind(&PlanningControlNode::publishPath, this));

    RCLCPP_INFO(
      this->get_logger(),
      "lux_planning_control_node ready (call /planning/start_cleaning to begin autonomous sweep).");
  }

private:
  void workAreaCb(const geometry_msgs::msg::PolygonStamped::SharedPtr msg)
  {
    if (msg->polygon.points.size() < 3) {
      return;
    }

    double x_min = std::numeric_limits<double>::max();
    double x_max = std::numeric_limits<double>::lowest();
    double y_min = std::numeric_limits<double>::max();
    double y_max = std::numeric_limits<double>::lowest();
    double z_sum = 0.0;

    for (const auto & pt : msg->polygon.points) {
      x_min = std::min(x_min, static_cast<double>(pt.x));
      x_max = std::max(x_max, static_cast<double>(pt.x));
      y_min = std::min(y_min, static_cast<double>(pt.y));
      y_max = std::max(y_max, static_cast<double>(pt.y));
      z_sum += pt.z;
    }
    path_z_ = z_sum / static_cast<double>(msg->polygon.points.size());

    // Only regenerate if bounds changed meaningfully (avoid resetting active mission on 1Hz refresh)
    if (has_plan_ &&
      std::abs(x_min - plan_x_min_) < 0.02 && std::abs(x_max - plan_x_max_) < 0.02 &&
      std::abs(y_min - plan_y_min_) < 0.02 && std::abs(y_max - plan_y_max_) < 0.02)
    {
      return;
    }

    plan_x_min_ = x_min;
    plan_x_max_ = x_max;
    plan_y_min_ = y_min;
    plan_y_max_ = y_max;

    generateBoustrophedonPlan(x_min, x_max, y_min, y_max);
    publishPath();
  }

  void generateBoustrophedonPlan(double x_min, double x_max, double y_min, double y_max)
  {
    waypoints_.clear();
    const double step_nominal = std::max(0.25, brush_width_ * (1.0 - overlap_ratio_));
    const double span_y = y_max - y_min;
    const int num_swaths = std::max(2, static_cast<int>(std::ceil(span_y / step_nominal)) + 1);
    const double dy = span_y / static_cast<double>(num_swaths - 1);

    const double seg_len = 2.0;  // intermediate waypoints every 2m along long swath
    for (int i = 0; i < num_swaths; ++i) {
      const double y = y_min + i * dy;
      const bool forward = (i % 2 == 0);
      const double xs = forward ? x_min : x_max;
      const double xe = forward ? x_max : x_min;
      const double dist = std::abs(xe - xs);
      const int n_segs = std::max(1, static_cast<int>(std::ceil(dist / seg_len)));

      for (int s = 0; s <= n_segs; ++s) {
        const double t = static_cast<double>(s) / static_cast<double>(n_segs);
        const double x = xs + t * (xe - xs);
        const bool is_corner = (s == 0 || s == n_segs);
        waypoints_.push_back({x, y, is_corner});
      }
    }

    has_plan_ = !waypoints_.empty();
    wp_idx_ = 0;
    RCLCPP_INFO(
      this->get_logger(),
      "Generated boustrophedon plan: %d swaths (dy=%.2fm), %zu waypoints across x=[%.2f,%.2f], y=[%.2f,%.2f].",
      num_swaths, dy, waypoints_.size(), x_min, x_max, y_min, y_max);
  }

  void publishPath()
  {
    if (!has_plan_) {
      return;
    }
    nav_msgs::msg::Path path;
    path.header.stamp = this->get_clock()->now();
    path.header.frame_id = "map";
    path.poses.reserve(waypoints_.size());
    double last_yaw = 0.0;
    for (size_t i = 0; i < waypoints_.size(); ++i) {
      const auto & wp = waypoints_[i];
      if (i + 1 < waypoints_.size()) {
        last_yaw = std::atan2(waypoints_[i + 1].y - wp.y, waypoints_[i + 1].x - wp.x);
      }
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, last_yaw);

      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = wp.x;
      ps.pose.position.y = wp.y;
      ps.pose.position.z = path_z_ + 0.03;
      ps.pose.orientation.x = q.x();
      ps.pose.orientation.y = q.y();
      ps.pose.orientation.z = q.z();
      ps.pose.orientation.w = q.w();
      path.poses.push_back(ps);
    }
    path_pub_->publish(path);
  }

  void odomCb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    cur_x_ = msg->pose.pose.position.x;
    cur_y_ = msg->pose.pose.position.y;
    tf2::Quaternion q(
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z,
      msg->pose.pose.orientation.w);
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);
    cur_yaw_ = y;
    has_odom_ = true;
  }

  void safetyCb(const lux_interfaces::msg::SafetyStatus::SharedPtr msg)
  {
    safety_estop_ = msg->estop_active;
    safety_reason_ = msg->reason;
  }

  void startCb(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
  {
    if (!has_plan_) {
      resp->success = false;
      resp->message = "No coverage plan available yet (waiting for /map/work_area).";
      return;
    }
    if (!has_odom_) {
      resp->success = false;
      resp->message = "No /odometry/global localization received yet.";
      return;
    }
    if (wp_idx_ >= waypoints_.size()) {
      wp_idx_ = 0;
    }
    active_ = true;
    aligning_ = true;
    resp->success = true;
    resp->message = "Autonomous boustrophedon cleaning STARTED (wp " +
      std::to_string(wp_idx_) + "/" + std::to_string(waypoints_.size()) + ").";
    RCLCPP_INFO(this->get_logger(), "%s", resp->message.c_str());
  }

  void stopCb(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
  {
    active_ = false;
    publishZeroVel();
    resp->success = true;
    resp->message = "Autonomous cleaning STOPPED at waypoint " + std::to_string(wp_idx_) + ".";
    RCLCPP_INFO(this->get_logger(), "%s", resp->message.c_str());
  }

  void publishZeroVel()
  {
    geometry_msgs::msg::Twist stop;
    cmd_pub_->publish(stop);
  }

  void controlLoop()
  {
    if (!active_) {
      return;
    }
    if (!has_odom_ || !has_plan_) {
      publishZeroVel();
      return;
    }
    if (safety_estop_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Autonomous control paused by Safety MCU interlock: %s", safety_reason_.c_str());
      publishZeroVel();
      return;
    }

    // Advance reached waypoints
    while (wp_idx_ < waypoints_.size()) {
      const double d = std::hypot(waypoints_[wp_idx_].x - cur_x_, waypoints_[wp_idx_].y - cur_y_);
      if (d <= wp_tol_) {
        ++wp_idx_;
        if (wp_idx_ < waypoints_.size() && waypoints_[wp_idx_ - 1].is_turn_corner) {
          RCLCPP_INFO(
            this->get_logger(), "Reached swath corner (%zu/%zu), aligning next heading...",
            wp_idx_, waypoints_.size());
        }
      } else {
        break;
      }
    }

    if (wp_idx_ >= waypoints_.size()) {
      active_ = false;
      publishZeroVel();
      RCLCPP_INFO(this->get_logger(), "=== COVERAGE MISSION COMPLETE (100%% of swaths swept)! ===");
      return;
    }

    const auto & target = waypoints_[wp_idx_];
    const double dx = target.x - cur_x_;
    const double dy = target.y - cur_y_;
    const double dist = std::hypot(dx, dy);
    const double target_yaw = std::atan2(dy, dx);
    const double yaw_err = wrapAngle(target_yaw - cur_yaw_);

    // Hysteresis between in-place pivot alignment and straight-line tracking
    if (aligning_) {
      if (std::abs(yaw_err) <= align_exit_rad_) {
        aligning_ = false;
      }
    } else if (std::abs(yaw_err) >= align_enter_rad_) {
      aligning_ = true;
    }

    geometry_msgs::msg::Twist cmd;
    const double w = std::clamp(kp_yaw_ * yaw_err, -max_angular_, max_angular_);
    if (aligning_) {
      cmd.linear.x = 0.0;
      cmd.angular.z = w;
    } else {
      // Smooth slowdown approaching end corners for pinpoint accuracy
      double v = cruise_speed_;
      if (target.is_turn_corner && dist < 1.2) {
        v = std::max(approach_speed_, cruise_speed_ * (dist / 1.2));
      }
      // Reduce forward speed proportionally if heading error is non-trivial
      v *= std::max(0.3, std::cos(yaw_err));
      cmd.linear.x = v;
      cmd.angular.z = w;
    }
    cmd_pub_->publish(cmd);
  }

  double brush_width_{0.82};
  double overlap_ratio_{0.15};
  double cruise_speed_{0.38};
  double approach_speed_{0.18};
  double max_angular_{0.55};
  double wp_tol_{0.18};
  double align_enter_rad_{0.30};
  double align_exit_rad_{0.08};
  double kp_yaw_{1.6};

  std::vector<Waypoint> waypoints_;
  size_t wp_idx_{0};
  bool has_plan_{false};
  double plan_x_min_{0.0}, plan_x_max_{0.0}, plan_y_min_{0.0}, plan_y_max_{0.0};
  double path_z_{1.20};

  double cur_x_{0.0}, cur_y_{0.0}, cur_yaw_{0.0};
  bool has_odom_{false};
  bool safety_estop_{false};
  std::string safety_reason_{"OK"};

  bool active_{false};
  bool aligning_{true};

  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr work_area_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<lux_interfaces::msg::SafetyStatus>::SharedPtr safety_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::TimerBase::SharedPtr ctrl_timer_;
  rclcpp::TimerBase::SharedPtr path_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlanningControlNode>());
  rclcpp::shutdown();
  return 0;
}
