#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "obstacle_avoidance.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "smooth_avoidance.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;
// A latched avoidance stop is released once d_obs exceeds d_brake by this much (m)
constexpr double kAvoidReleaseMargin = 0.3;
// ... for this many consecutive cycles (1 s at 10 Hz), so a detection flicker does not release it
constexpr int kAvoidReleaseCycles = 10;
// Largest move of the obstacle centre between cycles still counted as the same estimate (m)
constexpr double kAvoidCenterJump = 0.25;
// Pose integrity (updatePose): data older than these stops the robot (s). AMCL republishes
// map->odom on every scan, future-dated by its transform_tolerance.
constexpr double kOdomTimeout = 0.5;
constexpr double kLocalizationTimeout = 1.5;
constexpr double kScanTimeout = 0.5;
// Largest odom->base_footprint change per second the robot can really make (controller limits are
// 1.0 m/s and 1.5 rad/s), plus a per-cycle slack. Faster changes are odometry glitches.
constexpr double kMaxSpeed = 1.2;
constexpr double kMaxYawRate = 2.0;
constexpr double kPoseSlack = 0.05;
constexpr double kYawSlack = 0.05;
// Largest move of the robot's map pose caused by one map->odom (AMCL) correction update. Measured
// on the robot, not on the map->odom translation: a 0.7 deg AMCL yaw update moves that translation
// by 0.3 m when the robot is 25 m from the odom origin, which held the robot at nearly every B1 turn
constexpr double kCorrectionJump = 0.3;
constexpr double kCorrectionYawJump = 0.25;
// Consistent cycles needed after a fault before driving again (1.5 s at 10 Hz)
constexpr int kPoseSettleCycles = 15;
// Drive mode switch (/carrierbot/drive_mode, from the GUI via MQTT robot/drive_mode): the
// firmware sends it on CAN 0x020. 1 = the board drives from the gamepad, 2 = autonomous.
constexpr int kDriveModeGamepad = 1;
constexpr int kDriveModeAuto = 2;
// The bridge publishes a whole route within milliseconds; a waypoint arriving later than this
// after the previous one is a new mission and replaces the unfinished route
constexpr double kNewMissionGap = 1.0;
// Every GUI route starts with the robot pose (rounded to mm). Seeing that first point again within
// the same burst means a second route list arrived (the goal was planned twice) and is not a stop.
constexpr double kRepeatedRouteStartTolerance = 0.01;

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double normalizeAngle(double angle)
{
  angle = std::fmod(angle + kPi, 2.0 * kPi);
  if (angle < 0.0) {
    angle += 2.0 * kPi;
  }
  return angle - kPi;
}

double clamp(double value, double lower, double upper)
{
  return std::max(lower, std::min(value, upper));
}

std::string guidanceLogPath()
{
  std::ostringstream filename;
  const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm local_time{};
  localtime_r(&now, &local_time);
  filename << "guidance_" << std::put_time(&local_time, "%Y%m%d_%H%M%S") << ".csv";

  const char * prefixes = std::getenv("COLCON_PREFIX_PATH");
  if (prefixes != nullptr) {
    std::string prefix(prefixes);
    prefix = prefix.substr(0, prefix.find(':'));
    const std::string install_suffix = "/install";
    if (prefix.size() > install_suffix.size() &&
      prefix.compare(prefix.size() - install_suffix.size(), install_suffix.size(), install_suffix) == 0)
    {
      return prefix.substr(0, prefix.size() - install_suffix.size()) +
             "/src/carrierbot_datalog/data/" + filename.str();
    }
  }
  return "/tmp/" + filename.str();
}
}  // namespace

// ROS 2 port of robot_fablab_ws/src/guidance_node/src/guidance_node.cpp.
// It deliberately tracks the waypoint list directly instead of asking Nav2 to
// plan and complete one NavigateToPose action per waypoint.
class FablabGuidanceNode : public rclcpp::Node
{
public:
  FablabGuidanceNode()
  : Node("fablab_guidance_node")
  {
    linear_speed_ = declare_parameter<double>("linear_speed", 0.6);
    angular_speed_ = declare_parameter<double>("angular_speed", 0.5);
    goal_radius_ = declare_parameter<double>("goal_radius", 0.5);
    cycle_seconds_ = declare_parameter<double>("cycle", 0.1);
    max_linear_speed_ = declare_parameter<double>("linear_speed_max", 0.6);
    max_angular_speed_ = declare_parameter<double>("angular_speed_max", 0.8);
    kd_ = declare_parameter<double>("KD", 0.7);
    min_linear_speed_ = declare_parameter<double>("min_speed_linear", 0.3);
    direct_ = declare_parameter<double>("direct", 1.0);
    delta_min_ = declare_parameter<double>("delta_min", 0.5);
    delta_max_ = declare_parameter<double>("delta_max", 0.8);
    lookahead_gamma_ = declare_parameter<double>("lookahead_gamma", 4.0);
    corner_turn_threshold_ = declare_parameter<double>("corner_turn_threshold", 0.35);
    corner_advance_ = declare_parameter<double>("corner_advance", 0.0);
    corner_slowdown_distance_ = declare_parameter<double>("corner_slowdown_distance", 0.8);
    corner_max_speed_ = declare_parameter<double>("corner_max_speed", 0.35);
    turn_heading_threshold_ = declare_parameter<double>("turn_heading_threshold", 0.35);
    turn_heading_max_speed_ = declare_parameter<double>("turn_heading_max_speed", 0.18);
    // Final waypoint: stop closer than the intermediate switch radius, approaching slowly
    final_goal_radius_ = declare_parameter<double>("final_goal_radius", 0.15);
    final_slowdown_distance_ = declare_parameter<double>("final_slowdown_distance", 0.6);
    final_max_speed_ = declare_parameter<double>("final_max_speed", 0.2);
    start_alignment_threshold_ = declare_parameter<double>("start_alignment_threshold", 0.35);
    start_alignment_tolerance_ = declare_parameter<double>("start_alignment_tolerance", 0.20);
    start_alignment_angular_speed_ = declare_parameter<double>("start_alignment_angular_speed", 0.25);
    danger_distance_ = declare_parameter<double>("danger_distance", 0.55);
    safety_enabled_ = declare_parameter<bool>("safety_enabled", true);
    pose_topic_ = declare_parameter<std::string>("pose_topic", "/amcl_pose");
    initial_pose_topic_ = declare_parameter<std::string>("initial_pose_topic", "/initialpose");
    waypoint_topic_ = declare_parameter<std::string>("waypoint_topic", "/fablab_waypoints");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    // Reactive avoidance of the paper (Section V); defaults follow Table I
    avoidance_enabled_ = declare_parameter<bool>("avoidance_enabled", true);
    avoid_params_.robot_radius = declare_parameter<double>("robot_radius", 0.52);
    avoid_params_.clearance = declare_parameter<double>("avoid_clearance", 0.1);
    avoid_params_.avoid_distance = declare_parameter<double>("avoid_distance", 2.5);
    avoid_params_.stop_min_clearance = declare_parameter<double>("stop_min_clearance", 0.3);
    avoid_params_.actuator_delay = declare_parameter<double>("actuator_delay", 0.17);
    avoid_params_.brake_decel = declare_parameter<double>("brake_decel", 0.6);
    avoid_params_.wall_margin = declare_parameter<double>("avoid_wall_margin", 0.08);
    avoid_params_.max_lateral = declare_parameter<double>("avoid_max_lateral", 2.5);
    avoid_params_.switch_radius = goal_radius_;
    sense_distance_ = declare_parameter<double>("sense_distance", 5.0);
    // Raw /scan also hits the robot's own frame; ignore returns closer than this to the robot centre
    avoid_self_radius_ = declare_parameter<double>("avoid_self_radius", 0.6);
    // Side preferred for the first detour (-1 = pass the obstacle on the right, +1 = left); later
    // detours prefer the side of the previous one
    avoid_side_ = static_cast<int>(declare_parameter<int64_t>("avoid_side", -1));
    avoid_confirm_cycles_ = static_cast<int>(declare_parameter<int64_t>("avoid_confirm_cycles", 3));
    // Scan points this close to an occupied map cell are walls, not new obstacles
    map_ignore_radius_ = declare_parameter<double>("map_ignore_radius", 0.15);
    map_topic_ = declare_parameter<std::string>("map_topic", "/map");
    guidance_log_path_ = declare_parameter<std::string>("guidance_log_path", guidanceLogPath());
    // Detour planner (smooth_avoidance.hpp): sampled smooth curve resampled into waypoints that
    // the unchanged LOS + PD tracker follows
    smooth_params_.samples = static_cast<int>(declare_parameter<int64_t>("smooth_samples", 48));
    smooth_params_.refine_samples =
      static_cast<int>(declare_parameter<int64_t>("smooth_refine_samples", 24));
    smooth_params_.temperature = declare_parameter<double>("smooth_temperature", 1.0);
    smooth_params_.waypoint_spacing = declare_parameter<double>("smooth_waypoint_spacing", 1.0);
    smooth_params_.max_turn = declare_parameter<double>("smooth_max_turn", 0.35);
    smooth_params_.hard_turn = declare_parameter<double>("smooth_hard_turn", 0.7);
    smooth_params_.ramp_min = declare_parameter<double>("smooth_ramp_min", 1.0);
    smooth_params_.ramp_max = declare_parameter<double>("smooth_ramp_max", 2.5);
    // Wide obstacles: the longest ramp is at least this times the offset the narrower side needs
    smooth_params_.ramp_per_offset = declare_parameter<double>("smooth_ramp_per_offset", 2.0);
    smooth_params_.w_curvature = declare_parameter<double>("smooth_w_curvature", 4.0);
    smooth_params_.w_peak_curvature = declare_parameter<double>("smooth_w_peak_curvature", 2.0);
    smooth_params_.w_clearance = declare_parameter<double>("smooth_w_clearance", 2.0);
    smooth_params_.w_length = declare_parameter<double>("smooth_w_length", 1.0);
    // Penalises time spent off the path, so the detour rejoins soon after the obstacle instead of
    // on the longest, gentlest ramp
    smooth_params_.w_deviation = declare_parameter<double>("smooth_w_deviation", 2.0);
    smooth_params_.hold_extra = declare_parameter<double>("smooth_hold_extra", 0.5);
    smooth_params_.edge_margin = declare_parameter<double>("smooth_edge_margin", 0.1);
    smooth_params_.w_turn = declare_parameter<double>("smooth_w_turn", 20.0);
    smooth_params_.w_side_switch = declare_parameter<double>("smooth_w_side_switch", 1.0);
    // The LiDAR sees only the near faces: the obstacle is assumed this deep behind them. A longer
    // obstacle shows up while the detour is followed, and the detour is then planned again (m)
    smooth_params_.shadow_depth = declare_parameter<double>("smooth_shadow_depth", 0.5);
    // A first detour is planned at min(avoid_distance, base + per_offset * offset), offset being
    // the lateral offset the narrower side needs: a narrow obstacle is passed later (m, m/m)
    smooth_params_.trigger_base = declare_parameter<double>("smooth_trigger_base", 1.2);
    smooth_params_.trigger_per_offset = declare_parameter<double>("smooth_trigger_per_offset", 0.9);
    // Speed on a smooth detour: v = sqrt(a_lat * leg / turn) at the next detour waypoint, so the
    // robot keeps a steady speed through gentle bends instead of dropping to min_speed_linear at
    // every inserted point (m/s^2)
    smooth_lateral_accel_ = declare_parameter<double>("smooth_lateral_accel", 0.2);

    if (
      smooth_params_.samples < 2 || smooth_params_.refine_samples < 0 ||
      smooth_params_.temperature <= 0.0 ||
      smooth_params_.waypoint_spacing <= goal_radius_ ||
      smooth_params_.max_turn <= 0.0 || smooth_params_.hard_turn < smooth_params_.max_turn ||
      smooth_params_.ramp_min <= 0.0 || smooth_params_.ramp_max < smooth_params_.ramp_min ||
      smooth_params_.shadow_depth < 0.0 || smooth_params_.w_deviation < 0.0 ||
      smooth_params_.ramp_per_offset < 0.0 || smooth_params_.hold_extra < 0.0 ||
      smooth_params_.edge_margin < 0.0 ||
      smooth_params_.trigger_base < 0.0 || smooth_params_.trigger_per_offset < 0.0 ||
      smooth_lateral_accel_ <= 0.0)
    {
      throw std::runtime_error("Invalid smooth avoidance parameters");
    }
    last_avoid_side_ = avoid_side_;

    if (
      cycle_seconds_ <= 0.0 || goal_radius_ <= 0.0 ||
      delta_min_ <= 0.0 || delta_max_ < delta_min_ || lookahead_gamma_ < 0.0 ||
      corner_turn_threshold_ <= 0.0 || corner_advance_ < 0.0 ||
      corner_slowdown_distance_ <= 0.0 || corner_max_speed_ <= 0.0 ||
      turn_heading_threshold_ <= 0.0 || turn_heading_max_speed_ <= 0.0 ||
      final_goal_radius_ <= 0.0 || final_slowdown_distance_ <= 0.0 || final_max_speed_ <= 0.0 ||
      start_alignment_tolerance_ <= 0.0 ||
      start_alignment_threshold_ < start_alignment_tolerance_ ||
      start_alignment_angular_speed_ <= 0.0 ||
      avoid_params_.robot_radius <= 0.0 || avoid_params_.clearance < 0.0 ||
      avoid_params_.avoid_distance <= 0.0 ||
      avoid_params_.brake_decel <= 0.0 || sense_distance_ < avoid_params_.avoid_distance)
    {
      throw std::runtime_error("Invalid Fablab guidance parameters");
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    cmd_publisher_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    arrival_publisher_ = create_publisher<std_msgs::msg::Bool>("/fablab_arrival", 10);
    // AMCL publishes /amcl_pose latched (transient local) and only again after the robot moves.
    // This node starts ~10 s after AMCL sets its initial pose, so a volatile subscription missed
    // that one message and the robot waited for a pose forever (fablab_new, 04/12)
    pose_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      pose_topic_, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&FablabGuidanceNode::poseCallback, this, std::placeholders::_1));
    initial_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      initial_pose_topic_, 10,
      std::bind(&FablabGuidanceNode::poseCallback, this, std::placeholders::_1));
    waypoint_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      waypoint_topic_, 100,
      std::bind(&FablabGuidanceNode::waypointCallback, this, std::placeholders::_1));
    drive_mode_subscription_ = create_subscription<std_msgs::msg::Int32>(
      "/carrierbot/drive_mode", 10,
      std::bind(&FablabGuidanceNode::driveModeCallback, this, std::placeholders::_1));
    if (avoidance_enabled_) {
      map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        map_topic_, rclcpp::QoS(1).transient_local().reliable(),
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr message) {map_ = message;});
    }
    if (safety_enabled_ || avoidance_enabled_) {
      scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, 10,
        std::bind(&FablabGuidanceNode::scanCallback, this, std::placeholders::_1));
    }

    control_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(cycle_seconds_)),
      std::bind(&FablabGuidanceNode::controlCallback, this));

    guidance_log_.open(guidance_log_path_);
    if (guidance_log_.is_open()) {
      guidance_log_ <<
        "time_s,segment,amcl_x,amcl_y,amcl_yaw,start_x,start_y,goal_x,goal_y,"
        "cross_track,long_track,lookahead,target_heading,heading_error,remaining_distance,"
        "linear_cmd,angular_cmd,safety_stop,finished,"
        "avoid_state,obstacle_x,obstacle_y,obstacle_r,obstacle_distance,pose_hold,manual,"
        "avoid_side\n";
      RCLCPP_INFO(get_logger(), "Guidance CSV: %s", guidance_log_path_.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "Cannot open guidance CSV: %s", guidance_log_path_.c_str());
    }

    RCLCPP_INFO(
      get_logger(),
      "Fablab LOS-PD mode ready: direct waypoint tracking, goal_radius=%.2f m, cycle=%.2f s",
      goal_radius_, cycle_seconds_);
  }

private:
  void poseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message)
  {
    x_ = message->pose.pose.position.x;
    y_ = message->pose.pose.position.y;
    const auto & orientation = message->pose.pose.orientation;
    theta_ = std::atan2(
      2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
      1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z));
    const bool received_first_pose = !has_pose_;
    has_pose_ = true;

    if (received_first_pose && !pending_waypoints_.empty()) {
      startMissionAtCurrentPose();
      for (const auto & waypoint : pending_waypoints_) {
        appendWaypoint(waypoint.first, waypoint.second);
      }
      pending_waypoints_.clear();
    }
  }

  void waypointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    // The GUI Cancel button sends nothing to the robot, so a goal picked after a cancel used to be
    // appended to the old route (robot went back to the old one) and the stack had to be restarted
    const rclcpp::Time now = get_clock()->now();
    const bool new_burst = last_waypoint_time_.nanoseconds() != 0 &&
      (now - last_waypoint_time_).seconds() > kNewMissionGap;
    last_waypoint_time_ = now;
    const double waypoint_x = message->pose.position.x;
    const double waypoint_y = message->pose.position.y;
    const bool has_route = !waypoints_.empty() || !pending_waypoints_.empty();
    // A second list appended to the first sent the robot from the destination back to the route
    // start (16/11: turned left at Stair, drove into the wall after WI)
    const bool repeated_start = has_route && !new_burst && !arrival_published_ &&
      std::hypot(waypoint_x - route_first_x_, waypoint_y - route_first_y_) <
      kRepeatedRouteStartTolerance;
    if ((arrival_published_ || new_burst || repeated_start) && has_route) {
      RCLCPP_WARN(
        get_logger(), "New mission received; replacing the %s Fablab route",
        repeated_start ? "just received" : (arrival_published_ ? "completed" : "unfinished"));
      waypoints_.clear();
      pending_waypoints_.clear();
      current_segment_ = 0;
      arrival_published_ = false;
      finished_ = false;
      resetAvoidance();
    }
    if (waypoints_.empty() && pending_waypoints_.empty()) {
      route_first_x_ = waypoint_x;
      route_first_y_ = waypoint_y;
    }

    if (!has_pose_) {
      pending_waypoints_.emplace_back(waypoint_x, waypoint_y);
      RCLCPP_WARN(
        get_logger(), "Queueing Fablab waypoint until /amcl_pose or /initialpose is available");
      return;
    }

    if (waypoints_.empty()) {
      startMissionAtCurrentPose();
    }
    appendWaypoint(waypoint_x, waypoint_y);
  }

  void startMissionAtCurrentPose()
  {
    waypoints_.emplace_back(x_, y_);
    current_segment_ = 0;
    finished_ = false;
    start_alignment_pending_ = true;
    start_alignment_active_ = false;
    integral_ = 0.0;
    RCLCPP_INFO(get_logger(), "Added Fablab start waypoint: (%.3f, %.3f)", x_, y_);
  }

  void appendWaypoint(double waypoint_x, double waypoint_y)
  {
    // The GUI currently includes its current pose as the first route element.
    // The original Fablab node adds that start point itself, so ignore it when it lies
    // within goal_radius: it would be reached at once, but the robot first turned towards
    // it (often behind) and swung 0.3 m off the next leg on B1.
    if (waypoints_.size() == 1 &&
      std::hypot(waypoint_x - waypoints_.front().first, waypoint_y - waypoints_.front().second) <
      goal_radius_)
    {
      RCLCPP_INFO(get_logger(), "Ignoring duplicate route start waypoint");
      return;
    }

    waypoints_.emplace_back(waypoint_x, waypoint_y);
    RCLCPP_INFO(
      get_logger(), "Received Fablab waypoint %zu: (%.3f, %.3f)",
      waypoints_.size() - 1, waypoint_x, waypoint_y);
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr message)
  {
    last_scan_time_ = get_clock()->now();
    scan_received_ = true;
    if (avoidance_enabled_) {
      storeScanPoints(*message);
    }
    if (!safety_enabled_) {
      return;
    }
    int danger_count = 0;
    for (std::size_t i = 0; i < message->ranges.size(); ++i) {
      const float range = message->ranges[i];
      const double angle = message->angle_min + i * message->angle_increment;
      if (std::abs(normalizeAngle(angle - kPi)) > kPi / 2.0) {
        continue;
      }
      if (std::isfinite(range) && range >= 0.5F && range <= danger_distance_) {
        ++danger_count;
        if (danger_count >= 30) {
          safety_stop_ = true;
          return;
        }
      }
    }
    safety_stop_ = false;
  }

  // Scan points in the map frame, in scan order, flagged when they are not on the static map
  void storeScanPoints(const sensor_msgs::msg::LaserScan & message)
  {
    if (!laser_offset_known_) {
      try {
        const auto transform = tf_buffer_->lookupTransform(
          "base_footprint", message.header.frame_id, tf2::TimePointZero);
        laser_x_ = transform.transform.translation.x;
        laser_y_ = transform.transform.translation.y;
        const auto & q = transform.transform.rotation;
        laser_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        laser_offset_known_ = true;
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    scan_points_.clear();
    scan_point_is_new_.clear();
    const double cos_theta = std::cos(theta_);
    const double sin_theta = std::sin(theta_);
    for (std::size_t i = 0; i < message.ranges.size(); ++i) {
      const float range = message.ranges[i];
      if (!std::isfinite(range) || range < message.range_min || range > sense_distance_) {
        continue;
      }
      const double angle = laser_yaw_ + message.angle_min + i * message.angle_increment;
      const double base_x = laser_x_ + range * std::cos(angle);
      const double base_y = laser_y_ + range * std::sin(angle);
      if (std::hypot(base_x, base_y) < avoid_self_radius_) {
        continue;
      }
      const fablab_avoidance::Point point{
        x_ + base_x * cos_theta - base_y * sin_theta,
        y_ + base_x * sin_theta + base_y * cos_theta};
      scan_points_.push_back(point);
      scan_point_is_new_.push_back(!onStaticMap(point));
    }
  }

  bool onStaticMap(const fablab_avoidance::Point & point) const
  {
    if (!map_ || map_->info.resolution <= 0.0) {
      return false;
    }
    const auto & info = map_->info;
    const int cell_x = static_cast<int>(std::floor((point.x - info.origin.position.x) / info.resolution));
    const int cell_y = static_cast<int>(std::floor((point.y - info.origin.position.y) / info.resolution));
    const int reach = static_cast<int>(std::ceil(map_ignore_radius_ / info.resolution));
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dx = -reach; dx <= reach; ++dx) {
        const int x = cell_x + dx;
        const int y = cell_y + dy;
        if (x < 0 || y < 0 || x >= static_cast<int>(info.width) || y >= static_cast<int>(info.height)) {
          continue;
        }
        if (map_->data[static_cast<std::size_t>(y) * info.width + x] >= 50) {
          return true;
        }
      }
    }
    return false;
  }

  // Occupied static map cells within sense_distance of the robot, appended as wall points. They
  // come after the scan points, so the obstacle member flags (scan indices) never skip them.
  void appendMapWalls(
    const fablab_avoidance::Point & robot, std::vector<fablab_avoidance::Point> & points) const
  {
    if (!map_ || map_->info.resolution <= 0.0) {
      return;
    }
    const auto & info = map_->info;
    const double resolution = info.resolution;
    const int robot_x = static_cast<int>(std::floor((robot.x - info.origin.position.x) / resolution));
    const int robot_y = static_cast<int>(std::floor((robot.y - info.origin.position.y) / resolution));
    const int reach = static_cast<int>(std::ceil(sense_distance_ / resolution));
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dx = -reach; dx <= reach; ++dx) {
        const int x = robot_x + dx;
        const int y = robot_y + dy;
        if (x < 0 || y < 0 || x >= static_cast<int>(info.width) || y >= static_cast<int>(info.height) ||
          std::hypot(dx, dy) > reach ||
          map_->data[static_cast<std::size_t>(y) * info.width + x] < 50)
        {
          continue;
        }
        points.push_back({info.origin.position.x + (x + 0.5) * resolution,
            info.origin.position.y + (y + 0.5) * resolution});
      }
    }
  }

  void resetAvoidance()
  {
    avoid_stop_ = false;
    avoid_end_segment_ = 0;
    avoid_confirm_count_ = 0;
    avoid_latched_ = false;
    avoid_release_count_ = 0;
    obstacle_ = fablab_avoidance::Obstacle();
    detour_side_ = 0;
  }

  // Detection, decision and stopping monitor of the paper (Eq. 19, 20). On a valid plan the
  // robot pose and the smooth detour waypoints are inserted before the segment goal; the original waypoints are
  // followed again once the segment ending at that goal is active.
  void updateAvoidance()
  {
    avoid_stop_ = false;
    obstacle_ = fablab_avoidance::Obstacle();
    if (!avoidance_enabled_ || finished_ || start_alignment_pending_ ||
      current_segment_ + 1 >= waypoints_.size())
    {
      avoid_confirm_count_ = 0;
      return;
    }
    const fablab_avoidance::Point robot{x_, y_};
    const fablab_avoidance::Point start{
      waypoints_[current_segment_].first, waypoints_[current_segment_].second};
    const fablab_avoidance::Point goal{
      waypoints_[current_segment_ + 1].first, waypoints_[current_segment_ + 1].second};
    // Only points ahead of the robot heading count: right after a turn onto a diagonal leg the
    // segment band also covers points beside or behind the robot, which then latch the stop forever
    std::vector<bool> is_ahead = scan_point_is_new_;
    const double heading_x = std::cos(theta_);
    const double heading_y = std::sin(theta_);
    for (std::size_t i = 0; i < scan_points_.size(); ++i) {
      if ((scan_points_[i].x - x_) * heading_x + (scan_points_[i].y - y_) * heading_y <= 0.0) {
        is_ahead[i] = false;
      }
    }
    obstacle_ = fablab_avoidance::detectObstacle(
      scan_points_, is_ahead, robot, start, goal, avoid_params_);
    const double brake_distance = fablab_avoidance::brakeDistance(last_linear_cmd_, avoid_params_);
    if (avoid_latched_) {
      // Once stopped, stay stopped: d_obs jitters around d_brake, and every creep forward brings
      // the obstacle closer to avoid_self_radius, where its points are dropped and it vanishes.
      // Release only after the obstacle is gone or clearly beyond d_brake for a while.
      if (obstacle_.found && obstacle_.surface_distance <= brake_distance + kAvoidReleaseMargin) {
        avoid_release_count_ = 0;
      } else {
        ++avoid_release_count_;
      }
      if (avoid_release_count_ < kAvoidReleaseCycles) {
        avoid_stop_ = true;
        return;
      }
      avoid_latched_ = false;
      avoid_release_count_ = 0;
      avoid_confirm_count_ = 0;
    }
    if (obstacle_.found && obstacle_.surface_distance <= brake_distance) {
      avoid_stop_ = true;
      avoid_latched_ = true;
      avoid_release_count_ = 0;
      return;
    }
    if (current_segment_ + 1 < avoid_end_segment_) {
      updateDetour(robot, is_ahead);
      return;
    }
    if (!obstacle_.found || obstacle_.surface_distance >= avoid_params_.avoid_distance ||
      obstacle_.surface_distance >= fablab_avoidance::detourTriggerDistance(
        obstacle_, scan_points_, is_ahead, start, goal, avoid_params_, smooth_params_))
    {
      avoid_confirm_count_ = 0;
      return;
    }
    // Plan only on an estimate that has settled: close to the obstacle the nearest point can
    // switch to another face or a neighbouring object and move the centre by more than 0.5 m
    if (avoid_confirm_count_ > 0 &&
      fablab_avoidance::distance(obstacle_.center, last_obstacle_center_) > kAvoidCenterJump)
    {
      avoid_confirm_count_ = 0;
    }
    last_obstacle_center_ = obstacle_.center;
    if (++avoid_confirm_count_ < avoid_confirm_cycles_) {
      return;
    }
    detour_line_start_ = start;
    planDetour(robot, is_ahead, false);
  }

  // While a detour is followed, a part of the obstacle that was hidden when it was planned (a
  // long plank seen end-on, a box deeper than assumed) can show up on the rest of the detour.
  // The detour is then planned again from the robot around everything seen so far, on the line
  // of the original segment. The braking check in updateAvoidance still covers the active leg.
  void updateDetour(const fablab_avoidance::Point & robot, const std::vector<bool> & is_ahead)
  {
    std::vector<fablab_avoidance::Point> legs;
    for (std::size_t i = current_segment_ + 1; i <= avoid_end_segment_ && i < waypoints_.size(); ++i) {
      legs.push_back({waypoints_[i].first, waypoints_[i].second});
    }
    const std::size_t hit = fablab_avoidance::blockingPoint(
      scan_points_, is_ahead, robot, legs, avoid_params_.robot_radius + avoid_params_.clearance,
      avoid_params_.avoid_distance);
    if (hit >= scan_points_.size()) {
      avoid_confirm_count_ = 0;
      return;
    }
    if (++avoid_confirm_count_ < avoid_confirm_cycles_) {
      return;
    }
    obstacle_ = fablab_avoidance::clusterAround(scan_points_, is_ahead, hit, robot, avoid_params_);
    planDetour(robot, is_ahead, true);
  }

  // Plans a detour around obstacle_ on the line detour_line_start_ -> segment goal and inserts it
  // after the active segment start. A re-plan first drops the rest of the current detour.
  void planDetour(
    const fablab_avoidance::Point & robot, const std::vector<bool> & is_ahead, bool replan)
  {
    const std::size_t goal_index = replan ? avoid_end_segment_ : current_segment_ + 1;
    const fablab_avoidance::Point goal{waypoints_[goal_index].first, waypoints_[goal_index].second};
    // The scan can miss a wall the legs pass (occluded, or a poor return at a distance), so the
    // legs are also checked against the occupied cells of the static map around the robot
    std::vector<fablab_avoidance::Point> points = scan_points_;
    appendMapWalls(robot, points);
    std::vector<bool> is_obstacle = is_ahead;
    is_obstacle.resize(points.size(), false);
    const auto plan_start = std::chrono::steady_clock::now();
    const auto plan = fablab_avoidance::planSmoothAvoidance(
      obstacle_, points, is_obstacle, robot, detour_line_start_, goal, last_avoid_side_,
      avoid_params_, smooth_params_);
    const double plan_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - plan_start).count();
    const auto & inserted = plan.route;
    if (inserted.empty()) {
      // No detour fits from here (e.g. the robot is still inside a narrow passage). Keep the
      // current path and plan again next cycle; the braking check in updateAvoidance stops the
      // robot if nothing is found before d_brake.
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "No smooth detour around obstacle at (%.2f, %.2f) d=%.2f m (%.1f ms), keeping the %s",
        obstacle_.center.x, obstacle_.center.y, obstacle_.surface_distance, plan_ms,
        replan ? "current detour" : "path");
      return;
    }
    if (replan) {
      waypoints_.erase(
        waypoints_.begin() + static_cast<std::ptrdiff_t>(current_segment_ + 1),
        waypoints_.begin() + static_cast<std::ptrdiff_t>(avoid_end_segment_));
    }
    const auto position = waypoints_.begin() + static_cast<std::ptrdiff_t>(current_segment_ + 1);
    std::vector<std::pair<double, double>> detour;
    for (const auto & point : inserted) {
      detour.emplace_back(point.x, point.y);
    }
    waypoints_.insert(position, detour.begin(), detour.end());
    ++current_segment_;  // the active segment is now robot -> first detour waypoint
    avoid_end_segment_ = current_segment_ + inserted.size();
    avoid_confirm_count_ = 0;
    detour_side_ = plan.side;
    last_avoid_side_ = plan.side;
    RCLCPP_WARN(
      get_logger(),
      "%s obstacle at (%.2f, %.2f) r=%.2f m, d=%.2f m: side=%+d cost=%.2f kmax=%.2f 1/m "
      "valid=%d points=%zu first=(%.2f, %.2f) %.1f ms",
      replan ? "Re-planned detour around" : "Avoiding",
      obstacle_.center.x, obstacle_.center.y, obstacle_.radius, obstacle_.surface_distance,
      plan.side, plan.cost, plan.max_curvature, plan.valid_candidates, inserted.size() - 1,
      inserted[1].x, inserted[1].y, plan_ms);
  }

  double pid(double error)
  {
    const rclcpp::Time now = get_clock()->now();
    double dt = last_pid_time_.nanoseconds() == 0 ? 0.01 : (now - last_pid_time_).seconds();
    dt = std::max(dt, 0.001);
    const double derivative = (error - previous_error_) / dt;
    // The original PID filters its derivative before multiplying by KD.
    // Retaining this is important: without it this port turns substantially
    // harder than the old Robot Fablab controller at a segment transition.
    filtered_derivative_ = 0.2 * derivative + 0.8 * filtered_derivative_;
    // Preserve the Robot Fablab PD call convention: angular_speed is Kp and
    // KD is the derivative coefficient.
    previous_error_ = error;
    last_pid_time_ = now;
    if (std::abs(error) < 0.05) {
      integral_ = clamp(integral_ + 0.1 * cycle_seconds_ * error, -0.1, 0.1);
    }
    return angular_speed_ * error + kd_ * filtered_derivative_ + integral_;
  }

  void controlLos(
    const std::pair<double, double> & goal,
    const std::pair<double, double> & previous)
  {
    const double alpha = std::atan2(goal.second - previous.second, goal.first - previous.first);
    const double segment_length =
      (goal.first - previous.first) * std::cos(alpha) +
      (goal.second - previous.second) * std::sin(alpha);

    if (segment_length <= 1e-6) {
      remaining_distance_ = 0.0;
      linear_x_ = 0.0;
      angular_z_ = 0.0;
      return;
    }

    const double cross_track =
      (-(x_ - previous.first) * std::sin(alpha) +
      (y_ - previous.second) * std::cos(alpha)) * direct_;
    const double long_track =
      (x_ - previous.first) * std::cos(alpha) +
      (y_ - previous.second) * std::sin(alpha);
    const double lookahead =
      (delta_max_ - delta_min_) * std::exp(-lookahead_gamma_ * std::abs(cross_track)) + delta_min_;
    target_heading_ = normalizeAngle(alpha + std::atan(-cross_track / lookahead));
    heading_error_ = normalizeAngle(target_heading_ - theta_);
    start_x_ = previous.first;
    start_y_ = previous.second;
    goal_x_ = goal.first;
    goal_y_ = goal.second;
    cross_track_ = cross_track;
    long_track_ = long_track;
    lookahead_ = lookahead;

    double commanded_angular = clamp(pid(heading_error_), -max_angular_speed_, max_angular_speed_);
    commanded_angular = 0.2 * commanded_angular + 0.8 * angular_z_;
    angular_z_ = commanded_angular;

    remaining_distance_ = std::abs(segment_length - long_track);
    const double remaining_ratio = remaining_distance_ / segment_length;
    if (std::abs(heading_error_) > 0.1) {
      linear_x_ = clamp(
        max_linear_speed_ * std::exp(-3.0 * std::abs(heading_error_)),
        min_linear_speed_, max_linear_speed_);
    } else {
      linear_x_ = clamp(
        linear_speed_ * remaining_ratio, min_linear_speed_, max_linear_speed_);
    }
    if (std::abs(heading_error_) >= turn_heading_threshold_) {
      linear_x_ = std::min(linear_x_, turn_heading_max_speed_);
    }
  }

  void updateRoute()
  {
    if (waypoints_.size() < 2) {
      linear_x_ = 0.0;
      angular_z_ = 0.0;
      return;
    }

    if (current_segment_ + 1 >= waypoints_.size()) {
      linear_x_ = 0.0;
      angular_z_ = 0.0;
      finished_ = true;
      return;
    }

    const auto & previous = waypoints_[current_segment_];
    const auto & goal = waypoints_[current_segment_ + 1];
    if (start_alignment_pending_ && std::hypot(goal.first - x_, goal.second - y_) > goal_radius_) {
      target_heading_ = std::atan2(goal.second - y_, goal.first - x_);
      heading_error_ = normalizeAngle(target_heading_ - theta_);
      start_x_ = previous.first;
      start_y_ = previous.second;
      goal_x_ = goal.first;
      goal_y_ = goal.second;
      remaining_distance_ = std::hypot(goal.first - x_, goal.second - y_);
      if (!start_alignment_active_ && std::abs(heading_error_) > start_alignment_threshold_) {
        start_alignment_active_ = true;
      }
      if (start_alignment_active_) {
        if (std::abs(heading_error_) <= start_alignment_tolerance_) {
          start_alignment_active_ = false;
          start_alignment_pending_ = false;
        } else {
          linear_x_ = 0.0;
          angular_z_ = clamp(
            angular_speed_ * heading_error_,
            -start_alignment_angular_speed_, start_alignment_angular_speed_);
          // Keep the D term fresh: a +-pi heading jump at route start must not be
          // replayed by LOS after aligning (it turned the robot the wrong way)
          previous_error_ = heading_error_;
          filtered_derivative_ = 0.0;
          last_pid_time_ = get_clock()->now();
          return;
        }
      } else {
        start_alignment_pending_ = false;
      }
    }

    controlLos(goal, previous);
    double reach_radius = goal_radius_;
    if (current_segment_ + 2 < waypoints_.size()) {
      const auto & current = waypoints_[current_segment_];
      const auto & goal = waypoints_[current_segment_ + 1];
      const auto & next = waypoints_[current_segment_ + 2];
      const double incoming = std::atan2(goal.second - current.second, goal.first - current.first);
      const double outgoing = std::atan2(next.second - goal.second, next.first - goal.first);
      const double turn = std::abs(normalizeAngle(outgoing - incoming));
      if (current_segment_ + 1 < avoid_end_segment_) {
        // Smooth detour point: one speed from the bend ahead (v^2 * turn / leg <= a_lat) instead of
        // the corner slowdown and the heading-error speed of controlLos, which drop the robot to
        // min_speed_linear at every inserted point. A large heading error still caps the speed.
        const double leg = std::min(
          std::hypot(goal.first - current.first, goal.second - current.second),
          std::hypot(next.first - goal.first, next.second - goal.second));
        const double bend_speed = turn > 1e-3 ?
          std::sqrt(smooth_lateral_accel_ * leg / turn) : max_linear_speed_;
        linear_x_ = clamp(
          std::min(bend_speed, linear_speed_), min_linear_speed_, max_linear_speed_);
        if (std::abs(heading_error_) >= turn_heading_threshold_) {
          linear_x_ = std::min(linear_x_, turn_heading_max_speed_);
        }
      } else if (turn >= corner_turn_threshold_) {
        reach_radius += corner_advance_;
        if (remaining_distance_ <= corner_slowdown_distance_) {
          linear_x_ = std::min(linear_x_, corner_max_speed_);
        }
      } else if (std::abs(heading_error_) <= 0.1 && current_segment_ + 1 > avoid_end_segment_) {
        // Straight-through route waypoint (not a detour point around an obstacle): keep cruising
        // instead of the per-segment slowdown to the minimum speed and the re-acceleration after it
        linear_x_ = clamp(linear_speed_, min_linear_speed_, max_linear_speed_);
      }
    } else {
      reach_radius = final_goal_radius_;
      if (remaining_distance_ <= final_slowdown_distance_) {
        linear_x_ = std::min(linear_x_, final_max_speed_);
      }
    }
    if (remaining_distance_ <= reach_radius)
    {
      ++current_segment_;
      RCLCPP_INFO(get_logger(), "Reached Fablab waypoint %zu", current_segment_);
      if (current_segment_ + 1 >= waypoints_.size()) {
        linear_x_ = 0.0;
        angular_z_ = 0.0;
        finished_ = true;
        if (!arrival_published_) {
          std_msgs::msg::Bool arrival;
          arrival.data = true;
          arrival_publisher_->publish(arrival);
          arrival_published_ = true;
          RCLCPP_INFO(get_logger(), "Reached final Fablab waypoint");
        }
      }
    }
  }

  // Pose for this cycle: map->odom (AMCL) composed with odom->base_footprint (EKF), each checked
  // first, so missing, stale or jumping data stops the robot instead of steering it. On B1 the odom
  // yaw flipped 0.4 rad every cycle after the turn at the stairs and AMCL then jumped 77 deg: the
  // robot over-turned off the lane, projected the walls into free space as obstacles and stopped
  // for good. Returns false while the robot must hold still.
  bool updatePose()
  {
    const rclcpp::Time now = get_clock()->now();
    const char * fault = nullptr;
    geometry_msgs::msg::TransformStamped map_odom;
    geometry_msgs::msg::TransformStamped odom_base;
    try {
      map_odom = tf_buffer_->lookupTransform("map", "odom", tf2::TimePointZero);
      odom_base = tf_buffer_->lookupTransform("odom", "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      fault = "no map->odom->base_footprint TF";
    }
    if (!fault && (now - rclcpp::Time(odom_base.header.stamp)).seconds() > kOdomTimeout) {
      fault = "odometry (EKF) stale";
    } else if (!fault && (now - rclcpp::Time(map_odom.header.stamp)).seconds() > kLocalizationTimeout) {
      fault = "AMCL map->odom stale";
    } else if (!fault && scan_subscription_ &&
      (!scan_received_ || (now - last_scan_time_).seconds() > kScanTimeout))
    {
      fault = "no lidar scan";
    } else if (!fault && avoidance_enabled_ && !map_) {
      fault = "no /map for avoidance";
    }
    if (!fault) {
      const double odom_x = odom_base.transform.translation.x;
      const double odom_y = odom_base.transform.translation.y;
      const double odom_yaw = yawOf(odom_base.transform.rotation);
      const double correction_x = map_odom.transform.translation.x;
      const double correction_y = map_odom.transform.translation.y;
      const double correction_yaw = yawOf(map_odom.transform.rotation);
      if (has_last_tf_) {
        const double dt = std::max((now - last_pose_check_time_).seconds(), cycle_seconds_);
        if (std::hypot(odom_x - last_odom_x_, odom_y - last_odom_y_) > kMaxSpeed * dt + kPoseSlack ||
          std::abs(normalizeAngle(odom_yaw - last_odom_yaw_)) > kMaxYawRate * dt + kYawSlack)
        {
          fault = "odometry jumped (two odom->base_footprint publishers?)";
        } else if (
          std::hypot(
            correction_x - last_correction_x_ +
            (std::cos(correction_yaw) - std::cos(last_correction_yaw_)) * odom_x -
            (std::sin(correction_yaw) - std::sin(last_correction_yaw_)) * odom_y,
            correction_y - last_correction_y_ +
            (std::sin(correction_yaw) - std::sin(last_correction_yaw_)) * odom_x +
            (std::cos(correction_yaw) - std::cos(last_correction_yaw_)) * odom_y) > kCorrectionJump ||
          std::abs(normalizeAngle(correction_yaw - last_correction_yaw_)) > kCorrectionYawJump)
        {
          fault = "AMCL pose jumped";
        }
      }
      has_last_tf_ = true;
      last_pose_check_time_ = now;
      last_odom_x_ = odom_x;
      last_odom_y_ = odom_y;
      last_odom_yaw_ = odom_yaw;
      last_correction_x_ = correction_x;
      last_correction_y_ = correction_y;
      last_correction_yaw_ = correction_yaw;
      // Always take the newest pose, so driving resumes from it once it has settled
      x_ = correction_x + std::cos(correction_yaw) * odom_x - std::sin(correction_yaw) * odom_y;
      y_ = correction_y + std::sin(correction_yaw) * odom_x + std::cos(correction_yaw) * odom_y;
      theta_ = normalizeAngle(correction_yaw + odom_yaw);
    }

    if (fault) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Holding still: %s", fault);
      pose_hold_cycles_ = kPoseSettleCycles;
      return false;
    }
    if (pose_hold_cycles_ > 0 && --pose_hold_cycles_ > 0) {
      return false;
    }
    if (pose_was_held_) {
      resumeAfterPoseHold();
    }
    return true;
  }

  // Driving again after a pose fault: the heading may now differ a lot, so turn in place towards
  // the goal first (start alignment) instead of swinging through it at speed, and drop any stop
  // latched on obstacles that were walls projected with the bad pose
  void resumeAfterPoseHold()
  {
    pose_was_held_ = false;
    RCLCPP_INFO(get_logger(), "Pose consistent again; resuming");
    if (!finished_ && current_segment_ + 1 < waypoints_.size()) {
      start_alignment_pending_ = true;
      start_alignment_active_ = false;
    }
    avoid_latched_ = false;
    avoid_release_count_ = 0;
    avoid_confirm_count_ = 0;
    filtered_derivative_ = 0.0;
    integral_ = 0.0;
  }

  // Mode 1: the board drives from the gamepad, so pause the route; mode 2: resume it
  void driveModeCallback(const std_msgs::msg::Int32::SharedPtr message)
  {
    if (message->data == kDriveModeGamepad && !manual_active_) {
      manual_active_ = true;
      manual_resume_pending_ = false;
      RCLCPP_WARN(get_logger(), "Drive mode 1 (gamepad): route paused");
    } else if (message->data == kDriveModeAuto && manual_active_) {
      manual_active_ = false;
      // Resumed in controlCallback with that cycle's checked pose: x_ here may still be the
      // older /amcl_pose written by poseCallback
      manual_resume_pending_ = true;
      RCLCPP_WARN(get_logger(), "Drive mode 2 (auto): resuming the route");
    }
  }

  // While in gamepad mode the board ignores /cmd_vel; publish zero and pause the route (no
  // avoidance, no waypoint progress). Returns true while it owns /cmd_vel.
  bool updateManualOverride()
  {
    if (!manual_active_) {
      return false;
    }
    // Keep the pose and its jump history current, so the route resumes from where the robot is
    if (!updatePose()) {
      pose_was_held_ = true;
    }
    geometry_msgs::msg::Twist command;
    last_linear_cmd_ = 0.0;  // the route restarts with the normal speed ramp
    cmd_publisher_->publish(command);
    writeGuidanceLog(command);
    return true;
  }

  // Continue the route from where the operator left the robot: drop a detour planned before the
  // override, skip waypoints already reached or passed, and drive from the current pose straight
  // to the next waypoint after turning towards it in place
  void resumeAfterManual()
  {
    manual_resume_pending_ = false;
    if (!has_pose_ || finished_ || current_segment_ + 1 >= waypoints_.size()) {
      RCLCPP_INFO(get_logger(), "Manual override ended; no route to resume");
      return;
    }
    if (current_segment_ + 1 < avoid_end_segment_ && avoid_end_segment_ < waypoints_.size()) {
      waypoints_.erase(
        waypoints_.begin() + static_cast<std::ptrdiff_t>(current_segment_ + 1),
        waypoints_.begin() + static_cast<std::ptrdiff_t>(avoid_end_segment_));
    }
    resetAvoidance();
    while (current_segment_ + 2 < waypoints_.size()) {
      const auto & start = waypoints_[current_segment_];
      const auto & goal = waypoints_[current_segment_ + 1];
      const double length = std::hypot(goal.first - start.first, goal.second - start.second);
      const double along = length <= 1e-6 ? 0.0 :
        ((x_ - start.first) * (goal.first - start.first) +
        (y_ - start.second) * (goal.second - start.second)) / length;
      if (length > 1e-6 && along < length - goal_radius_) {
        break;
      }
      ++current_segment_;
    }
    waypoints_[current_segment_] = {x_, y_};
    start_alignment_pending_ = true;
    start_alignment_active_ = false;
    filtered_derivative_ = 0.0;
    integral_ = 0.0;
    RCLCPP_WARN(
      get_logger(), "Manual override ended; resuming towards waypoint %zu (%.2f, %.2f)",
      current_segment_ + 1, waypoints_[current_segment_ + 1].first,
      waypoints_[current_segment_ + 1].second);
  }

  void controlCallback()
  {
    if (updateManualOverride()) {
      return;
    }
    if (!has_pose_) {
      cmd_publisher_->publish(geometry_msgs::msg::Twist());
      return;
    }
    const bool pose_ok = updatePose();
    if (pose_ok) {
      if (manual_resume_pending_) {
        resumeAfterManual();
      }
      updateAvoidance();
      updateRoute();
    } else {
      pose_was_held_ = true;
      linear_x_ = 0.0;
      angular_z_ = 0.0;
      avoid_stop_ = false;
      obstacle_ = fablab_avoidance::Obstacle();
    }

    geometry_msgs::msg::Twist command;
    if (pose_ok && !finished_ && !safety_stop_ && !avoid_stop_) {
      // Driver wheel limit is 0.9 m/s: keep v + |w|*L/2 below it so turning is not clipped,
      // and v >= |w|*L/2 so the inner wheel never reverses (jerk at corners)
      const double half_turn = std::abs(angular_z_) * 0.57 / 2.0;
      command.linear.x = linear_x_ > 0.0 ?
        std::max(half_turn, std::min(linear_x_, 0.9 - half_turn)) : linear_x_;
      // Speed up at most 0.03 m/s per cycle (0.3 m/s^2) so steps like 0.3 -> 0.6 do not lurch;
      // slowing down stays immediate
      command.linear.x = std::min(command.linear.x, std::max(half_turn, last_linear_cmd_ + 0.03));
      command.angular.z = angular_z_;
    }
    last_linear_cmd_ = command.linear.x;
    cmd_publisher_->publish(command);
    writeGuidanceLog(command);
  }

  void writeGuidanceLog(const geometry_msgs::msg::Twist & command)
  {
    if (!guidance_log_.is_open()) {
      return;
    }
    guidance_log_ << std::fixed << std::setprecision(6)
                  << get_clock()->now().seconds() << ',' << current_segment_ << ','
                  << x_ << ',' << y_ << ',' << theta_ << ','
                  << start_x_ << ',' << start_y_ << ',' << goal_x_ << ',' << goal_y_ << ','
                  << cross_track_ << ',' << long_track_ << ',' << lookahead_ << ','
                  << target_heading_ << ',' << heading_error_ << ',' << remaining_distance_ << ','
                  << command.linear.x << ',' << command.angular.z << ','
                  << safety_stop_ << ',' << finished_ << ','
                  << (avoid_stop_ ? 2 : (current_segment_ + 1 < avoid_end_segment_ ? 1 : 0)) << ','
                  << (obstacle_.found ? obstacle_.center.x : 0.0) << ','
                  << (obstacle_.found ? obstacle_.center.y : 0.0) << ','
                  << obstacle_.radius << ',' << obstacle_.surface_distance << ','
                  << (pose_was_held_ ? 1 : 0) << ',' << (manual_active_ ? 1 : 0) << ','
                  << (current_segment_ + 1 < avoid_end_segment_ ? detour_side_ : 0) << '\n';
    guidance_log_.flush();
  }

  double linear_speed_{0.6};
  double angular_speed_{0.5};
  double goal_radius_{0.5};
  double cycle_seconds_{0.1};
  double max_linear_speed_{0.6};
  double max_angular_speed_{0.8};
  double kd_{0.7};
  double min_linear_speed_{0.3};
  double direct_{1.0};
  double delta_min_{0.5};
  double delta_max_{0.8};
  double lookahead_gamma_{0.2};
  double corner_turn_threshold_{0.35};
  double corner_advance_{0.0};
  double corner_slowdown_distance_{0.8};
  double corner_max_speed_{0.35};
  double turn_heading_threshold_{0.35};
  double turn_heading_max_speed_{0.18};
  double final_goal_radius_{0.15};
  double final_slowdown_distance_{0.6};
  double final_max_speed_{0.2};
  double start_alignment_threshold_{0.35};
  double start_alignment_tolerance_{0.20};
  double start_alignment_angular_speed_{0.25};
  double danger_distance_{0.55};
  bool safety_enabled_{true};
  bool safety_stop_{false};
  bool avoidance_enabled_{true};
  bool avoid_stop_{false};
  fablab_avoidance::Params avoid_params_;
  fablab_avoidance::Obstacle obstacle_;
  double sense_distance_{5.0};
  double avoid_self_radius_{0.6};
  int avoid_side_{-1};
  fablab_avoidance::SmoothParams smooth_params_;
  double smooth_lateral_accel_{0.2};
  int detour_side_{0};          // side of the active detour, +1 left, -1 right
  fablab_avoidance::Point detour_line_start_;  // start of the segment the detour replaces
  int last_avoid_side_{-1};     // side of the previous detour, preferred by the smooth planner
  int avoid_confirm_cycles_{3};
  int avoid_confirm_count_{0};
  bool avoid_latched_{false};
  int avoid_release_count_{0};
  fablab_avoidance::Point last_obstacle_center_;
  std::size_t avoid_end_segment_{0};
  double map_ignore_radius_{0.15};
  bool laser_offset_known_{false};
  double laser_x_{0.0};
  double laser_y_{0.0};
  double laser_yaw_{0.0};
  std::vector<fablab_avoidance::Point> scan_points_;
  std::vector<bool> scan_point_is_new_;
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  double last_linear_cmd_{0.0};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
  bool scan_received_{false};
  bool has_last_tf_{false};
  rclcpp::Time last_pose_check_time_{0, 0, RCL_ROS_TIME};
  double last_odom_x_{0.0};
  double last_odom_y_{0.0};
  double last_odom_yaw_{0.0};
  double last_correction_x_{0.0};
  double last_correction_y_{0.0};
  double last_correction_yaw_{0.0};
  int pose_hold_cycles_{0};
  bool pose_was_held_{false};
  bool manual_active_{false};
  bool manual_resume_pending_{false};
  rclcpp::Time last_waypoint_time_{0, 0, RCL_ROS_TIME};
  double route_first_x_{0.0};
  double route_first_y_{0.0};
  bool has_pose_{false};
  bool finished_{false};
  bool start_alignment_pending_{false};
  bool start_alignment_active_{false};
  bool arrival_published_{false};
  double x_{0.0};
  double y_{0.0};
  double theta_{0.0};
  double linear_x_{0.0};
  double angular_z_{0.0};
  double remaining_distance_{0.0};
  double heading_error_{0.0};
  double previous_error_{0.0};
  double filtered_derivative_{0.0};
  double integral_{0.0};
  double start_x_{0.0};
  double start_y_{0.0};
  double goal_x_{0.0};
  double goal_y_{0.0};
  double cross_track_{0.0};
  double long_track_{0.0};
  double lookahead_{0.0};
  double target_heading_{0.0};
  rclcpp::Time last_pid_time_{0, 0, RCL_ROS_TIME};
  std::size_t current_segment_{0};
  std::string pose_topic_;
  std::string initial_pose_topic_;
  std::string waypoint_topic_;
  std::string scan_topic_;
  std::string map_topic_;
  std::string guidance_log_path_;
  std::vector<std::pair<double, double>> waypoints_;
  std::vector<std::pair<double, double>> pending_waypoints_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arrival_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr drive_mode_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::ofstream guidance_log_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FablabGuidanceNode>());
  rclcpp::shutdown();
  return 0;
}
