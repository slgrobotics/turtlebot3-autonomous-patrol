// navigate_to_room.hpp — BT action node that drives the robot to a map coordinate
// sends map XY and optional yaw to Nav2, using saved XY or coordinates resolved from GPS
// uses the two-phase async pattern:
//   phase 1: async_send_goal → poll goal_future_ in onRunning()
//   phase 2: async_get_result → poll result_future_ in onRunning()
// onHalted() cancels the in-flight goal if the tree preempts (e.g. object detected)

#pragma once

#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <GeographicLib/Geodesic.hpp>
#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <robot_localization/srv/from_ll.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2/utils.hpp>
#include <tf2_ros/transform_listener.hpp>
#include "turtlebot3_autonomous_patrol/bt_logger.hpp"
#include "turtlebot3_autonomous_patrol/motion_preparation.hpp"
#include "turtlebot3_autonomous_patrol/patrol_navigation.hpp"

class NavigateToRoom : public BT::StatefulActionNode
{
  using Clock = std::chrono::steady_clock;

  class ConversionUnavailable : public std::runtime_error
  {
  public:
    using std::runtime_error::runtime_error;
  };

  struct ArrivalTransforms
  {
    explicit ArrivalTransforms(rclcpp::Node& node)
      : listener(buffer, tf2_ros::TransformListener::RequiredInterfaces(node), false)
    {}

    tf2::BufferCore buffer;
    tf2_ros::TransformListener listener;
  };

public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using FromLL = robot_localization::srv::FromLL;

  struct StopGoal
  {
    geometry_msgs::msg::Point position;
    std::optional<geographic_msgs::msg::GeoPoint> geographic_position;
    std::optional<double> yaw_map_frame_deg;
    std::optional<double> yaw_true_north_deg;
  };
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

private:
  struct GoalFeedback
  {
    std::mutex mutex;
    std::shared_ptr<const NavigateToPose::Feedback> latest;
    std::chrono::steady_clock::time_point received_at;
  };

public:
  NavigateToRoom(const std::string& name, const BT::NodeConfiguration& config)
    : BT::StatefulActionNode(name, config), preparation_(config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    BTLogger::init(node_);
    navigation_ = PatrolNavigation::get(config.blackboard);

    if (!config.blackboard->get("patrol_arrival_transforms", transforms_))
    {
      transforms_ = std::make_shared<ArrivalTransforms>(*node_);
      config.blackboard->set("patrol_arrival_transforms", transforms_);
    }
    action_client_ = rclcpp_action::create_client<NavigateToPose>(
      node_, "/navigate_to_pose");
  }

  static BT::PortsList providedPorts()
  {
    // Defer numeric parsing until the selected mode reads its ports.
    return {
      BT::InputPort("x_map_frame_m", "X coordinate in the map frame in meters"),
      BT::InputPort("y_map_frame_m", "Y coordinate in the map frame in meters"),
      BT::InputPort("yaw_map_frame_deg", "Degrees counterclockwise from map +X"),
      BT::InputPort("yaw_true_north_deg", "Degrees clockwise from true north"),
      BT::InputPort("latitude", "Recorded GPS latitude in decimal degrees"),
      BT::InputPort("longitude", "Recorded GPS longitude in decimal degrees"),
      BT::InputPort<std::string>("label", "Name used in navigation logs and RViz")
    };
  }

  std::string stop_label() const
  {
    const auto label = getInput<std::string>("label");
    return label ? label.value() : std::string{};
  }

  std::optional<double> saved_coordinate(const char* port) const
  {
    const auto value = getInput<double>(port);
    if (value && std::isfinite(value.value()))
    {
      return value.value();
    }
    return std::nullopt;
  }

  StopGoal resolve_stop()
  {
    std::string coordinate_mode = "xy";
    node_->get_parameter("coordinate_mode", coordinate_mode);
    StopGoal goal;
    if (coordinate_mode == "xy")
    {
      const auto x = optional_coordinate("x_map_frame_m");
      const auto y = optional_coordinate("y_map_frame_m");
      if (!x || !y)
      {
        throw BT::RuntimeError("missing required input [x_map_frame_m] or [y_map_frame_m]");
      }
      goal.position.x = *x;
      goal.position.y = *y;
      goal.yaw_map_frame_deg = optional_coordinate("yaw_map_frame_deg");
      return goal;
    }

    const auto latitude = optional_coordinate("latitude");
    const auto longitude = optional_coordinate("longitude");
    if (!latitude || !longitude)
    {
      throw BT::RuntimeError("coordinate_mode gps requires latitude and longitude");
    }
    if (std::abs(*latitude) > 90.0 || std::abs(*longitude) > 180.0)
    {
      throw BT::RuntimeError("latitude and longitude must be within range");
    }
    auto& geographic = goal.geographic_position.emplace();
    geographic.latitude = *latitude;
    geographic.longitude = *longitude;
    goal.yaw_true_north_deg = optional_coordinate("yaw_true_north_deg");
    goal.position = to_map(geographic);

    // A failed FromLL callback can return a default point. Confirm a legitimate
    // map origin with a nearby geographic point before using it as a goal.
    if (goal.yaw_true_north_deg || (goal.position.x == 0.0 && goal.position.y == 0.0))
    {
      auto ahead = geographic;
      GeographicLib::Geodesic::WGS84().Direct(
        geographic.latitude, geographic.longitude, goal.yaw_true_north_deg.value_or(90.0), 1.0,
        ahead.latitude, ahead.longitude);
      const auto reference = to_map(ahead);
      const auto dx = reference.x - goal.position.x;
      const auto dy = reference.y - goal.position.y;
      const auto baseline = std::hypot(dx, dy);
      if (!(baseline >= 0.1 && baseline <= 10.0))
      {
        throw ConversionUnavailable("/fromLL returned inconsistent positions for a one-meter offset");
      }
      if (goal.yaw_true_north_deg)
      {
        goal.yaw_map_frame_deg = std::atan2(dy, dx) * 180.0 / std::acos(-1.0);
      }
    }
    return goal;
  }

  BT::NodeStatus onStart() override
  {
    on_demand_ = false;
    label_ = stop_label();
    if (label_.empty())
    {
      label_ = "patrol stop";
    }
    config().blackboard->set("patrol_active_stop_label", label_);
    resolving_stop_ = true;
    next_conversion_attempt_ = Clock::now();
    next_conversion_warning_ = next_conversion_attempt_;
    return onRunning();
  }

  BT::NodeStatus start_on_demand(double x, double y, std::optional<double> yaw_deg)
  {
    on_demand_ = true;
    set_goal_pose(x, y, yaw_deg);
    active_gps_.reset();
    label_ = "on-demand goal";
    preparing_ = true;
    return onRunning();
  }

  std::string on_demand_progress() const
  {
    if (preparing_) return "preparing for navigation";
    if (goal_future_.valid()) return "waiting for Nav2 goal acceptance";
    std::ostringstream message;
    message << "navigating" << std::fixed;
    append_progress(message);
    return message.str();
  }

private:
  void set_goal_pose(double x, double y, std::optional<double> yaw_map_frame_deg)
  {
    goal_x_ = x;
    goal_y_ = y;
    goal_yaw_ = yaw_map_frame_deg ?
      std::optional<double>(*yaw_map_frame_deg * (std::acos(-1.0) / 180.0)) : std::nullopt;
  }

  geometry_msgs::msg::Point to_map(const geographic_msgs::msg::GeoPoint& geographic)
  {
    try
    {
      if (!from_ll_)
      {
        from_ll_ = node_->create_client<FromLL>("/fromLL");
      }
      if (!from_ll_->service_is_ready())
      {
        throw ConversionUnavailable("/fromLL service unavailable");
      }
      auto request = std::make_shared<FromLL::Request>();
      request->ll_point = geographic;
      // The ROS executor spins separately from the patrol tree.
      auto result = from_ll_->async_send_request(request);
      if (result.wait_for(std::chrono::milliseconds(500)) != std::future_status::ready)
      {
        from_ll_->remove_pending_request(result);
        throw ConversionUnavailable("/fromLL did not respond within 500 ms");
      }
      const auto point = result.get()->map_point;
      if (!std::isfinite(point.x) || !std::isfinite(point.y))
      {
        throw ConversionUnavailable("/fromLL returned invalid map coordinates");
      }
      return point;
    }
    catch (const rclcpp::exceptions::RCLError& error)
    {
      throw ConversionUnavailable(std::string("/fromLL request failed: ") + error.what());
    }
  }

  std::optional<double> optional_coordinate(const char* port) const
  {
    if (config().input_ports.count(port) == 0)
    {
      return std::nullopt;
    }
    const auto value = getInput<double>(port);
    if (!value || !std::isfinite(value.value()))
    {
      throw BT::RuntimeError("expected a finite number for [", port, "]");
    }
    return value.value();
  }

  BT::NodeStatus start_motion()
  {
    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.pose.position.x = goal_x_;
    goal_msg.pose.pose.position.y = goal_y_;
    goal_msg.pose.pose.orientation.w = 1.0;  // identity quaternion

    if (goal_yaw_)
    {
      goal_msg.pose.pose.orientation.z = std::sin(*goal_yaw_ / 2.0);
      goal_msg.pose.pose.orientation.w = std::cos(*goal_yaw_ / 2.0);
    }
    else if (on_demand_)
    {
      try
      {
        goal_msg.pose.pose.orientation =
          transforms_->buffer.lookupTransform("map", "base_footprint", tf2::TimePointZero)
          .transform.rotation;
      }
      catch (const tf2::TransformException&)
      {
        BTLogger::log("NavigateToRoom: FAILURE — current map heading unavailable");
        return BT::NodeStatus::FAILURE;
      }
    }

    if (!(on_demand_ ? action_client_->action_server_is_ready() :
          action_client_->wait_for_action_server(std::chrono::seconds(20))))
    {
      BTLogger::log("NavigateToRoom: FAILURE — Nav2 server unavailable");
      return BT::NodeStatus::FAILURE;
    }

    std::ostringstream departure;
    departure << "NavigateToRoom: heading to ";
    append_goal(departure);
    append_map_pose(departure, "from", false);

    feedback_ = std::make_shared<GoalFeedback>();
    goal_handle_.reset();
    result_future_ = {};
    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_options.feedback_callback =
      [feedback = feedback_](GoalHandle::SharedPtr, std::shared_ptr<const NavigateToPose::Feedback> update) {
        std::lock_guard<std::mutex> lock(feedback->mutex);
        feedback->latest = std::move(update);
        feedback->received_at = std::chrono::steady_clock::now();
      };
    goal_future_ = action_client_->async_send_goal(goal_msg, send_goal_options);

    BTLogger::log(departure.str());
    running_since_ = std::chrono::steady_clock::now();
    last_logged_minute_ = std::chrono::minutes::zero();
    return BT::NodeStatus::RUNNING;
  }

  // subsequent ticks: poll goal acceptance (phase 1) then result (phase 2)
public:
  BT::NodeStatus onRunning() override
  {
    if (resolving_stop_)
    {
      const auto now = Clock::now();
      if (now < next_conversion_attempt_)
      {
        return BT::NodeStatus::RUNNING;
      }
      try
      {
        const auto goal = resolve_stop();
        set_goal_pose(goal.position.x, goal.position.y, goal.yaw_map_frame_deg);
        active_gps_ = goal.geographic_position;
      }
      catch (const ConversionUnavailable& error)
      {
        const auto retry_time = Clock::now();
        next_conversion_attempt_ = retry_time + std::chrono::seconds(1);
        config().blackboard->set("patrol_waiting_for_coordinate_conversion", true);
        if (retry_time >= next_conversion_warning_)
        {
          RCLCPP_WARN(node_->get_logger(), "%s is waiting for coordinate conversion: %s",
            label_.c_str(), error.what());
          BTLogger::log("NavigateToRoom: " + label_ + " is waiting for coordinate conversion: " +
            error.what(), false);
          next_conversion_warning_ = retry_time + std::chrono::seconds(5);
        }
        return BT::NodeStatus::RUNNING;
      }
      catch (const std::exception& error)
      {
        resolving_stop_ = false;
        config().blackboard->set("patrol_waiting_for_coordinate_conversion", false);
        BTLogger::log("NavigateToRoom: " + label_ + ": " + error.what());
        return BT::NodeStatus::FAILURE;
      }
      resolving_stop_ = false;
      config().blackboard->set("patrol_waiting_for_coordinate_conversion", false);
      preparing_ = true;
    }

    if (preparing_)
    {
      if (!preparation_.ready())
      {
        return BT::NodeStatus::RUNNING;
      }
      preparing_ = false;
      return start_motion();
    }

    // phase 1: wait for goal acceptance
    if (goal_future_.valid() &&
        goal_future_.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
    {
      goal_handle_ = goal_future_.get();
      goal_future_ = {};

      if (!goal_handle_)
      {
        BTLogger::log("NavigateToRoom: FAILURE — goal rejected");
        return BT::NodeStatus::FAILURE;
      }

      if (!on_demand_) ++navigation_->accepted_patrol_goals;
      // goal accepted — start polling for result
      result_future_ = action_client_->async_get_result(goal_handle_);
    }

    // phase 2: wait for navigation result
    if (result_future_.valid() &&
        result_future_.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
    {
      auto result = result_future_.get();
      result_future_ = {};
      goal_handle_.reset();

      if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
      {
        std::string stop_id;
        if (!on_demand_ && config().blackboard->get("patrol_active_stop_id", stop_id))
        {
          config().blackboard->set("patrol_last_arrived_stop_id", stop_id);
        }
        log_arrival();
        return BT::NodeStatus::SUCCESS;
      }
      BTLogger::log("NavigateToRoom: FAILURE — navigation failed");
      return BT::NodeStatus::FAILURE;
    }

    const auto elapsed = std::chrono::steady_clock::now() - running_since_;
    const auto elapsed_minutes = std::chrono::duration_cast<std::chrono::minutes>(elapsed);
    if (elapsed_minutes > last_logged_minute_)
    {
      const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(elapsed).count();
      std::ostringstream message;
      message << "Running: " << std::setfill('0')
              << std::setw(2) << seconds / 3600 << ':'
              << std::setw(2) << seconds / 60 % 60 << ':'
              << std::setw(2) << seconds % 60 << " | ";
      append_goal(message);
      append_map_pose(message, "current", false);
      append_progress(message);
      BTLogger::log(message.str(), false);
      last_logged_minute_ = elapsed_minutes;
    }
    return BT::NodeStatus::RUNNING;
  }

  // tree preempted us (e.g. object detected mid-drive) — cancel the Nav2 goal
  void onHalted() override
  {
    if (resolving_stop_)
    {
      resolving_stop_ = false;
      config().blackboard->set("patrol_waiting_for_coordinate_conversion", false);
    }
    preparation_.halt();
    navigation_->cancel(action_client_, goal_future_, goal_handle_, result_future_);
    if (rclcpp::ok())
    {
      BTLogger::log("NavigateToRoom: halted — canceling goal");
    }
  }

private:
  void log_arrival() const
  {
    std::ostringstream message;
    message << "NavigateToRoom: SUCCESS — arrived at ";
    append_goal(message);
    append_map_pose(message, "actual", true);
    BTLogger::log(message.str());
  }

  void append_goal(std::ostream& message) const
  {
    message << std::fixed << std::setprecision(3)
            << label_
            << " | goal map=(" << goal_x_ << ", " << goal_y_ << ") m";
    if (goal_yaw_)
    {
      message << ", yaw=" << *goal_yaw_ << " rad";
    }
    if (active_gps_)
    {
      message << std::setprecision(7) << " | recorded GPS=("
              << active_gps_->latitude << ", " << active_gps_->longitude << ") deg";
    }
  }

  void append_map_pose(std::ostream& message, const char* pose_label, bool arrival) const
  {
    try
    {
      const auto pose = transforms_->buffer.lookupTransform("map", "base_footprint", tf2::TimePointZero);
      const auto& position = pose.transform.translation;
      const auto& rotation = pose.transform.rotation;
      const double yaw = tf2::getYaw(tf2::Quaternion(rotation.x, rotation.y, rotation.z, rotation.w));
      const double distance = std::hypot(position.x - goal_x_, position.y - goal_y_);
      message << std::setprecision(3) << " | " << pose_label << " map=("
              << position.x << ", " << position.y << ") m"
              << std::setprecision(1) << ", yaw=" << yaw * 180.0 / std::acos(-1.0) << "°";
      if (arrival)
      {
        message << " | XY error=" << 100.0 * distance << " cm";
      }
      else
      {
        message << std::setprecision(2) << " | straight-line distance=" << distance << " m";
      }
    }
    catch (const tf2::TransformException&)
    {
      message << " | " << pose_label << " map pose unavailable";
    }
  }

  void append_progress(std::ostream& message) const
  {
    std::shared_ptr<const NavigateToPose::Feedback> latest;
    {
      std::lock_guard<std::mutex> lock(feedback_->mutex);
      if (std::chrono::steady_clock::now() - feedback_->received_at < std::chrono::seconds(10))
      {
        latest = feedback_->latest;
      }
    }
    if (!latest)
    {
      return;
    }
    if (std::isfinite(latest->distance_remaining) && latest->distance_remaining >= 0.0f)
    {
      message << std::setprecision(2) << " | Nav2 path remaining=" << latest->distance_remaining << " m";
    }
    const auto& eta = latest->estimated_time_remaining;
    const double eta_seconds = eta.sec + eta.nanosec * 1e-9;
    if (eta_seconds > 0.0)
    {
      message << " | ETA=" << std::setprecision(0) << eta_seconds << " s";
    }
    message << " | recoveries=" << latest->number_of_recoveries;
  }

  std::shared_ptr<ArrivalTransforms> transforms_;
  std::shared_ptr<GoalFeedback> feedback_;
  double goal_x_{0.0};
  double goal_y_{0.0};
  std::string label_;
  std::chrono::steady_clock::time_point running_since_;
  std::chrono::minutes last_logged_minute_{0};
  std::shared_ptr<PatrolNavigation> navigation_;
  MotionPreparation preparation_;
  bool preparing_{false};
  bool resolving_stop_{false};
  Clock::time_point next_conversion_attempt_;
  Clock::time_point next_conversion_warning_;
  bool on_demand_{false};
  std::optional<double> goal_yaw_;
  std::optional<geographic_msgs::msg::GeoPoint> active_gps_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<FromLL>::SharedPtr from_ll_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  std::shared_future<GoalHandle::SharedPtr> goal_future_;
  GoalHandle::SharedPtr goal_handle_;
  std::shared_future<GoalHandle::WrappedResult> result_future_;
};
