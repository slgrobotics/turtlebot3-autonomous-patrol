// patrol_commander.cpp — mission-level behavior tree executor
//
// this is the core architectural decision of the project:
// Nav2's bt_navigator runs a per-goal point-navigation tree.
// a patrol mission (loop rooms, check battery, detect objects) is NOT
// a "navigate to one pose" behavior — it's a mission-level loop.
//
// so we run our own process that:
//   1. creates a BT::BehaviorTreeFactory and registers all custom nodes
//   2. puts the ROS2 node on the blackboard so BT nodes can access ROS2
//   3. loads patrol_bt.xml
//   4. ticks the tree at 10 Hz
//
// Nav2 becomes a navigation SERVICE our tree calls (via /navigate_to_pose),
// not the HOST of our tree. bt_navigator still runs — it provides the action
// server using Nav2's default point-nav tree internally.
//
// the MultiThreadedExecutor spins the node in a background thread so action
// clients and subscribers stay responsive while wait_for_action_server blocks

#include <rclcpp/rclcpp.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <mutex>
#include <unordered_map>
#include <thread>

#include "turtlebot3_autonomous_patrol/check_battery.hpp"
#include "turtlebot3_autonomous_patrol/detect_object.hpp"
#include "turtlebot3_autonomous_patrol/approach_object.hpp"
#include "turtlebot3_autonomous_patrol/navigate_to_room.hpp"
#include "turtlebot3_autonomous_patrol/recovery_rotate.hpp"
#include "turtlebot3_autonomous_patrol/wait_and_retry.hpp"
#include "turtlebot3_autonomous_patrol/charge_battery.hpp"
#include "turtlebot3_autonomous_patrol/run_patrol_task.hpp"
#include "turtlebot3_autonomous_patrol/patrol_route.hpp"
#include "turtlebot3_autonomous_patrol/patrol_commands.hpp"
#include "turtlebot3_autonomous_patrol/srv/list_patrol_stops.hpp"

namespace
{
using Status = turtlebot3_autonomous_patrol::msg::PatrolStatus;

using Marker = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;

using Json = nlohmann::json;
using ListStops = turtlebot3_autonomous_patrol::srv::ListPatrolStops;

Json stop_details(const NavigateToRoom& stop)
{
  const auto coordinate = [&stop](const char* port) -> Json {
    const auto value = stop.saved_coordinate(port);
    return value ? Json(*value) : Json(nullptr);
  };
  const auto label = stop.stop_label();
  return {
    {"label", label.empty() ? Json(nullptr) : Json(label)},
    {"saved_xy", {{"x_map_frame_m", coordinate("x_map_frame_m")}, {"y_map_frame_m", coordinate("y_map_frame_m")}}},
    {"latitude", coordinate("latitude")},
    {"longitude", coordinate("longitude")},
    {"yaw_map_frame_deg", coordinate("yaw_map_frame_deg")},
    {"yaw_true_north_deg", coordinate("yaw_true_north_deg")},
    {"goal_xy", nullptr},
    {"diagnostic", "Waiting for first waypoint refresh"},
  };
}

void append_stop_markers(
  MarkerArray& array, NavigateToRoom& stop, std::size_t index, std::string& last_error,
  const rclcpp::Logger& logger, Json& details)
{
  const std::string number = "Stop " + std::to_string(index + 1);
  const auto label = stop.stop_label();
  Marker marker;
  marker.header.frame_id = "map";
  marker.ns = "patrol_stops";
  marker.id = static_cast<int>(2 * index);
  marker.pose.orientation.w = 1.0;
  marker.type = Marker::SPHERE;
  marker.scale.x = marker.scale.y = marker.scale.z = 0.25;
  marker.color.r = 1.0;
  marker.color.g = 0.65;
  marker.color.a = 1.0;
  details = stop_details(stop);
  try
  {
    const auto goal = stop.resolve_stop();
    marker.pose.position = goal.position;
    details["yaw_map_frame_deg"] = goal.yaw_map_frame_deg ? Json(*goal.yaw_map_frame_deg) : Json(nullptr);
    details["yaw_true_north_deg"] = goal.yaw_true_north_deg ? Json(*goal.yaw_true_north_deg) : Json(nullptr);
    details["goal_xy"] = {{"x_map_frame_m", marker.pose.position.x}, {"y_map_frame_m", marker.pose.position.y}};
    details["diagnostic"] = "";
    marker.pose.position.z = 0.12;
    last_error.clear();
  }
  catch (const std::exception& error)
  {
    if (last_error != error.what())
    {
      last_error = error.what();
      RCLCPP_WARN(logger, "Cannot mark %s: %s", label.empty() ? number.c_str() : label.c_str(),
        last_error.c_str());
    }
    details["diagnostic"] = error.what();
    marker.action = Marker::DELETE;
  }
  array.markers.push_back(marker);
  ++marker.id;
  marker.type = Marker::TEXT_VIEW_FACING;
  marker.pose.position.z = 0.5;
  marker.scale.z = 0.35;
  marker.text = label.empty() || label == "patrol stop" ? number : label;
  array.markers.push_back(std::move(marker));
}

Status patrol_status(BT::Tree& tree, const BT::Blackboard::Ptr& board,
                     bool have_battery, const std::string& hold_reason)
{
  Status status;
  status.phase = "idle";
  tree.applyVisitor([&](BT::TreeNode* node) {
    if (auto* battery = dynamic_cast<CheckBattery*>(node))
    {
      battery->describe(status);
    }
    else if (auto* route = dynamic_cast<PatrolRoute*>(node))
    {
      route->describe(status);
    }
    else if (node->status() == BT::NodeStatus::RUNNING)
    {
      if (auto* charge = dynamic_cast<ChargeBattery*>(node))
      {
        charge->describe(status);
      }
      else if (dynamic_cast<NavigateToRoom*>(node) || dynamic_cast<ApproachObject*>(node))
      {
        status.phase = "navigating";
      }
      else if (dynamic_cast<RecoveryRotate*>(node) || dynamic_cast<WaitAndRetry*>(node))
      {
        status.phase = "recovering";
      }
    }
  });
  RunPatrolTask* task = nullptr;
  if (board->get("patrol_active_task", task))
  {
    task->describe(status);
  }
  bool preparing = false;
  (void)board->get("patrol_preparation_running", preparing);
  (void)board->get("patrol_last_arrived_stop_id", status.last_arrived_stop_id);
  if (!hold_reason.empty())
  {
    status.phase = "held";
    status.hold_reason = hold_reason;
  }
  else if (!have_battery)
  {
    status.phase = "waiting_for_battery";
  }
  else if (preparing)
  {
    status.phase = "preparing_for_motion";
  }
  else if (!status.task_name.empty())
  {
    status.phase = "running_stop_task";
  }
  return status;
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("patrol_commander");

  // spin the node in a background thread so action clients and subscribers
  // can process messages while the tree ticks on the main thread
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  // register all custom BT nodes with the factory
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<CheckBattery>("CheckBattery");
  factory.registerNodeType<DetectObject>("DetectObject");
  factory.registerNodeType<ApproachObject>("ApproachObject");
  factory.registerNodeType<NavigateToRoom>("NavigateToRoom");
  factory.registerNodeType<RecoveryRotate>("RecoveryRotate");
  factory.registerNodeType<WaitAndRetry>("WaitAndRetry");
  factory.registerNodeType<ChargeBattery>("ChargeBattery");
  factory.registerNodeType<RunPatrolTask>("RunPatrolTask");
  factory.registerNodeType<PatrolRoute>("PatrolRoute");

  // put the ROS2 node on the blackboard — every BT node reads it with:
  // config.blackboard->get<rclcpp::Node::SharedPtr>("node")
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);

  rcl_interfaces::msg::ParameterDescriptor mode_descriptor;
  mode_descriptor.description = "Patrol coordinate mode: gps for latitude and longitude, xy for map positions";
  mode_descriptor.read_only = true;
  const auto coordinate_mode = node->declare_parameter<std::string>("coordinate_mode", "xy", mode_descriptor);
  if (coordinate_mode != "gps" && coordinate_mode != "xy")
  {
    RCLCPP_FATAL(node->get_logger(), "coordinate_mode must be 'gps' or 'xy', got '%s'",
      coordinate_mode.c_str());
    return 1;
  }

  // load the patrol tree from XML
  std::string xml_path =
    node->declare_parameter<std::string>("bt_xml_path", "");
  if (xml_path.empty())
  {
    RCLCPP_FATAL(node->get_logger(), "No bt_xml_path parameter set");
    return 1;
  }

  BT::Tree tree;
  try
  {
    tree = factory.createTreeFromFile(xml_path, blackboard);
  }
  catch (const std::exception& error)
  {
    RCLCPP_FATAL(node->get_logger(), "Could not load patrol tree: %s", error.what());
    return 1;
  }
  RCLCPP_INFO(node->get_logger(), "Patrol tree loaded from %s", xml_path.c_str());
  BTLogger::log("======== Started Patrol Commander. Patrol tree loaded from " + xml_path);

  // Tick the tree at 10 Hz once the startup prerequisites are satisfied.
  // try/catch prevents one bad node from crashing the whole commander
  std::vector<PatrolRoute*> routes;
  std::vector<NavigateToRoom*> patrol_stops;
  std::vector<CheckBattery*> battery_checks;
  std::vector<ChargeBattery*> chargers;
  tree.applyVisitor([&](BT::TreeNode* bt_node) {
    if (auto* route = dynamic_cast<PatrolRoute*>(bt_node))
    {
      routes.push_back(route);
    }
    if (auto* stop = dynamic_cast<NavigateToRoom*>(bt_node))
    {
      patrol_stops.push_back(stop);
    }
    if (auto* battery = dynamic_cast<CheckBattery*>(bt_node))
    {
      battery_checks.push_back(battery);
    }
    if (auto* charger = dynamic_cast<ChargeBattery*>(bt_node))
    {
      chargers.push_back(charger);
    }
  });
  // Avoid starting a stow for patrol before the first reading can select docking.
  const bool wait_for_battery = node->has_parameter("require_nav2_preparation") &&
    node->get_parameter("require_nav2_preparation").as_bool();
  const auto navigation = PatrolNavigation::get(blackboard);
  const auto status_pub = node->create_publisher<Status>(
    "/patrol/status", rclcpp::QoS(1).reliable().transient_local());
  const auto stop_markers_pub = node->create_publisher<MarkerArray>(
    "/patrol/stop_markers", rclcpp::QoS(1).reliable().transient_local());
  PatrolCommands commands(node, blackboard, routes.size() == 1 ? routes.front() : nullptr,
                          chargers.size() == 1 ? chargers.front() : nullptr);
  std::unordered_map<NavigateToRoom*, Json> waypoint_details;
  for (auto* stop : patrol_stops)
  {
    waypoint_details.emplace(stop, stop_details(*stop));
  }
  const auto* route = routes.size() == 1 ? routes.front() : nullptr;
  std::vector<std::vector<NavigateToRoom*>> route_waypoints;
  if (route && route->childrenCount() == route->stops().size())
  {
    for (auto* child : route->children())
    {
      auto& waypoints = route_waypoints.emplace_back();
      BT::applyRecursiveVisitor(child, [&waypoints](BT::TreeNode* entry) {
        if (auto* stop = dynamic_cast<NavigateToRoom*>(entry))
        {
          waypoints.push_back(stop);
        }
      });
    }
  }
  std::mutex stop_snapshot_mutex;
  std::string stop_snapshot;
  const auto refresh_stop_snapshot = [&]() {
    Json details = Json::array();
    std::string diagnostic;
    std::vector<std::string> stop_ids;
    if (route)
    {
      stop_ids = route->stops();
      for (std::size_t i = 0; i < route_waypoints.size(); ++i)
      {
        if (route_waypoints[i].empty())
        {
          details.push_back({{"stop_id", stop_ids[i]}, {"diagnostic", "No navigation waypoint"}});
        }
        for (auto* stop : route_waypoints[i])
        {
          auto waypoint = waypoint_details.at(stop);
          waypoint["stop_id"] = stop_ids[i];
          details.push_back(std::move(waypoint));
        }
      }
      if (route_waypoints.size() != stop_ids.size())
      {
        diagnostic = "PatrolRoute requires one child per stop ID";
      }
    }
    else
    {
      diagnostic = "Expected one named PatrolRoute";
    }
    auto snapshot = Json{
      {"stop_ids", stop_ids}, {"stops", std::move(details)}, {"diagnostic", diagnostic},
      {"frame_id", "map"}, {"coordinate_mode", coordinate_mode}
    }.dump();
    std::lock_guard<std::mutex> lock(stop_snapshot_mutex);
    stop_snapshot = std::move(snapshot);
  };
  refresh_stop_snapshot();
  const auto list_stops_service = node->create_service<ListStops>("/patrol/list_stops",
    [&](const std::shared_ptr<ListStops::Request>, std::shared_ptr<ListStops::Response> response) {
      std::lock_guard<std::mutex> lock(stop_snapshot_mutex);
      response->stops_json = stop_snapshot;
    });
  std::thread spin_thread([&executor]() { executor.spin(); });
  using Clock = std::chrono::steady_clock;
  auto next_status = Clock::now();
  Status last_status;
  auto next_marker_refresh = Clock::now();
  MarkerArray stop_markers;
  std::vector<std::string> marker_errors(patrol_stops.size());
  std::size_t next_marker_stop = 0;
  rclcpp::Rate rate(10);
  while (rclcpp::ok())
  {
    try
    {
      const auto nav_stop = navigation->stop_state();
      bool preparation_failed = false;
      (void)blackboard->get("patrol_preparation_failed", preparation_failed);
      const std::string motion_hold = preparation_failed ? "previous navigation stop was not confirmed" : "";
      for (auto* route : routes)
      {
        route->poll_request(motion_hold);
      }
      const bool have_battery = !wait_for_battery ||
        std::all_of(battery_checks.begin(), battery_checks.end(),
          [](CheckBattery* check) { return check->has_reading(); });
      Status battery;
      for (auto* check : battery_checks)
      {
        check->describe(battery);
      }
      Status charging;
      for (const auto* charger : chargers)
      {
        if (charger->status() == BT::NodeStatus::RUNNING)
        {
          charger->describe(charging);
        }
      }
      const std::string nav_hold = nav_stop == PatrolNavigation::StopState::Unconfirmed ?
        "previous navigation stop was not confirmed" : "";
      const auto& hold = !motion_hold.empty() ? motion_hold :
                         !nav_hold.empty() ? nav_hold : charging.hold_reason;
      const bool charging_active = !charging.phase.empty();
      const bool battery_priority = battery.charge_required || charging_active;
      commands.tick(tree, battery_priority, charging_active, have_battery, hold);
      if (motion_hold.empty() && have_battery && commands.allow_tree_tick(battery_priority))
      {
        tree.tickOnce();
      }
      else if (!have_battery)
      {
        BTLogger::log("CheckBattery: waiting for a valid battery reading before arm preparation");
      }
      auto status = patrol_status(tree, blackboard, have_battery,
        motion_hold.empty() ? nav_hold : motion_hold);
      commands.describe(status);
      auto state = status;
      state.battery_sample_age_s = 0.0;
      state.task_elapsed_s = 0.0;
      const auto now = Clock::now();
      if (now >= next_status || state != last_status)
      {
        status.stamp = node->now();
        status_pub->publish(status);
        next_status = now + std::chrono::seconds(1);
        last_status = std::move(state);
      }
    }
    catch (const BT::BehaviorTreeException& e)
    {
      RCLCPP_ERROR(node->get_logger(), "BT tick error: %s", e.what());
    }
    if (!patrol_stops.empty() && Clock::now() >= next_marker_refresh)
    {
      auto* stop = patrol_stops[next_marker_stop];
      append_stop_markers(stop_markers, *stop, next_marker_stop,
        marker_errors[next_marker_stop], node->get_logger(), waypoint_details.at(stop));
      if (++next_marker_stop == patrol_stops.size())
      {
        refresh_stop_snapshot();
        stop_markers_pub->publish(stop_markers);
        stop_markers.markers.clear();
        next_marker_stop = 0;
        next_marker_refresh = Clock::now() + std::chrono::seconds(5);
      }
    }
    rate.sleep();
  }

  tree.haltTree();
  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return 0;
}
