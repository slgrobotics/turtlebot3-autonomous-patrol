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
#include <algorithm>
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

namespace
{
using Status = turtlebot3_autonomous_patrol::msg::PatrolStatus;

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
  std::vector<CheckBattery*> battery_checks;
  std::vector<ChargeBattery*> chargers;
  tree.applyVisitor([&](BT::TreeNode* bt_node) {
    if (auto* route = dynamic_cast<PatrolRoute*>(bt_node))
    {
      routes.push_back(route);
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
  PatrolCommands commands(node, blackboard, routes.size() == 1 ? routes.front() : nullptr);
  std::thread spin_thread([&executor]() { executor.spin(); });
  using Clock = std::chrono::steady_clock;
  auto next_status = Clock::now();
  Status last_status;
  rclcpp::Rate rate(10);
  while (rclcpp::ok())
  {
    try
    {
      const auto nav_stop = navigation->stop_state();
      bool stop_unconfirmed = false;
      (void)blackboard->get("patrol_task_stop_unconfirmed", stop_unconfirmed);
      bool preparation_failed = false;
      (void)blackboard->get("patrol_preparation_failed", preparation_failed);
      const std::string motion_hold = stop_unconfirmed ? "stop-task motion stop was not confirmed" :
        preparation_failed ? "preparation task failed" : "";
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
    rate.sleep();
  }

  tree.haltTree();
  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return 0;
}
