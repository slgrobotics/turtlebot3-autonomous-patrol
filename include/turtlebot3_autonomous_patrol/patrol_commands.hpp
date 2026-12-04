#pragma once

#include <algorithm>
#include <filesystem>
#include <iterator>
#include <optional>
#include <utility>

#include <behaviortree_cpp/bt_factory.h>
#include "turtlebot3_autonomous_patrol/charge_battery.hpp"
#include "turtlebot3_autonomous_patrol/action/patrol_command.hpp"
#include "turtlebot3_autonomous_patrol/patrol_route.hpp"
#include "turtlebot3_autonomous_patrol/navigate_to_room.hpp"
#include "turtlebot3_autonomous_patrol/patrol_tool_catalogue.hpp"
#include "turtlebot3_autonomous_patrol/run_patrol_task.hpp"
#include "turtlebot3_autonomous_patrol/srv/list_patrol_tools.hpp"

// The ROS callbacks queue requests. The commander thread owns the tree and runner.
class PatrolCommands
{
  using Action = turtlebot3_autonomous_patrol::action::PatrolCommand;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  using Catalogue = turtlebot3_autonomous_patrol::srv::ListPatrolTools;

public:
  PatrolCommands(const rclcpp::Node::SharedPtr& node, BT::Blackboard::Ptr board, PatrolRoute* route,
                 ChargeBattery* charger)
    : board_(std::move(board)), route_(route), charger_(charger), navigation_(PatrolNavigation::get(board_))
  {
    BT::NodeConfiguration config;
    config.blackboard = board_;
    navigator_ = std::make_unique<NavigateToRoom>("OnDemandNavigation", config);
    try
    {
      runner_ = std::make_unique<RunPatrolTask>("OnDemandPatrolTask", config);
      PatrolToolCatalogue loaded;
      loaded.load(node->get_parameter("patrol_tasks_file").as_string());
      catalogue_ = std::move(loaded);
    }
    catch (const std::exception& error)
    {
      catalogue_.diagnostic = error.what();
      RCLCPP_WARN(node->get_logger(), "Patrol tool catalogue unavailable: %s", error.what());
    }

    // Keep the built-in names and descriptions in sync with the MCP adapter.
    static constexpr std::pair<const char*, const char*> built_ins[] = {
      {"get_patrol_status", "Read the current patrol and battery status."},
      {"list_patrol_stops", "List patrol stops in route order with available waypoint details."},
      {"restart_patrol_at_stop",
       "Interrupt the running patrol and redirect it. Success means Nav2 accepted."},
      {"pause_patrol", "Pause and wait for Patrol Commander to grant external motion control."},
      {"plan_nav_route", "Check whether Nav2 can plan a path from the current pose without moving."},
      {"list_charging_docks", "List configured charging docks and their staging poses."},
      {"dock_and_charge", "Charge at a selected dock, then resume patrol or stay docked."},
      {"set_nav_goal", "Navigate to map XY or GPS coordinates while patrol is paused. Success means arrival."},
      {"resume_patrol",
       "Hand control back to Patrol Commander. Use at_stop to select a specific waypoint."},
    };
    const auto logger = node->get_logger();
    RCLCPP_INFO(logger, "MCP tools:");
    for (const auto& [name, description] : built_ins)
    {
      RCLCPP_INFO(logger, "    %s: %s", name, description);
    }
    for (const auto& [name, description] : catalogue_.tool_descriptions())
    {
      const auto reserved = std::any_of(std::begin(built_ins), std::end(built_ins),
        [&name](const auto& tool) { return name == tool.first; });
      if (!reserved)
      {
        RCLCPP_INFO(logger, "    %s: %s", name.c_str(), description.c_str());
      }
    }

    if (charger_)
    {
      dock_catalogue_ = nlohmann::json{
        {"docks", charger_->charging_docks()},
        {"default_target_percent", charger_->default_target_percent()}}.dump();
    }
    list_ = node->create_service<Catalogue>("/patrol/list_tools",
      [this](const std::shared_ptr<Catalogue::Request>, std::shared_ptr<Catalogue::Response> response) {
        response->catalogue_yaml = catalogue_.yaml;
        response->diagnostic = catalogue_.diagnostic;
        response->docks_json = dock_catalogue_;
        if (route_)
        {
          response->stop_ids = route_->stops();
        }
      });

    server_ = rclcpp_action::create_server<Action>(node, "/patrol/command",
      [this](const auto&, const auto goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (reserved_ || !route_ ||
            (goal->command != "pause" && goal->command != "resume" && goal->command != "run_task" &&
             goal->command != "set_nav_goal" && goal->command != "dock_and_charge"))
        {
          return rclcpp_action::GoalResponse::REJECT;
        }
        reserved_ = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const auto&) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](auto goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        request_ = std::move(goal);
      });
  }

  ~PatrolCommands()
  {
    if (running_)
    {
      runner_->onHalted();
    }
    if (navigating_) navigator_->onHalted();
    if (manual_charging_) charger_->cancel_manual();
    remove_task_file();
  }

  bool allow_tree_tick(bool battery_priority)
  {
    if (manual_charging_ || manual_handoff_ || (charger_ && charger_->manually_docked()) || dock_cleanup_pending_)
    {
      return false;
    }
    return !paused_ || (!external_ && !running_ && !navigating_ && battery_priority);
  }

  void describe(turtlebot3_autonomous_patrol::msg::PatrolStatus& status)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status.route_paused = paused_;
    status.pause_context = pause_context_;
    (void)board_->get("patrol_last_command", status.last_command);
    status.motion_owner = external_ ? "external" : "patrol_commander";
    if (request_)
    {
      status.pending_command = request_->get_goal()->command;
    }
    if (manual_charging_)
    {
      charger_->describe(status);
    }
    else if (charger_ && charger_->manually_docked())
    {
      status.phase = status.dock_stage = "staying_docked";
      status.dock_id = manual_dock_id_;
    }
    else if (dock_cleanup_pending_)
    {
      status.phase = status.dock_stage = "canceling_dock_operation";
    }
    else if (paused_ && status.hold_reason.empty() && status.dock_stage.empty())
    {
      status.phase = navigating_ ? "navigating_on_demand" :
        running_ ? "running_on_demand_task" : "paused";
    }
  }

  void tick(BT::Tree& tree, bool battery_priority, bool charging_active,
            bool have_battery, const std::string& hold)
  {
    if (charger_ && dock_cleanup_pending_)
    {
      dock_cleanup_pending_ = charger_->manual_cleanup_pending();
    }
    std::shared_ptr<Handle> request;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      request = request_;
    }
    if (!request)
    {
      return;
    }

    try
    {
      const auto goal = request->get_goal();
      if (request->is_canceling() || !hold.empty())
      {
        if (running_)
        {
          runner_->onHalted();
        }
        if (navigating_) navigator_->onHalted();
        stop_manual_docking();
        finish(request, hold.empty() ? "request canceled" : hold, false);
        return;
      }
      if (dock_cleanup_pending_)
      {
        feedback(request, "waiting for canceled dock operation to end");
        return;
      }
      if (manual_charging_)
      {
        tick_manual_docking(request, *goal);
        return;
      }
      if (charger_ && charger_->manually_docked())
      {
        if (goal->command != "resume")
        {
          finish(request, "resume patrol to undock before issuing another command", false);
          return;
        }
        if (!valid_resume(*goal))
        {
          finish(request, "unknown resume mode or stop ID", false);
          return;
        }
        charger_->start_manual_undock();
        manual_charging_ = true;
        manual_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(100);
        feedback(request, "preparing to undock");
        return;
      }
      if (goal->command == "dock_and_charge")
      {
        start_manual_docking(tree, request, *goal, charging_active, have_battery);
        return;
      }
      if (navigating_)
      {
        if (battery_priority)
        {
          navigator_->onHalted();
          finish(request, "navigation interrupted by low battery", false);
          return;
        }
        report_navigation(request, navigator_->onRunning());
        return;
      }
      if (goal->command == "set_nav_goal")
      {
        start_navigation(request, *goal, have_battery, battery_priority);
        return;
      }
      if (running_ && battery_priority)
      {
        runner_->onHalted();
        finish(request, "task interrupted by low battery", false);
        return;
      }
      if (running_)
      {
        const auto status = runner_->onRunning();
        feedback(request, "running on-demand task");
        if (status != BT::NodeStatus::RUNNING)
        {
          finish(request, status == BT::NodeStatus::SUCCESS ? "task completed" : "task failed",
                 status == BT::NodeStatus::SUCCESS);
        }
        return;
      }
      if (goal->command == "resume")
      {
        resume(request, *goal);
        return;
      }
      if (goal->command == "run_task" && !invocation_)
      {
        invocation_ = catalogue_.invocation(goal->tool, goal->arguments_json);
      }
      if (!route_->begin_handoff())
      {
        feedback(request, "waiting for an existing restart");
        return;
      }
      if (charging_active || (battery_priority && !external_))
      {
        // Prevent a waypoint launch on the undock tick while another command is waiting.
        feedback(request, "waiting for battery cycle to finish");
        return;
      }
      pause_route(tree, goal->command);
      const auto nav_stop = navigation_->stop_state();
      if (nav_stop == PatrolNavigation::StopState::Unconfirmed)
      {
        finish(request, "previous motion stop could not be confirmed", false);
        return;
      }
      if (nav_stop == PatrolNavigation::StopState::Waiting)
      {
        feedback(request, "waiting for previous Nav2 goal to end");
        return;
      }
      if (goal->command == "pause")
      {
        external_ = true;
        finish(request, "external control granted", true);
        return;
      }
      if (external_ && !goal->external_motion_finished)
      {
        finish(request, "confirm that external motion has finished before running a task", false);
        return;
      }
      if (invocation_->controls_motion && (!have_battery || battery_priority))
      {
        finish(request, "battery gate requires the route to resume before running a motion task", false);
        return;
      }
      external_ = false;
      write_task_file(invocation_->task_yaml);
      const auto state = runner_->start_invocation(task_path_, invocation_->name, invocation_->executable);
      if (state == BT::NodeStatus::RUNNING)
      {
        running_ = true;
        feedback(request, "running on-demand task");
      }
      else
      {
        finish(request, "could not start task", false);
      }
    }
    catch (const std::exception& error)
    {
      if (running_)
      {
        runner_->onHalted();
      }
      if (navigating_) navigator_->onHalted();
      stop_manual_docking();
      finish(request, error.what(), false);
    }
  }

private:
  void pause_route(BT::Tree& tree, const std::string& command)
  {
    if (paused_) return;
    saved_cursor_ = route_->cursor();
    tree.haltTree();
    paused_ = true;
    pause_context_.command = command;
    pause_context_.started_at = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    if (saved_cursor_ < route_->stops().size())
    {
      pause_context_.continue_stop_id = route_->stops()[saved_cursor_];
    }
    BTLogger::log("PatrolCommands: patrol paused for " + command);
  }

  bool valid_resume(const Action::Goal& goal) const
  {
    if (goal.resume_mode == "continue" || goal.resume_mode == "commander_choice") return true;
    const auto& stops = route_->stops();
    return goal.resume_mode == "at_stop" &&
      std::find(stops.begin(), stops.end(), goal.stop_id) != stops.end();
  }

  void start_manual_docking(BT::Tree& tree, const std::shared_ptr<Handle>& request,
                            const Action::Goal& goal, bool charging_active, bool have_battery)
  {
    const auto args = nlohmann::json::parse(goal.arguments_json);
    const auto id = args.at("dock_id").get<std::string>();
    command_result_.dock_id = id;
    if (!charger_ || !charger_->has_dock(id))
    {
      finish(request, "unknown or unavailable dock: " + id, false);
      return;
    }
    const double target = args.value("target_percent", static_cast<double>(charger_->default_target_percent()));
    const double timeout = args.value("timeout_s", 1800.0);
    const auto after = args.value("after_charge", std::string("resume_patrol"));
    if (!std::isfinite(target) || target <= 0 || target > 100 ||
        !std::isfinite(timeout) || timeout < 1 || timeout > 14400 ||
        (after != "resume_patrol" && after != "stay_docked"))
    {
      finish(request, "invalid charge target, timeout, or after_charge", false);
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (manual_deadline_ == std::chrono::steady_clock::time_point{})
    {
      manual_deadline_ = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout));
    }
    if (now >= manual_deadline_)
    {
      finish(request, "charge operation timed out waiting for handoff", false);
      return;
    }
    if (external_ && !goal.external_motion_finished)
    {
      finish(request, "confirm external motion has finished before docking", false);
      return;
    }
    if (!have_battery)
    {
      finish(request, "battery reading unavailable", false);
      return;
    }
    if (charging_active || !route_->begin_handoff())
    {
      feedback(request, "waiting for existing patrol motion handoff");
      return;
    }
    pause_route(tree, goal.command);
    manual_handoff_ = true;
    if (navigation_->stop_state() != PatrolNavigation::StopState::Ready)
    {
      feedback(request, "waiting for previous Nav2 goal to end");
      return;
    }
    external_ = false;
    manual_dock_id_ = id;
    manual_stay_ = after == "stay_docked";
    manual_charging_ = true;
    (void)charger_->start_manual(id, target, manual_stay_);
    feedback(request, "starting selected dock");
  }

  void stop_manual_docking()
  {
    if (!manual_charging_) return;
    charger_->cancel_manual();
    dock_cleanup_pending_ = charger_->manual_cleanup_pending();
    manual_charging_ = false;
  }

  void tick_manual_docking(const std::shared_ptr<Handle>& request, const Action::Goal& goal)
  {
    if (std::chrono::steady_clock::now() >= manual_deadline_)
    {
      stop_manual_docking();
      finish(request, "charge operation timed out", false);
      return;
    }
    const auto state = charger_->onRunning();
    if (state == BT::NodeStatus::RUNNING)
    {
      turtlebot3_autonomous_patrol::msg::PatrolStatus status;
      charger_->describe(status);
      feedback(request, status.dock_id + " | " + status.dock_stage +
                         " | retries=" + std::to_string(status.dock_retry_count));
      return;
    }
    manual_charging_ = false;
    if (state != BT::NodeStatus::SUCCESS)
    {
      dock_cleanup_pending_ = charger_->manual_cleanup_pending();
      finish(request, charger_->failure_reason(), false);
      return;
    }
    if (goal.command == "resume")
    {
      resume(request, goal);
      return;
    }
    command_result_.outcome = manual_stay_ ? "staying_docked" : "charged_and_resumed";
    if (!manual_stay_)
    {
      route_->resume_at("continue", "", saved_cursor_);
      paused_ = false;
      pause_context_ = turtlebot3_autonomous_patrol::msg::PatrolPauseContext{};
    }
    finish(request, manual_stay_ ? "charge target reached; staying docked" :
                                  "charge target reached; patrol resumed", true);
  }

  void start_navigation(const std::shared_ptr<Handle>& request, const Action::Goal& goal,
                        bool have_battery, bool battery_priority)
  {
    const auto arguments = nlohmann::json::parse(goal.arguments_json);
    const auto read_number = [&arguments](const char* key) {
      const auto value = arguments.at(key).get<double>();
      if (!std::isfinite(value)) throw std::invalid_argument(std::string(key) + " must be finite");
      return value;
    };
    const auto x = read_number("x_map_frame_m");
    const auto y = read_number("y_map_frame_m");
    const auto yaw = arguments.contains("yaw_map_frame_deg") ?
      std::optional{read_number("yaw_map_frame_deg")} : std::nullopt;
    command_result_.has_target_pose = true;
    command_result_.target_x = x;
    command_result_.target_y = y;
    command_result_.has_target_yaw = yaw.has_value();
    command_result_.target_yaw_deg = yaw.value_or(0.0);
    if (!paused_ || (external_ && !goal.external_motion_finished))
    {
      finish(request, "pause patrol and confirm external motion has finished", false);
      return;
    }
    if (!have_battery || battery_priority)
    {
      finish(request, "battery gate prevents on-demand navigation", false);
      return;
    }
    if (navigation_->stop_state() != PatrolNavigation::StopState::Ready)
    {
      finish(request, "previous Nav2 goal has not ended", false);
      return;
    }
    external_ = false;
    navigating_ = true;
    report_navigation(request, navigator_->start_on_demand(x, y, yaw));
  }

  void report_navigation(const std::shared_ptr<Handle>& request, BT::NodeStatus status)
  {
    if (status == BT::NodeStatus::RUNNING)
    {
      feedback(request, navigator_->on_demand_progress());
      return;
    }
    const auto arrived = status == BT::NodeStatus::SUCCESS;
    finish(request, arrived ? "arrived at navigation goal" : "navigation failed", arrived);
  }

  void resume(const std::shared_ptr<Handle>& request, const Action::Goal& goal)
  {
    if (!paused_)
    {
      finish(request, "patrol is already running; use the restart action to redirect it", false);
      return;
    }
    if (external_ && !goal.external_motion_finished)
    {
      finish(request, "confirm that external motion has finished before resuming", false);
      return;
    }
    if (navigation_->stop_state() != PatrolNavigation::StopState::Ready)
    {
      finish(request, "previous Nav2 goal has not ended", false);
      return;
    }
    if (!route_->resume_at(goal.resume_mode, goal.stop_id, saved_cursor_))
    {
      finish(request, "unknown resume mode or stop ID", false);
      return;
    }
    paused_ = external_ = false;
    pause_context_ = turtlebot3_autonomous_patrol::msg::PatrolPauseContext{};
    finish(request, "route released to Patrol Commander", true);
  }

  void feedback(const std::shared_ptr<Handle>& request, const std::string& stage)
  {
    const auto event = running_ ? runner_->latest_event() : std::string{};
    if (request->is_executing() && (stage != last_stage_ || event != last_event_))
    {
      auto update = std::make_shared<Action::Feedback>();
      update->stage = stage;
      update->task_event_json = event;
      request->publish_feedback(update);
      last_stage_ = stage;
      last_event_ = event;
    }
  }

  void finish(const std::shared_ptr<Handle>& request, const std::string& message, bool success)
  {
    auto result = std::make_shared<Action::Result>();
    result->message = message;
    if (running_)
    {
      result->task_event_json = runner_->latest_event();
    }
    running_ = false;
    navigating_ = false;
    manual_handoff_ = false;
    manual_deadline_ = {};
    invocation_.reset();
    remove_task_file();
    board_->set("patrol_handoff", paused_);
    BTLogger::log("PatrolCommands: " + message);
    std::lock_guard<std::mutex> lock(mutex_);
    const auto goal = request->get_goal();
    const bool canceled = request->is_canceling();
    command_result_.command = goal->command;
    command_result_.tool = goal->tool;
    command_result_.stop_id = goal->stop_id;
    command_result_.resume_mode = goal->resume_mode;
    command_result_.message = message;
    command_result_.finished_at = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    if (canceled || command_result_.outcome.empty())
    {
      command_result_.outcome = canceled ? "canceled" : !success ? "aborted" :
      goal->command == "pause" ? "external_control_granted" :
      goal->command == "resume" ? "route_resumed" :
      goal->command == "set_nav_goal" ? "arrived" : "task_completed";
    }
    board_->set("patrol_last_command", command_result_);
    command_result_ = turtlebot3_autonomous_patrol::msg::PatrolCommandResult{};
    if (canceled) request->canceled(result);
    else if (success) request->succeed(result);
    else request->abort(result);
    request_.reset();
    reserved_ = false;
    last_stage_.clear();
    last_event_.clear();
  }

  void write_task_file(const std::string& yaml)
  {
    auto path = (std::filesystem::temp_directory_path() / "patrol-task-XXXXXX").string();
    const int fd = ::mkstemp(path.data());
    if (fd < 0)
    {
      throw std::runtime_error("cannot create temporary patrol task");
    }
    task_path_ = path;
    const auto out = ::fdopen(fd, "w");
    if (!out)
    {
      ::close(fd);
      throw std::runtime_error("cannot open temporary patrol task");
    }
    const auto bytes = ::fwrite(yaml.data(), 1, yaml.size(), out);
    if (::fclose(out) != 0 || bytes != yaml.size())
    {
      throw std::runtime_error("cannot write temporary patrol task");
    }
  }

  void remove_task_file()
  {
    if (!task_path_.empty())
    {
      std::error_code error;
      std::filesystem::remove(task_path_, error);
      task_path_.clear();
    }
  }

  BT::Blackboard::Ptr board_;
  PatrolRoute* route_;
  ChargeBattery* charger_;
  std::shared_ptr<PatrolNavigation> navigation_;
  PatrolToolCatalogue catalogue_;
  std::unique_ptr<RunPatrolTask> runner_;
  std::unique_ptr<NavigateToRoom> navigator_;
  std::mutex mutex_;
  bool reserved_{false};
  bool paused_{false};
  bool external_{false};
  bool running_{false};
  bool navigating_{false};
  bool manual_charging_{false};
  bool manual_handoff_{false};
  bool manual_stay_{false};
  bool dock_cleanup_pending_{false};
  std::chrono::steady_clock::time_point manual_deadline_;
  std::string dock_catalogue_{"{}"}, manual_dock_id_;
  turtlebot3_autonomous_patrol::msg::PatrolPauseContext pause_context_;
  turtlebot3_autonomous_patrol::msg::PatrolCommandResult command_result_;
  std::size_t saved_cursor_{0};
  std::shared_ptr<Handle> request_;
  std::optional<PatrolToolCatalogue::Invocation> invocation_;
  std::string task_path_, last_stage_, last_event_;
  rclcpp::Service<Catalogue>::SharedPtr list_;
  rclcpp_action::Server<Action>::SharedPtr server_;
};
