#pragma once

#include <algorithm>
#include <filesystem>
#include <iterator>
#include <optional>
#include <utility>

#include <behaviortree_cpp/bt_factory.h>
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
  PatrolCommands(const rclcpp::Node::SharedPtr& node, BT::Blackboard::Ptr board, PatrolRoute* route)
    : board_(std::move(board)), route_(route), navigation_(PatrolNavigation::get(board_))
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
      {"list_patrol_stops", "List the stop IDs in patrol route order."},
      {"restart_patrol_at_stop",
       "Interrupt the running patrol and redirect it. Success means Nav2 accepted."},
      {"pause_patrol", "Pause and wait for Patrol Commander to grant external motion control."},
      {"plan_nav_route", "Check whether Nav2 can plan a path from the current pose without moving."},
      {"set_nav_goal", "Navigate to a map pose while patrol is paused. Success means arrival."},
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

    list_ = node->create_service<Catalogue>("/patrol/list_tools",
      [this](const std::shared_ptr<Catalogue::Request>, std::shared_ptr<Catalogue::Response> response) {
        response->catalogue_yaml = catalogue_.yaml;
        response->diagnostic = catalogue_.diagnostic;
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
             goal->command != "set_nav_goal"))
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
    remove_task_file();
  }

  bool allow_tree_tick(bool battery_priority) const
  {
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
    if (paused_ && status.hold_reason.empty() && status.dock_stage.empty())
    {
      status.phase = navigating_ ? "navigating_on_demand" :
        running_ ? "running_on_demand_task" : "paused";
    }
  }

  void tick(BT::Tree& tree, bool battery_priority, bool charging_active,
            bool have_battery, const std::string& hold)
  {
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
        finish(request, hold.empty() ? "request canceled" : hold, false);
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
      if (!paused_)
      {
        saved_cursor_ = route_->cursor();
        tree.haltTree();
        paused_ = true;
        pause_context_.command = goal->command;
        pause_context_.started_at = rclcpp::Clock(RCL_SYSTEM_TIME).now();
        if (saved_cursor_ < route_->stops().size())
        {
          pause_context_.continue_stop_id = route_->stops()[saved_cursor_];
        }
        BTLogger::log("PatrolCommands: patrol paused for " + goal->command);
      }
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
      finish(request, error.what(), false);
    }
  }

private:
  void start_navigation(const std::shared_ptr<Handle>& request, const Action::Goal& goal,
                        bool have_battery, bool battery_priority)
  {
    const auto arguments = nlohmann::json::parse(goal.arguments_json);
    const auto read_number = [&arguments](const char* key) {
      const auto value = arguments.at(key).get<double>();
      if (!std::isfinite(value)) throw std::invalid_argument(std::string(key) + " must be finite");
      return value;
    };
    const auto x = read_number("x");
    const auto y = read_number("y");
    const auto yaw = arguments.contains("yaw_deg") ? std::optional{read_number("yaw_deg")} : std::nullopt;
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
    command_result_.outcome = canceled ? "canceled" : !success ? "aborted" :
      goal->command == "pause" ? "external_control_granted" :
      goal->command == "resume" ? "route_resumed" :
      goal->command == "set_nav_goal" ? "arrived" : "task_completed";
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
  turtlebot3_autonomous_patrol::msg::PatrolPauseContext pause_context_;
  turtlebot3_autonomous_patrol::msg::PatrolCommandResult command_result_;
  std::size_t saved_cursor_{0};
  std::shared_ptr<Handle> request_;
  std::optional<PatrolToolCatalogue::Invocation> invocation_;
  std::string task_path_, last_stage_, last_event_;
  rclcpp::Service<Catalogue>::SharedPtr list_;
  rclcpp_action::Server<Action>::SharedPtr server_;
};
