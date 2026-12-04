#pragma once

#include <algorithm>
#include <mutex>
#include <sstream>

#include <behaviortree_cpp/control_node.h>
#include "turtlebot3_autonomous_patrol/msg/patrol_status.hpp"
#include "turtlebot3_autonomous_patrol/action/restart_patrol.hpp"
#include "turtlebot3_autonomous_patrol/bt_logger.hpp"
#include "turtlebot3_autonomous_patrol/patrol_navigation.hpp"

class PatrolRoute : public BT::ControlNode
{
  using Action = turtlebot3_autonomous_patrol::action::RestartPatrol;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  using Clock = std::chrono::steady_clock;

public:
  PatrolRoute(const std::string& name, const BT::NodeConfiguration& config)
    : BT::ControlNode(name, config), navigation_(PatrolNavigation::get(config.blackboard))
  {
    const auto stops = getInput<std::string>("stops");
    if (!stops)
    {
      throw BT::RuntimeError("PatrolRoute requires a space-separated stops list");
    }
    std::istringstream input(stops.value());
    for (std::string stop; input >> stop;)
    {
      if (std::find(stops_.begin(), stops_.end(), stop) != stops_.end())
      {
        throw BT::RuntimeError("Duplicate patrol stop ID: ", stop);
      }
      stops_.push_back(std::move(stop));
    }
    const auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    server_ = rclcpp_action::create_server<Action>(
      node, "/patrol/restart_at_stop",
      [this](const auto&, auto goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        bool handoff = false;
        (void)this->config().blackboard->get("patrol_handoff", handoff);
        if (handoff || reserved_ || std::find(stops_.begin(), stops_.end(), goal->stop_id) == stops_.end())
        {
          return rclcpp_action::GoalResponse::REJECT;
        }
        reserved_ = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](auto) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (committed_)
        {
          return rclcpp_action::CancelResponse::REJECT;
        }
        cancel_requested_ = true;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](auto goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        request_ = std::move(goal);
        feedback("queued until the patrol route can run");
      });
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("stops", "Stop IDs in route order")};
  }

  void poll_request(const std::string& motion_hold)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request_ && request_->is_canceling())
    {
      finish("restart canceled before handoff", false);
    }
    else if (request_ && !motion_hold.empty() && !cancel_requested_)
    {
      finish(motion_hold, false);
    }
  }

  const std::vector<std::string>& stops() const { return stops_; }
  std::size_t cursor() const { return index_; }

  bool begin_handoff()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (reserved_)
    {
      return false;
    }
    config().blackboard->set("patrol_handoff", true);
    return true;
  }

  bool resume_at(const std::string& mode, const std::string& stop, std::size_t saved_cursor)
  {
    if (mode == "at_stop")
    {
      const auto target = std::find(stops_.begin(), stops_.end(), stop);
      if (target == stops_.end())
      {
        return false;
      }
      index_ = target - stops_.begin();
    }
    else if (mode == "continue" || mode == "commander_choice")
    {
      index_ = mode == "continue" ? saved_cursor : 0;
    }
    else
    {
      return false;
    }
    return true;
  }

  void describe(turtlebot3_autonomous_patrol::msg::PatrolStatus& status)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request_)
    {
      status.pending_restart_stop_id = request_->get_goal()->stop_id;
    }
    if (this->status() == BT::NodeStatus::RUNNING)
    {
      status.active_stop_id = active_stop_;
      (void)config().blackboard->get("patrol_active_stop_label", status.active_stop_label);
    }
  }

  BT::NodeStatus tick() override
  {
    if (stops_.empty() || stops_.size() != childrenCount())
    {
      throw BT::RuntimeError("PatrolRoute needs one stop ID per child");
    }
    setStatus(BT::NodeStatus::RUNNING);
    bool handoff = false;
    (void)config().blackboard->get("patrol_handoff", handoff);
    if (handoff)
    {
      return BT::NodeStatus::RUNNING;
    }
    bool restart = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (request_ && !committed_ && !cancel_requested_)
      {
        committed_ = true;
        target_ = std::find(stops_.begin(), stops_.end(), request_->get_goal()->stop_id) -
          stops_.begin();
        departure_started_ = false;
        feedback("interrupting current patrol work");
        restart = true;
      }
    }
    if (restart)
    {
      resetChildren();
      index_ = target_;
    }

    const auto stopped = navigation_->stop_state();
    if (stopped != PatrolNavigation::StopState::Ready)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (committed_ && stopped == PatrolNavigation::StopState::Unconfirmed)
      {
        finish("Nav2 did not confirm that the previous goal ended", false);
      }
      else if (committed_)
      {
        feedback("waiting for the previous Nav2 goal to end");
      }
      return BT::NodeStatus::RUNNING;
    }

    if (committed_ && !departure_started_)
    {
      index_ = target_;
      accepted_before_ = navigation_->accepted_patrol_goals;
      departure_started_ = true;
      departure_deadline_ = Clock::now() + std::chrono::seconds(30);
      std::lock_guard<std::mutex> lock(mutex_);
      feedback("starting patrol at " + stops_[index_]);
      BTLogger::log("PatrolRoute: restarting at " + stops_[index_]);
    }

    if (active_stop_ != stops_[index_])
    {
      active_stop_ = stops_[index_];
      config().blackboard->set("patrol_active_stop_label", std::string{});
    }
    config().blackboard->set("patrol_active_stop_id", active_stop_);
    const auto status = children()[index_]->executeTick();
    if (committed_)
    {
      if (navigation_->accepted_patrol_goals != accepted_before_)
      {
        std::lock_guard<std::mutex> lock(mutex_);
        finish("Nav2 accepted the patrol goal for " + stops_[index_], true);
      }
      else if (departure_failed(status))
      {
        haltChild(index_);
        std::lock_guard<std::mutex> lock(mutex_);
        finish("Nav2 did not accept the patrol goal for " + stops_[index_], false);
        index_ = (index_ + 1) % childrenCount();
        return BT::NodeStatus::RUNNING;
      }
    }
    if (status == BT::NodeStatus::RUNNING)
    {
      return status;
    }
    haltChild(index_);
    if (++index_ == childrenCount())
    {
      index_ = 0;
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void halt() override
  {
    BT::ControlNode::halt();
    // The battery gate halts the active child. Re-enter the same stop afterward.
    // Completing the route and explicit redirects update the cursor separately.
    departure_started_ = false;
    active_stop_.clear();
  }

private:
  bool departure_failed(BT::NodeStatus status)
  {
    bool preparing = false;
    (void)config().blackboard->get("patrol_preparation_running", preparing);
    bool waiting_for_conversion = false;
    (void)config().blackboard->get("patrol_waiting_for_coordinate_conversion", waiting_for_conversion);
    if (preparing || waiting_for_conversion)
    {
      departure_deadline_ = Clock::now() + std::chrono::seconds(30);
    }
    return status != BT::NodeStatus::RUNNING || Clock::now() >= departure_deadline_;
  }

  // Called with the action mutex held.
  void feedback(const std::string& stage)
  {
    if (stage != last_feedback_ && request_->is_executing())
    {
      auto update = std::make_shared<Action::Feedback>();
      update->stage = stage;
      request_->publish_feedback(update);
      last_feedback_ = stage;
    }
  }

  void finish(const std::string& message, bool success)
  {
    auto result = std::make_shared<Action::Result>();
    result->message = message;
    const bool canceled = request_->is_canceling();
    turtlebot3_autonomous_patrol::msg::PatrolCommandResult command;
    command.command = "restart_patrol_at_stop";
    command.stop_id = request_->get_goal()->stop_id;
    command.outcome = canceled ? "canceled" : success ? "nav2_goal_accepted" : "aborted";
    command.message = message;
    command.finished_at = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    config().blackboard->set("patrol_last_command", command);
    if (canceled)
    {
      request_->canceled(result);
    }
    else if (success)
    {
      request_->succeed(result);
    }
    else
    {
      request_->abort(result);
    }
    request_.reset();
    reserved_ = false;
    cancel_requested_ = false;
    committed_ = false;
    last_feedback_.clear();
  }

  std::shared_ptr<PatrolNavigation> navigation_;
  std::vector<std::string> stops_;
  std::string active_stop_;
  std::size_t index_{0};
  std::size_t target_{0};
  std::size_t accepted_before_{0};
  bool departure_started_{false};
  Clock::time_point departure_deadline_;
  std::mutex mutex_;
  bool reserved_{false};
  bool cancel_requested_{false};
  bool committed_{false};  // Only the tree thread writes this flag, under mutex_.
  std::string last_feedback_;
  std::shared_ptr<Handle> request_;
  rclcpp_action::Server<Action>::SharedPtr server_;
};
