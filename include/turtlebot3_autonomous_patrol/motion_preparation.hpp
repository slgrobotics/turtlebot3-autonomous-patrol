#pragma once

#include "turtlebot3_autonomous_patrol/patrol_navigation.hpp"
#include "turtlebot3_autonomous_patrol/run_patrol_task.hpp"

// A fresh preparation run grants permission for one commander-owned move.
class MotionPreparation
{
public:
  explicit MotionPreparation(const BT::NodeConfiguration& config)
    : board_(config.blackboard)
  {
    const auto node = board_->get<rclcpp::Node::SharedPtr>("node");
    const char* parameter = "require_nav2_preparation";
    const bool required = node->has_parameter(parameter) ?
      node->get_parameter(parameter).as_bool() : node->declare_parameter(parameter, false);
    if (required)
    {
      BT::NodeConfiguration task_config;
      task_config.blackboard = board_;
      task_config.input_ports["stop"] = "prepare_for_nav2";
      task_ = std::make_unique<RunPatrolTask>("PrepareForNav2", task_config);
      if (task_->task_count("prepare_for_nav2") != 1)
      {
        throw BT::RuntimeError("require_nav2_preparation needs exactly one prepare_for_nav2 task");
      }
      navigation_ = PatrolNavigation::get(board_);
    }
  }

  bool ready()
  {
    if (!task_)
    {
      return true;
    }
    bool blocked = false;
    if (board_->get("patrol_preparation_failed", blocked) && blocked)
    {
      return false;
    }
    switch (navigation_->stop_state())
    {
      case PatrolNavigation::StopState::Waiting:
        return false;
      case PatrolNavigation::StopState::Unconfirmed:
        block("previous navigation stop was not confirmed");
        return false;
      case PatrolNavigation::StopState::Ready:
        break;
    }
    board_->set("patrol_preparation_running", true);
    const auto status = task_->executeTick();
    if (status == BT::NodeStatus::RUNNING)
    {
      return false;
    }
    task_->haltNode();
    board_->set("patrol_preparation_running", false);
    if (status == BT::NodeStatus::SUCCESS)
    {
      return true;
    }
    block("preparation task failed");
    return false;
  }

  void halt()
  {
    if (task_ && task_->status() == BT::NodeStatus::RUNNING)
    {
      task_->haltNode();
      board_->set("patrol_preparation_running", false);
    }
  }

private:
  void block(const std::string& reason)
  {
    board_->set("patrol_preparation_failed", true);
    BTLogger::log("PrepareForNav2: patrol held — " + reason);
  }

  BT::Blackboard::Ptr board_;
  std::unique_ptr<RunPatrolTask> task_;
  std::shared_ptr<PatrolNavigation> navigation_;
};
