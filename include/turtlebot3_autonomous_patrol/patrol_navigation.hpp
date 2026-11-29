#pragma once

#include <utility>
#include <vector>

#include <behaviortree_cpp/blackboard.h>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

// Tracks halted patrol goals until Nav2 reports a terminal result.
// Only the tree thread reads or updates this state.
class PatrolNavigation
{
  using Action = nav2_msgs::action::NavigateToPose;
  using Client = rclcpp_action::Client<Action>;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  using Clock = std::chrono::steady_clock;
  struct HaltedGoal
  {
    Client::SharedPtr client;
    std::shared_future<Handle::SharedPtr> response;
    Handle::SharedPtr handle;
    std::shared_future<Handle::WrappedResult> result;
    Clock::time_point deadline;
  };

public:
  enum class StopState { Ready, Waiting, Unconfirmed };

  static std::shared_ptr<PatrolNavigation> get(const BT::Blackboard::Ptr& board)
  {
    std::shared_ptr<PatrolNavigation> state;
    if (!board->get("patrol_navigation", state))
    {
      state = std::make_shared<PatrolNavigation>();
      board->set("patrol_navigation", state);
    }
    return state;
  }

  void cancel(const Client::SharedPtr& client, std::shared_future<Handle::SharedPtr>& response,
              Handle::SharedPtr& handle, std::shared_future<Handle::WrappedResult>& result)
  {
    if ((response.valid() || handle) && rclcpp::ok())
    {
      halted_.push_back({client, std::exchange(response, {}), std::exchange(handle, {}),
                         std::exchange(result, {}), Clock::now() + std::chrono::seconds(10)});
      if (halted_.back().handle)
      {
        request_cancel(halted_.back());
      }
    }
  }

  StopState stop_state()
  {
    for (auto entry = halted_.begin(); entry != halted_.end();)
    {
      if (ready(entry->response))
      {
        entry->handle = entry->response.get();
        entry->response = {};
        if (!entry->handle)
        {
          entry = halted_.erase(entry);
          continue;
        }
        request_cancel(*entry);
      }
      if (ready(entry->result) && entry->result.get().code != rclcpp_action::ResultCode::UNKNOWN)
      {
        entry = halted_.erase(entry);
        continue;
      }
      ++entry;
    }
    for (const auto& goal : halted_)
    {
      if (Clock::now() >= goal.deadline)
      {
        stop_unconfirmed_ = true;
      }
    }
    if (stop_unconfirmed_)
    {
      return StopState::Unconfirmed;
    }
    return halted_.empty() ? StopState::Ready : StopState::Waiting;
  }

  std::size_t accepted_patrol_goals{0};

private:
  template<class T>
  static bool ready(const std::shared_future<T>& future)
  {
    return future.valid() && future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }

  static void request_cancel(HaltedGoal& goal)
  {
    try
    {
      if (!goal.result.valid())
      {
        goal.result = goal.client->async_get_result(goal.handle);
      }
      goal.client->async_cancel_goal(goal.handle);
    }
    catch (const rclcpp_action::exceptions::UnknownGoalHandleError&)
    {
      // The result future may already contain the terminal state.
    }
  }

  std::vector<HaltedGoal> halted_;
  bool stop_unconfirmed_{false};
};
