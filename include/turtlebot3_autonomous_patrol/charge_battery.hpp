#pragma once

#include <algorithm>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/action/dock_robot.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/undock_robot.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>
#include "turtlebot3_autonomous_patrol/bt_logger.hpp"
#include <nlohmann/json.hpp>
#include <optional>
#include "turtlebot3_autonomous_patrol/motion_preparation.hpp"
#include "turtlebot3_autonomous_patrol/patrol_navigation.hpp"

class ChargeBattery : public BT::StatefulActionNode
{
  using Plan = nav2_msgs::action::ComputePathToPose;
  using Dock = nav2_msgs::action::DockRobot;
  using Navigate = nav2_msgs::action::NavigateToPose;
  using Undock = nav2_msgs::action::UndockRobot;
  using Battery = sensor_msgs::msg::BatteryState;
  using Clock = std::chrono::steady_clock;

  // Shared with callbacks so cancellation also covers a goal that is accepted after halt.
  template<class Action>
  struct Request
  {
    using Handle = rclcpp_action::ClientGoalHandle<Action>;
    std::mutex mutex;
    typename Handle::SharedPtr handle;
    typename Handle::WrappedResult result{};
    bool rejected = false;
    bool finished = false;
    bool canceled = false;
    std::uint16_t feedback = 0;
    std::uint16_t retries = 0;
  };

  struct Candidate
  {
    std::string id;
    std::int64_t max_retries{0};
    std::vector<double> retry_pose;
    geometry_msgs::msg::PoseStamped staging_pose;
  };

public:
  ChargeBattery(const std::string& name, const BT::NodeConfiguration& config)
    : BT::StatefulActionNode(name, config), preparation_(config)
  {
    const auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    BTLogger::init(node);
    patrol_navigation_ = PatrolNavigation::get(config.blackboard);

    const auto docks_file = parameter(node, "patrol_docks_file", std::string{});
    if (!docks_file.empty())
    {
      load_docks(docks_file);
    }
    if (gps_docking_)
    {
      staging_sub_ = node->create_subscription<std_msgs::msg::String>(
        "dock_detector/resolved_staging_poses", rclcpp::QoS(1).transient_local(),
        [this, logger = node->get_logger()](const std_msgs::msg::String& msg) {
          try
          {
            const auto poses = nlohmann::json::parse(msg.data);
            std::unordered_map<std::string, geometry_msgs::msg::PoseStamped> resolved;
            for (const auto& dock : candidates_)
            {
              const auto pose = poses.at(dock.id).get<std::vector<double>>();
              if (pose.size() != 3 || !finite(pose))
              {
                throw std::invalid_argument("Invalid resolved staging pose for " + dock.id);
              }
              resolved.emplace(dock.id, pose_at("map", pose[0], pose[1], pose[2]));
            }
            std::lock_guard<std::mutex> lock(staging_mutex_);
            resolved_staging_ = std::move(resolved);
          }
          catch (const std::exception& error)
          {
            RCLCPP_WARN(logger, "Cannot load GPS dock staging poses: %s", error.what());
          }
        });
    }
    if (std::any_of(candidates_.begin(), candidates_.end(), [](const Candidate& dock) {
          return dock.max_retries > 0 && !dock.retry_pose.empty();
        }))
    {
      navigate_client_ = rclcpp_action::create_client<Navigate>(node, "/navigate_to_pose");
    }
    if (strategy_ == Strategy::Closest)
    {
      plan_client_ = rclcpp_action::create_client<Plan>(node, "/compute_path_to_pose");
    }
    full_threshold_ = static_cast<float>(parameter(node, "full_battery_threshold", 1.0));
    if (!std::isfinite(full_threshold_) || full_threshold_ <= 0 || full_threshold_ > 1)
    {
      throw std::invalid_argument("full_battery_threshold must be in (0, 1]");
    }
    if (simulate_recharge_)
    {
      if (!parameter(node, "use_sim_time", false))
      {
        throw std::invalid_argument("simulate_dock_recharge requires use_sim_time");
      }
      recharge_start_ = node->create_publisher<std_msgs::msg::Bool>("battery/recharge/start", 10);
      recharge_stop_ = node->create_publisher<std_msgs::msg::Bool>("battery/recharge/stop", 10);
    }
    dock_client_ = rclcpp_action::create_client<Dock>(node, "/dock_robot");
    undock_client_ = rclcpp_action::create_client<Undock>(node, "/undock_robot");
    battery_sub_ = node->create_subscription<Battery>(
      "/battery/battery_state", 10, [this](const Battery& msg) {
        std::lock_guard<std::mutex> lock(battery_mutex_);
        battery_ = msg;
        battery_time_ = Clock::now();
      });
  }

  static BT::PortsList providedPorts() { return {}; }

  nlohmann::json charging_docks() const
  {
    auto docks = nlohmann::json::array();
    for (const auto& dock : candidates_)
    {
      nlohmann::json staging;
      if (const auto target = staging_pose(dock))
      {
        const auto& pose = *target;
        const bool in_map = pose.header.frame_id == "map";
        staging = {{"frame_id", pose.header.frame_id},
                   {in_map ? "x_map_frame_m" : "x", pose.pose.position.x},
                   {in_map ? "y_map_frame_m" : "y", pose.pose.position.y},
                   {"yaw_deg",
          2 * std::atan2(pose.pose.orientation.z, pose.pose.orientation.w) * 180 / std::acos(-1.0)}};
      }
      docks.push_back({{"dock_id", dock.id}, {"max_dock_retries", dock.max_retries},
                       {"staging_pose", staging}});
    }
    return docks;
  }

  bool has_dock(const std::string& id) const
  {
    return std::any_of(candidates_.begin(), candidates_.end(),
                       [&id](const Candidate& dock) { return dock.id == id; });
  }

  float default_target_percent() const { return full_threshold_ * 100.0f; }
  const std::string& failure_reason() const { return hold_reason_; }
  bool manually_docked() const { return manually_docked_; }

  BT::NodeStatus start_manual(const std::string& id, double target_percent, bool stay_docked)
  {
    const auto found = std::find_if(candidates_.begin(), candidates_.end(),
      [&id](const Candidate& dock) { return dock.id == id; });
    if (found == candidates_.end()) return BT::NodeStatus::FAILURE;
    manual_ = true;
    stay_docked_ = stay_docked;
    manual_threshold_ = static_cast<float>(target_percent / 100.0);
    hold_reason_.clear();
    failure_after_recharge_stop_.clear();
    order_ = {{0.0, static_cast<std::size_t>(found - candidates_.begin())}};
    candidate_index_ = 0;
    return select_candidate();
  }

  void start_manual_undock()
  {
    manual_ = true;
    stay_docked_ = false;
    hold_reason_.clear();
    failure_after_recharge_stop_.clear();
    if (recharge_stop_) begin_recharge_stop();
    else prepare_to_undock();
  }

  void cancel_manual()
  {
    preparation_.halt();
    request_stop(dock_client_, dock_);
    request_stop(navigate_client_, pre_stage_);
    request_stop(undock_client_, undock_);
    stop_recharge();
  }

  bool manual_cleanup_pending()
  {
    const bool dock_pending = cleanup_request(dock_, manually_docked_, true);
    const bool pre_stage_pending = cleanup_request(pre_stage_, manually_docked_, std::nullopt);
    const bool undock_pending = cleanup_request(undock_, manually_docked_, false);
    return dock_pending || pre_stage_pending || undock_pending;
  }

  BT::NodeStatus onStart() override
  {
    manual_ = stay_docked_ = false;
    if (candidates_.empty())
    {
      return hold("set patrol_docks_file to enable docking", HoldRecovery::WhenCharged);
    }
    hold_reason_.clear();
    failure_after_recharge_stop_.clear();
    order_.clear();
    candidate_index_ = 0;
    planning_index_ = 0;
    if (strategy_ == Strategy::Closest)
    {
      phase_ = Phase::Plan;
      deadline_ = Clock::now();
      return BT::NodeStatus::RUNNING;
    }
    for (std::size_t i = 0; i < candidates_.size(); ++i)
    {
      order_.emplace_back(0.0, i);
    }
    if (strategy_ == Strategy::Random)
    {
      std::shuffle(order_.begin(), order_.end(), random_);
    }
    return select_candidate();
  }

  BT::NodeStatus onRunning() override
  {
    try
    {
      switch (phase_)
      {
        case Phase::Plan: return plan_candidates();
        case Phase::WaitForDock: return start_docking();
        case Phase::Dock: return check_docking();
        case Phase::RetryRejected:
          if (Clock::now() >= deadline_)
          {
            phase_ = Phase::WaitForDock;
            deadline_ = Clock::now() + std::chrono::seconds(20);
          }
          return BT::NodeStatus::RUNNING;
        case Phase::Retry: return start_retry();
        case Phase::PreStage: return check_pre_staging();
        case Phase::Charge: return check_charge();
        case Phase::StopRecharge: return confirm_recharge_stopped();
        case Phase::WaitForUndock: return start_undocking();
        case Phase::Undock: return check_undocking();
        case Phase::Hold: return recover_hold();
      }
    }
    catch (const std::exception& error)
    {
      return hold(error.what());
    }
    return BT::NodeStatus::RUNNING;
  }

  void describe(turtlebot3_autonomous_patrol::msg::PatrolStatus& status) const
  {
    if (phase_ != Phase::Plan && candidate_index_ < order_.size())
    {
      status.dock_id = candidate().id;
      status.dock_retry_count = dock_retries_;
    }
    status.phase = "docking";
    switch (phase_)
    {
      case Phase::Plan: status.dock_stage = "selecting_dock"; break;
      case Phase::WaitForDock: status.dock_stage = "waiting_for_dock_server"; break;
      case Phase::RetryRejected: status.dock_stage = "retrying_rejected_goal"; break;
      case Phase::Retry: status.dock_stage = "waiting_to_retry"; break;
      case Phase::PreStage: status.dock_stage = "pre_staging"; break;
      case Phase::Dock:
      {
        std::lock_guard<std::mutex> lock(dock_->mutex);
        status.dock_stage = dock_stage(dock_->feedback);
        break;
      }
      case Phase::Charge:
        status.phase = status.dock_stage = "charging";
        break;
      case Phase::StopRecharge:
        status.phase = "charging";
        status.dock_stage = "stopping_recharge";
        break;
      case Phase::WaitForUndock:
      case Phase::Undock:
        status.phase = status.dock_stage = "undocking";
        break;
      case Phase::Hold:
        status.phase = "held";
        status.hold_reason = hold_reason_;
        break;
    }
  }

  void onHalted() override
  {
    preparation_.halt();
    cancel(plan_client_, plan_);
    cancel(dock_client_, dock_);
    cancel(navigate_client_, pre_stage_);
    cancel(undock_client_, undock_);
    stop_recharge();
    BTLogger::log("ChargeBattery: halted");
  }

private:
  enum class Phase {
    Plan, WaitForDock, Dock, RetryRejected, Retry, PreStage, Charge, StopRecharge, WaitForUndock, Undock, Hold
  };

  enum class HoldRecovery { Blocked, WhenCharged, RetryDocks, UndockWhenCharged };

  template<class T>
  static T parameter(const rclcpp::Node::SharedPtr& node, const char* name, const T& fallback)
  {
    return node->has_parameter(name) ? node->get_parameter(name).get_value<T>()
                                     : node->declare_parameter<T>(name, fallback);
  }

  enum class Strategy { Priority, Random, Closest };

  void load_docks(const std::string& path)
  {
    const auto config = YAML::LoadFile(path)["docks"];
    const auto selection = config["dock_selection_strategy"];
    const auto strategy = selection ? selection.as<std::string>() : "priority";
    if (strategy == "random")
    {
      strategy_ = Strategy::Random;
    }
    else if (strategy == "closest")
    {
      strategy_ = Strategy::Closest;
    }
    else if (strategy != "priority")
    {
      throw std::invalid_argument("Unknown dock_selection_strategy: " + strategy);
    }

    const auto simulate = config["simulate_dock_recharge"];
    simulate_recharge_ = simulate && simulate.as<bool>();
    const auto catalogue = YAML::LoadFile(config["docking_catalogue"].as<std::string>())
      ["dock_detector"]["ros__parameters"];
    const auto coordinate_mode = catalogue["coordinate_mode"].as<std::string>("xy");
    if (coordinate_mode != "gps" && coordinate_mode != "xy")
    {
      throw std::invalid_argument("Unknown docking coordinate_mode: " + coordinate_mode);
    }
    gps_docking_ = coordinate_mode == "gps";
    const auto docks = catalogue["docks"];
    if (!docks.IsMap() || docks.size() == 0)
    {
      throw std::invalid_argument("docks must be a nonempty mapping for a named catalogue");
    }
    const auto frame = catalogue["expected_frame"].as<std::string>("map");
    double staging_offset = 0.0;
    double staging_yaw_offset = 0.0;
    YAML::Node dock_staging_offsets;
    const auto docking_params_file = config["docking_params_file"].as<std::string>("");
    if (!gps_docking_ && (!docking_params_file.empty() || strategy_ == Strategy::Closest))
    {
      const auto settings = YAML::LoadFile(docking_params_file)
        ["docking_server"]["ros__parameters"];
      staging_offset = settings["lidar_dock"]["staging_x_offset"].as<double>();
      staging_yaw_offset = settings["lidar_dock"]["staging_yaw_offset"].as<double>();
      if (const auto offsets = settings["dock_staging_x_offsets"])
      {
        dock_staging_offsets = offsets;
      }
      staging_configured_ = true;
    }

    const auto entries = config["dock_candidates"];
    if (!entries.IsSequence() || entries.size() == 0)
    {
      throw std::invalid_argument("dock_candidates must be a nonempty list");
    }
    std::unordered_set<std::string> seen;
    for (const auto& entry : entries)
    {
      Candidate dock;
      dock.id = entry["dock_id"].as<std::string>();
      if (dock.id.empty() || !seen.insert(dock.id).second ||
          !docks[dock.id])
      {
        throw std::invalid_argument("Empty, duplicate or unknown dock_id: " + dock.id);
      }
      if (const auto retries = entry["max_dock_retries"])
      {
        dock.max_retries = retries.as<std::int64_t>();
      }
      if (const auto pose = entry["dock_retry_pose"])
      {
        dock.retry_pose = pose.as<std::vector<double>>();
      }
      if (dock.max_retries < 0 || (!dock.retry_pose.empty() &&
          (dock.retry_pose.size() != 3 || !finite(dock.retry_pose))))
      {
        throw std::invalid_argument("Invalid max_dock_retries or dock_retry_pose for " + dock.id);
      }

      if (!gps_docking_)
      {
        const auto prior = docks[dock.id];
        const auto x = prior["x_map_frame_m"].as<double>();
        const auto y = prior["y_map_frame_m"].as<double>();
        const auto yaw = prior["yaw_map_frame_deg"].as<double>() * std::acos(-1.0) / 180.0;
        double offset = staging_offset;
        if (dock_staging_offsets.IsMap())
        {
          const auto offsets = dock_staging_offsets;
          if (const auto value = offsets[dock.id])
          {
            offset = value.as<double>();
          }
        }
        if (!finite({x, y, yaw, offset, staging_yaw_offset}) || frame.empty())
        {
          throw std::invalid_argument("Invalid catalogue pose or staging offsets for " + dock.id);
        }
        dock.staging_pose = pose_at(frame, x + offset * std::cos(yaw),
          y + offset * std::sin(yaw), yaw + staging_yaw_offset);
      }
      candidates_.push_back(std::move(dock));
    }
  }

  std::optional<geometry_msgs::msg::PoseStamped> staging_pose(const Candidate& dock) const
  {
    if (!gps_docking_)
    {
      return staging_configured_ ? std::optional(dock.staging_pose) : std::nullopt;
    }
    std::lock_guard<std::mutex> lock(staging_mutex_);
    const auto found = resolved_staging_.find(dock.id);
    return found == resolved_staging_.end() ? std::nullopt : std::optional(found->second);
  }

  static bool finite(const std::vector<double>& values)
  {
    return std::all_of(values.begin(), values.end(), [](double value) {
      return std::isfinite(value);
    });
  }

  static geometry_msgs::msg::PoseStamped pose_at(
    const std::string& frame, double x, double y, double yaw)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = frame;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.z = std::sin(yaw / 2);
    pose.pose.orientation.w = std::cos(yaw / 2);
    return pose;
  }

  const Candidate& candidate() const
  {
    return candidates_[order_[candidate_index_].second];
  }

  BT::NodeStatus select_candidate()
  {
    dock_retries_ = 0;
    rejected_goals_ = 0;
    rejection_delay_ = std::chrono::seconds(2);
    phase_ = Phase::WaitForDock;
    deadline_ = Clock::now() + std::chrono::seconds(20);
    BTLogger::log("ChargeBattery: selected " + candidate().id + ", waiting for /dock_robot");
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus next_candidate(const std::string& reason)
  {
    BTLogger::log("ChargeBattery: " + candidate().id + ": " + reason);
    if (manual_) return hold(reason);
    if (++candidate_index_ == order_.size())
    {
      return hold("all eligible dock candidates exhausted; last failure: " + reason,
                  HoldRecovery::RetryDocks);
    }
    return select_candidate();
  }

  BT::NodeStatus plan_candidates()
  {
    const auto now = Clock::now();
    if (plan_)
    {
      Request<Plan>::Handle::WrappedResult result{};
      bool rejected;
      bool finished;
      {
        std::lock_guard<std::mutex> lock(plan_->mutex);
        result = plan_->result;
        rejected = plan_->rejected;
        finished = plan_->finished;
      }
      if (!rejected && !finished && now < deadline_)
      {
        return BT::NodeStatus::RUNNING;
      }
      cancel(plan_client_, plan_);

      const auto& dock = candidates_[planning_index_];
      if (finished && result.code == rclcpp_action::ResultCode::SUCCEEDED &&
          result.result && result.result->error_code == Plan::Result::NONE &&
          !result.result->path.poses.empty())
      {
        const auto& poses = result.result->path.poses;
        double distance = 0.0;
        for (std::size_t i = 1; i < poses.size(); ++i)
        {
          const auto& a = poses[i - 1].pose.position;
          const auto& b = poses[i].pose.position;
          distance += std::hypot(b.x - a.x, b.y - a.y);
        }
        if (std::isfinite(distance))
        {
          order_.emplace_back(distance, planning_index_);
          BTLogger::log("ChargeBattery: planned staging path to " + dock.id + ": " +
                        std::to_string(distance) + " m");
        }
      }
      else
      {
        const auto reason = rejected ? "planner goal rejected" :
          finished ? error_message(result) : "planner timed out";
        BTLogger::log("ChargeBattery: skipping " + dock.id + " this pass: " + reason);
      }
      ++planning_index_;
      deadline_ = now;
    }
    if (now < deadline_)
    {
      return BT::NodeStatus::RUNNING;
    }
    if (planning_index_ == candidates_.size())
    {
      if (order_.empty())
      {
        planning_index_ = 0;
        deadline_ = now + std::chrono::seconds(30);
        BTLogger::log("ChargeBattery: no reachable staging pose, replanning in 30 s");
        return BT::NodeStatus::RUNNING;
      }
      std::sort(order_.begin(), order_.end());
      return select_candidate();
    }
    if (!plan_client_->action_server_is_ready())
    {
      deadline_ = now + std::chrono::seconds(5);
      BTLogger::log("ChargeBattery: waiting for /compute_path_to_pose");
      return BT::NodeStatus::RUNNING;
    }
    const auto target = staging_pose(candidates_[planning_index_]);
    if (!target)
    {
      deadline_ = now + std::chrono::seconds(5);
      BTLogger::log("ChargeBattery: waiting for resolved GPS staging poses");
      return BT::NodeStatus::RUNNING;
    }
    Plan::Goal goal;
    goal.goal = *target;
    goal.use_start = false;
    send(plan_client_, goal, plan_);
    deadline_ = now + std::chrono::seconds(10);
    return BT::NodeStatus::RUNNING;
  }

  template<class Action>
  static void send(const std::shared_ptr<rclcpp_action::Client<Action>>& client,
                   const typename Action::Goal& goal,
                   std::shared_ptr<Request<Action>>& request)
  {
    request = std::make_shared<Request<Action>>();
    const auto state = request;
    const std::weak_ptr<rclcpp_action::Client<Action>> weak_client = client;
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback = [state, weak_client](auto handle) {
      {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->rejected = !handle;
        if (!state->canceled)
        {
          state->handle = handle;
          return;
        }
      }
      if (handle)
      {
        if (const auto client = weak_client.lock())
        {
          cancel_goal(client, handle);
        }
      }
    };
    options.result_callback = [state](const auto& result) {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->result = result;
      state->finished = true;
      state->handle.reset();
    };
    if constexpr (std::is_same_v<Action, Dock>)
    {
      options.feedback_callback = [state](auto, const auto feedback) {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->feedback = feedback->state;
        state->retries = feedback->num_retries;
      };
    }
    client->async_send_goal(goal, options);
  }

  template<class Action>
  static void cancel_goal(const std::shared_ptr<rclcpp_action::Client<Action>>& client,
                          const typename Request<Action>::Handle::SharedPtr& handle)
  {
    if (!rclcpp::ok())
    {
      return;
    }
    try
    {
      client->async_cancel_goal(handle);
    }
    catch (const rclcpp_action::exceptions::UnknownGoalHandleError&)
    {
      // The action finished before cancellation reached the client.
    }
  }

  template<class Action>
  static void cancel(const std::shared_ptr<rclcpp_action::Client<Action>>& client,
                     std::shared_ptr<Request<Action>>& request)
  {
    if (auto state = std::exchange(request, {}))
    {
      typename Request<Action>::Handle::SharedPtr handle;
      {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->canceled = true;
        handle = std::move(state->handle);
      }
      if (handle)
      {
        cancel_goal(client, handle);
      }
    }
  }

  template<class Action>
  static void request_stop(const std::shared_ptr<rclcpp_action::Client<Action>>& client,
                           const std::shared_ptr<Request<Action>>& request)
  {
    if (!request) return;
    typename Request<Action>::Handle::SharedPtr handle;
    {
      std::lock_guard<std::mutex> lock(request->mutex);
      request->canceled = true;
      handle = request->handle;
    }
    if (handle) cancel_goal(client, handle);
  }

  template<class Action>
  static bool cleanup_request(std::shared_ptr<Request<Action>>& request, bool& docked,
                              std::optional<bool> docked_on_success)
  {
    if (!request) return false;
    {
      std::lock_guard<std::mutex> lock(request->mutex);
      if (!request->canceled) return false;
      if (!request->finished && !request->rejected) return true;
      if (docked_on_success && request->finished &&
          request->result.code == rclcpp_action::ResultCode::SUCCEEDED)
      {
        docked = *docked_on_success;
      }
    }
    request.reset();
    return false;
  }

  template<class Result>
  static bool succeeded(const Result& result)
  {
    return result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
           result.result->success;
  }

  template<class Result>
  static std::string error_message(const Result& result)
  {
    if (result.result && (result.result->error_code != 0 || !result.result->error_msg.empty()))
    {
      const auto code = "error " + std::to_string(result.result->error_code);
      return result.result->error_msg.empty() ? code : code + ": " + result.result->error_msg;
    }
    switch (result.code)
    {
      case rclcpp_action::ResultCode::ABORTED: return "action aborted without an error detail";
      case rclcpp_action::ResultCode::CANCELED: return "action canceled";
      default: return result.result ? "action reported failure without an error detail" :
                                      "no action result";
    }
  }

  BT::NodeStatus hold(const std::string& reason, HoldRecovery recovery = HoldRecovery::Blocked)
  {
    if (manual_)
    {
      hold_reason_ = reason;
      cancel_manual();
      BTLogger::log("ChargeBattery: on-demand charge failed — " + reason);
      return BT::NodeStatus::FAILURE;
    }
    preparation_.halt();
    request_stop(plan_client_, plan_);
    request_stop(dock_client_, dock_);
    request_stop(navigate_client_, pre_stage_);
    request_stop(undock_client_, undock_);
    stop_recharge();
    phase_ = Phase::Hold;
    hold_reason_ = reason;
    hold_recovery_ = recovery;
    deadline_ = Clock::now() + std::chrono::seconds(30);
    BTLogger::log("ChargeBattery: patrol held — " + reason);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus recover_hold()
  {
    if (hold_recovery_ == HoldRecovery::Blocked)
    {
      return BT::NodeStatus::RUNNING;
    }

    // Keep canceled actions until their results arrive. A dock goal can succeed
    // while its cancellation is in flight, in which case we must undock.
    bool docked = hold_recovery_ == HoldRecovery::UndockWhenCharged;
    const bool docking_pending = cleanup_request(dock_, docked, true);
    const bool undocking_pending = cleanup_request(undock_, docked, false);
    const bool staging_pending = cleanup_request(pre_stage_, docked, std::nullopt);
    const bool planning_pending = cleanup_request(plan_, docked, std::nullopt);
    if (docked)
    {
      hold_recovery_ = HoldRecovery::UndockWhenCharged;
    }
    if (docking_pending || undocking_pending || staging_pending || planning_pending ||
        patrol_navigation_->stop_state() != PatrolNavigation::StopState::Ready)
    {
      return BT::NodeStatus::RUNNING;
    }

    Battery battery;
    {
      std::lock_guard<std::mutex> lock(battery_mutex_);
      if (!battery_.present || Clock::now() - battery_time_ >= std::chrono::seconds(10))
      {
        return BT::NodeStatus::RUNNING;
      }
      battery = battery_;
    }
    const bool full = battery.power_supply_status == Battery::POWER_SUPPLY_STATUS_FULL;
    const bool valid = std::isfinite(battery.percentage) &&
                       battery.percentage >= 0 && battery.percentage <= 1;
    if (full || (valid && battery.percentage >= full_threshold_))
    {
      if (docked)
      {
        if (recharge_stop_)
        {
          begin_recharge_stop();
        }
        else
        {
          prepare_to_undock();
        }
        return BT::NodeStatus::RUNNING;
      }
      if (battery.power_supply_status != Battery::POWER_SUPPLY_STATUS_CHARGING)
      {
        hold_reason_.clear();
        BTLogger::log("ChargeBattery: battery recovered during hold, resuming patrol");
        return BT::NodeStatus::SUCCESS;
      }
    }
    else if (valid && hold_recovery_ == HoldRecovery::RetryDocks &&
             (battery.power_supply_status == Battery::POWER_SUPPLY_STATUS_DISCHARGING ||
              battery.power_supply_status == Battery::POWER_SUPPLY_STATUS_NOT_CHARGING) &&
             Clock::now() >= deadline_)
    {
      BTLogger::log("ChargeBattery: retrying the dock catalogue after hold");
      return onStart();
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus retry_docking(const Request<Dock>::Handle::WrappedResult& result)
  {
    const auto reason = "docking failed: " + error_message(result);
    const auto code = result.result ? result.result->error_code : Dock::Result::UNKNOWN;
    // Nav2 can abort a preempted dock goal with its default, empty result.
    const bool recoverable = (result.result && code == 0 && result.result->error_msg.empty()) ||
      code == Dock::Result::FAILED_TO_STAGE ||
      code == Dock::Result::FAILED_TO_DETECT_DOCK || code == Dock::Result::FAILED_TO_CONTROL ||
      code == Dock::Result::FAILED_TO_CHARGE || code == Dock::Result::TIMEOUT;
    if (result.code != rclcpp_action::ResultCode::ABORTED || !recoverable ||
        result.result->error_msg.rfind("Nav2 state unconfirmed:", 0) == 0 ||
        result.result->error_msg == "Robot did not stop before LiDAR re-staging")
    {
      return hold(reason);
    }

    dock_.reset();
    if (recharge_active_)
    {
      failure_after_recharge_stop_ = reason;
      begin_recharge_stop();
      return BT::NodeStatus::RUNNING;
    }
    return retry_or_advance(reason);
  }

  BT::NodeStatus retry_or_advance(const std::string& reason)
  {
    if (dock_retries_ >= candidate().max_retries)
    {
      return next_candidate(reason);
    }
    ++dock_retries_;
    phase_ = Phase::Retry;
    deadline_ = Clock::now() + std::chrono::seconds(2);
    BTLogger::log("ChargeBattery: " + reason + "; scheduling retry " +
                  std::to_string(dock_retries_) + "/" + std::to_string(candidate().max_retries));
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus start_retry()
  {
    if (Clock::now() < deadline_)
    {
      return BT::NodeStatus::RUNNING;
    }
    const auto& retry_pose = candidate().retry_pose;
    if (retry_pose.empty())
    {
      phase_ = Phase::WaitForDock;
      deadline_ = Clock::now() + std::chrono::seconds(20);
      return BT::NodeStatus::RUNNING;
    }
    if (!navigate_client_->action_server_is_ready())
    {
      return hold("/navigate_to_pose unavailable for docking pre-staging");
    }

    if (!preparation_.ready())
    {
      return BT::NodeStatus::RUNNING;
    }
    Navigate::Goal goal;
    goal.pose = pose_at("map", retry_pose[0], retry_pose[1], retry_pose[2]);
    send(navigate_client_, goal, pre_stage_);
    phase_ = Phase::PreStage;
    deadline_ = Clock::now() + std::chrono::minutes(5);
    BTLogger::log("ChargeBattery: navigating to pre-staging for docking retry");
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus check_pre_staging()
  {
    Request<Navigate>::Handle::WrappedResult result{};
    bool rejected;
    bool finished;
    {
      std::lock_guard<std::mutex> lock(pre_stage_->mutex);
      result = pre_stage_->result;
      rejected = pre_stage_->rejected;
      finished = pre_stage_->finished;
    }
    if (rejected || (finished && result.code != rclcpp_action::ResultCode::SUCCEEDED))
    {
      if (!rejected && result.code != rclcpp_action::ResultCode::ABORTED)
      {
        return hold("pre-staging ended unexpectedly: " + error_message(result));
      }
      pre_stage_.reset();
      return next_candidate(rejected ? "pre-staging goal rejected" :
        "pre-staging failed: " + error_message(result));
    }
    if (finished)
    {
      pre_stage_.reset();
      phase_ = Phase::WaitForDock;
      deadline_ = Clock::now() + std::chrono::seconds(20);
      BTLogger::log("ChargeBattery: reached pre-staging");
    }
    else if (Clock::now() >= deadline_)
    {
      return hold("pre-staging timed out");
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus start_docking()
  {
    const auto stopped = patrol_navigation_->stop_state();
    if (stopped == PatrolNavigation::StopState::Unconfirmed)
    {
      return hold("previous patrol navigation stop was not confirmed");
    }
    if (stopped == PatrolNavigation::StopState::Waiting)
    {
      return BT::NodeStatus::RUNNING;
    }
    const bool recharge_ready = !recharge_start_ ||
      (recharge_start_->get_subscription_count() && recharge_stop_->get_subscription_count());
    const bool dock_ready = dock_client_->action_server_is_ready();
    const bool undock_ready = undock_client_->action_server_is_ready();
    if (dock_ready && undock_ready && recharge_ready &&
        (!gps_docking_ || staging_pose(candidate()).has_value()))
    {
      if (!preparation_.ready())
      {
        return BT::NodeStatus::RUNNING;
      }
      Dock::Goal goal;
      goal.use_dock_id = true;
      goal.dock_id = candidate().id;
      goal.navigate_to_staging_pose = true;
      send(dock_client_, goal, dock_);
      phase_ = Phase::Dock;
      deadline_ = Clock::now() + std::chrono::minutes(30);
      BTLogger::log("ChargeBattery: docking at " + candidate().id);
    }
    else if (Clock::now() >= deadline_)
    {
      const char* unavailable = !dock_ready ? "/dock_robot" :
        !undock_ready ? "/undock_robot" : !recharge_ready ? "Gazebo recharge bridge" :
        "resolved GPS staging poses";
      BTLogger::log(std::string("ChargeBattery: waiting for ") + unavailable + " to become available");
      deadline_ = Clock::now() + std::chrono::seconds(30);
    }
    return BT::NodeStatus::RUNNING;
  }

  static const char* dock_stage(std::uint16_t stage)
  {
    switch (stage)
    {
      case Dock::Feedback::NAV_TO_STAGING_POSE: return "navigating to staging";
      case Dock::Feedback::INITIAL_PERCEPTION: return "detecting dock";
      case Dock::Feedback::CONTROLLING: return "approaching dock";
      case Dock::Feedback::WAIT_FOR_CHARGE: return "waiting for charge confirmation";
      case Dock::Feedback::RETRY: return "retrying docking";
      default: return "waiting for docking feedback";
    }
  }

  BT::NodeStatus check_docking()
  {
    Request<Dock>::Handle::WrappedResult result{};
    bool rejected;
    bool finished;
    std::uint16_t stage;
    std::uint16_t retries;
    {
      std::lock_guard<std::mutex> lock(dock_->mutex);
      result = dock_->result;
      rejected = dock_->rejected;
      finished = dock_->finished;
      stage = dock_->feedback;
      retries = dock_->retries;
    }
    if (rejected)
    {
      dock_.reset();
      if (++rejected_goals_ > 3)
      {
        return next_candidate("docking goal rejected after three retries");
      }
      phase_ = Phase::RetryRejected;
      deadline_ = Clock::now() + rejection_delay_;
      BTLogger::log("ChargeBattery: docking goal rejected, retrying in " +
                    std::to_string(rejection_delay_.count()) + " s");
      rejection_delay_ = std::min(rejection_delay_ * 2, std::chrono::seconds(30));
      return BT::NodeStatus::RUNNING;
    }
    if (finished)
    {
      rejected_goals_ = 0;
      rejection_delay_ = std::chrono::seconds(2);
    }
    if (finished && !succeeded(result))
    {
      return retry_docking(result);
    }
    if (finished)
    {
      dock_.reset();
      if (manual_) manually_docked_ = true;
      start_recharge();
      phase_ = Phase::Charge;
      charge_started_ = Clock::now();
      charge_confirmed_ = false;
      deadline_ = charge_started_ + std::chrono::hours(4);
      BTLogger::log("ChargeBattery: docked, waiting for full charge");
      return BT::NodeStatus::RUNNING;
    }
    if (Clock::now() >= deadline_)
    {
      return hold("docking timed out", HoldRecovery::RetryDocks);
    }

    BTLogger::log(std::string("ChargeBattery: ") + dock_stage(stage) +
                  " (retries " + std::to_string(retries) + ")");
    // The alignment wrapper can wait for CHARGING before completing DockRobot.
    if (stage == Dock::Feedback::WAIT_FOR_CHARGE)
    {
      start_recharge();
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus check_charge()
  {
    Battery battery;
    Clock::time_point sample_time;
    {
      std::lock_guard<std::mutex> lock(battery_mutex_);
      battery = battery_;
      sample_time = battery_time_;
    }
    const auto now = Clock::now();
    if (battery.present && sample_time >= charge_started_ && now - sample_time < std::chrono::seconds(10))
    {
      const bool valid = std::isfinite(battery.percentage) &&
                         battery.percentage >= 0 && battery.percentage <= 1;
      if (battery.power_supply_status == Battery::POWER_SUPPLY_STATUS_FULL ||
          (valid && battery.percentage >= (manual_ ? manual_threshold_ : full_threshold_)))
      {
        if (recharge_stop_)
        {
          BTLogger::log("ChargeBattery: charge target reached");
          begin_recharge_stop();
        }
        else
        {
          return after_charge_target();
        }
        return BT::NodeStatus::RUNNING;
      }
      charge_confirmed_ = charge_confirmed_ ||
        battery.power_supply_status == Battery::POWER_SUPPLY_STATUS_CHARGING;
    }
    if (!charge_confirmed_ && now - charge_started_ >= std::chrono::seconds(30))
    {
      return hold("charging was not confirmed at the dock", HoldRecovery::UndockWhenCharged);
    }
    if (now >= deadline_)
    {
      return hold("battery did not reach the charge target before timeout", HoldRecovery::UndockWhenCharged);
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus after_charge_target()
  {
    if (manual_ && stay_docked_) return BT::NodeStatus::SUCCESS;
    prepare_to_undock();
    return BT::NodeStatus::RUNNING;
  }

  void prepare_to_undock()
  {
    phase_ = Phase::WaitForUndock;
    deadline_ = Clock::now() + std::chrono::seconds(20);
    BTLogger::log("ChargeBattery: preparing to undock");
  }

  void begin_recharge_stop()
  {
    recharge_stop_requested_ = Clock::now();
    next_stop_request_ = recharge_stop_requested_ + std::chrono::seconds(1);
    deadline_ = recharge_stop_requested_ + std::chrono::seconds(10);
    phase_ = Phase::StopRecharge;
    stop_recharge(true);
    BTLogger::log("ChargeBattery: waiting for Gazebo to stop recharge");
  }

  BT::NodeStatus confirm_recharge_stopped()
  {
    bool confirmed;
    {
      std::lock_guard<std::mutex> lock(battery_mutex_);
      const auto status = battery_.power_supply_status;
      confirmed = battery_.present && battery_time_ > recharge_stop_requested_ &&
        (status == Battery::POWER_SUPPLY_STATUS_DISCHARGING ||
         status == Battery::POWER_SUPPLY_STATUS_NOT_CHARGING ||
         status == Battery::POWER_SUPPLY_STATUS_FULL);
    }
    if (confirmed)
    {
      BTLogger::log("ChargeBattery: Gazebo recharge stopped");
      const auto failure = std::exchange(failure_after_recharge_stop_, {});
      if (!failure.empty())
      {
        return retry_or_advance(failure);
      }
      return after_charge_target();
    }
    else if (Clock::now() >= deadline_)
    {
      return hold("Gazebo did not confirm that recharge stopped");
    }
    else if (Clock::now() >= next_stop_request_)
    {
      stop_recharge(true);
      next_stop_request_ = Clock::now() + std::chrono::seconds(1);
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus start_undocking()
  {
    if (undock_client_->action_server_is_ready())
    {
      if (!preparation_.ready())
      {
        return BT::NodeStatus::RUNNING;
      }
      Undock::Goal goal;
      send(undock_client_, goal, undock_);
      phase_ = Phase::Undock;
      deadline_ = Clock::now() + std::chrono::seconds(60);
      BTLogger::log("ChargeBattery: undocking");
    }
    else if (Clock::now() >= deadline_)
    {
      return hold("/undock_robot unavailable");
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus check_undocking()
  {
    Request<Undock>::Handle::WrappedResult result{};
    bool rejected;
    bool finished;
    {
      std::lock_guard<std::mutex> lock(undock_->mutex);
      result = undock_->result;
      rejected = undock_->rejected;
      finished = undock_->finished;
    }
    if (rejected || (finished && !succeeded(result)))
    {
      return hold(rejected ? "undocking goal rejected" : "undocking failed: " + error_message(result));
    }
    if (finished)
    {
      undock_.reset();
      if (manual_) manually_docked_ = false;
      BTLogger::log("ChargeBattery: undocked, resuming patrol");
      return BT::NodeStatus::SUCCESS;
    }
    if (Clock::now() >= deadline_)
    {
      return hold("undocking timed out");
    }
    return BT::NodeStatus::RUNNING;
  }

  void start_recharge()
  {
    if (recharge_start_ && !recharge_active_)
    {
      std_msgs::msg::Bool command;
      command.data = true;
      recharge_start_->publish(command);
      recharge_active_ = true;
    }
  }

  void stop_recharge(bool resend = false)
  {
    if (recharge_stop_ && (recharge_active_ || resend))
    {
      std_msgs::msg::Bool command;
      command.data = true;
      recharge_stop_->publish(command);
      recharge_active_ = false;
    }
  }

  MotionPreparation preparation_;
  std::shared_ptr<PatrolNavigation> patrol_navigation_;
  std::string hold_reason_;
  Strategy strategy_{Strategy::Priority};
  bool simulate_recharge_{false};
  bool staging_configured_{false};
  bool gps_docking_{false};
  mutable std::mutex staging_mutex_;
  std::unordered_map<std::string, geometry_msgs::msg::PoseStamped> resolved_staging_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr staging_sub_;
  std::vector<Candidate> candidates_;
  std::vector<std::pair<double, std::size_t>> order_;
  std::size_t candidate_index_{0};
  std::size_t planning_index_{0};
  std::mt19937 random_{std::random_device{}()};
  unsigned rejected_goals_{0};
  std::int64_t dock_retries_{0};
  std::chrono::seconds rejection_delay_{2};
  std::string failure_after_recharge_stop_;
  float full_threshold_;
  float manual_threshold_{1.0f};
  bool manual_{false};
  bool stay_docked_{false};
  bool manually_docked_{false};
  Phase phase_{Phase::Hold};
  HoldRecovery hold_recovery_{HoldRecovery::Blocked};
  Clock::time_point deadline_{};
  Clock::time_point charge_started_{};
  Clock::time_point recharge_stop_requested_{};
  Clock::time_point next_stop_request_{};
  bool charge_confirmed_{false};
  bool recharge_active_{false};
  std::mutex battery_mutex_;
  Battery battery_;
  Clock::time_point battery_time_{};

  std::shared_ptr<Request<Plan>> plan_;
  std::shared_ptr<Request<Dock>> dock_;
  std::shared_ptr<Request<Navigate>> pre_stage_;
  std::shared_ptr<Request<Undock>> undock_;
  rclcpp_action::Client<Plan>::SharedPtr plan_client_;
  rclcpp_action::Client<Dock>::SharedPtr dock_client_;
  rclcpp_action::Client<Navigate>::SharedPtr navigate_client_;
  rclcpp_action::Client<Undock>::SharedPtr undock_client_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr recharge_start_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr recharge_stop_;
  rclcpp::Subscription<Battery>::SharedPtr battery_sub_;
};
