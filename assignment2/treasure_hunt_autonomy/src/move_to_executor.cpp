#include "treasure_hunt_autonomy/move_to_executor.hpp"

#include <algorithm>
#include <memory>
#include <string>

namespace treasure_hunt_autonomy
{

MoveToExecutor::MoveToExecutor()
: plansys2::ActionExecutorClient("move_to")
{
  locations_ = load_locations(declare_parameter<std::string>("locations_file", ""));
  map_frame_ = declare_parameter<std::string>("map_frame", "map");
  nav_timeout_ = declare_parameter<double>("nav_timeout_sec", 60.0);
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(
    this, declare_parameter<std::string>("nav_action", "/navigate_to_pose"));
}

plansys2::CallbackReturnT MoveToExecutor::on_activate(const rclcpp_lifecycle::State & state)
{
  goal_handle_.reset();
  goal_sent_ = false;
  initial_distance_ = 0.0;
  remaining_distance_ = 0.0;
  return ActionExecutorClient::on_activate(state);
}

plansys2::CallbackReturnT MoveToExecutor::on_deactivate(const rclcpp_lifecycle::State & state)
{
  if (goal_handle_) {  // the plan was cancelled while driving
    nav_client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
  return ActionExecutorClient::on_deactivate(state);
}

void MoveToExecutor::do_work()
{
  if (goal_sent_) {
    const double done =
      initial_distance_ > 0.0 ? 1.0 - remaining_distance_ / initial_distance_ : 0.0;
    send_feedback(static_cast<float>(done), "navigating");
    return;
  }

  const std::string & destination = get_arguments().at(2);
  const auto location = locations_.find(destination);
  if (location == locations_.end()) {
    RCLCPP_ERROR(get_logger(), "'%s' is not in the locations file", destination.c_str());
    finish(false, 0.0, "unknown location");
  } else if ((now() - get_start_time()).seconds() > nav_timeout_) {
    RCLCPP_ERROR(get_logger(), "Nav2 is not available");
    finish(false, 0.0, "Nav2 is not available");
  } else if (nav_client_->action_server_is_ready()) {
    send_goal(location->second);
  } else {
    send_feedback(0.0, "waiting for Nav2");
  }
}

void MoveToExecutor::send_goal(const Waypoint & waypoint)
{
  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = map_frame_;
  goal.pose.header.stamp = now();
  goal.pose.pose.position.x = waypoint.x;
  goal.pose.pose.position.y = waypoint.y;
  goal.pose.pose.orientation.w = 1.0;  // any heading is fine: search_marker rotates afterwards

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback = [this](const GoalHandle::SharedPtr & handle) {
      goal_handle_ = handle;
      goal_sent_ = handle != nullptr;  // rejected while Nav2 is still starting: do_work retries
      if (handle) {
        RCLCPP_INFO(get_logger(), "Going to %s", get_arguments().at(2).c_str());
      }
    };
  options.feedback_callback =
    [this](GoalHandle::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      remaining_distance_ = feedback->distance_remaining;
      initial_distance_ = std::max(initial_distance_, remaining_distance_);
    };
  options.result_callback = [this](const GoalHandle::WrappedResult & result) {on_result(result);};
  nav_client_->async_send_goal(goal, options);
  goal_sent_ = true;
}

void MoveToExecutor::on_result(const GoalHandle::WrappedResult & result)
{
  if (!goal_handle_ || goal_handle_->get_goal_id() != result.goal_id) {
    return;  // result of a goal cancelled earlier
  }
  goal_handle_.reset();
  const bool success = result.code == rclcpp_action::ResultCode::SUCCEEDED;
  if (!success) {
    RCLCPP_ERROR(get_logger(), "Nav2 did not reach %s", get_arguments().at(2).c_str());
  }
  finish(success, success ? 1.0 : 0.0, success ? "arrived" : "navigation failed");
}

}  // namespace treasure_hunt_autonomy
