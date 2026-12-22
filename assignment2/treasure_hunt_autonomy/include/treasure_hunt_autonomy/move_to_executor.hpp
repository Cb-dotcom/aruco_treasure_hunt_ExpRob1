#ifndef TREASURE_HUNT_AUTONOMY__MOVE_TO_EXECUTOR_HPP_
#define TREASURE_HUNT_AUTONOMY__MOVE_TO_EXECUTOR_HPP_

#include <map>
#include <string>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "treasure_hunt_autonomy/locations.hpp"

namespace treasure_hunt_autonomy
{

/// (move_to ?r ?from ?to): sends the waypoint of ?to to Nav2.
class MoveToExecutor : public plansys2::ActionExecutorClient
{
public:
  MoveToExecutor();

private:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  plansys2::CallbackReturnT on_activate(const rclcpp_lifecycle::State & state) override;
  plansys2::CallbackReturnT on_deactivate(const rclcpp_lifecycle::State & state) override;
  void do_work() override;
  void send_goal(const Waypoint & waypoint);
  void on_result(const GoalHandle::WrappedResult & result);

  std::map<std::string, Waypoint> locations_;
  std::string map_frame_;
  double nav_timeout_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandle::SharedPtr goal_handle_;
  bool goal_sent_{false};
  double initial_distance_{0.0};
  double remaining_distance_{0.0};
};

}  // namespace treasure_hunt_autonomy

#endif  // TREASURE_HUNT_AUTONOMY__MOVE_TO_EXECUTOR_HPP_
