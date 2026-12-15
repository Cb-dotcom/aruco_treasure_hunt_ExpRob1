#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"

using namespace std::chrono_literals;

class MoveToExecutor : public plansys2::ActionExecutorClient
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav =
    rclcpp_action::ClientGoalHandle<NavigateToPose>;

  MoveToExecutor()
  : plansys2::ActionExecutorClient("move_to_executor")
  {
    // Assignment 2 coordinates from locations.yaml.
    waypoints_ = {
      {"start", {0.0, -2.0}},
      {"a", {-6.0, -6.0}},
      {"b", {6.0, 6.0}},
      {"c", {6.0, -6.0}},
      {"d", {-6.0, 6.0}}
    };
  }

  void initialize()
  {
    nav_client_ =
      rclcpp_action::create_client<NavigateToPose>(
        shared_from_this(), "/navigate_to_pose");
  }

private:
  enum class State {
    IDLE,
    WAITING,
    RUNNING,
    SUCCEEDED,
    FAILED
  };

  struct Point
  {
    double x;
    double y;
  };

  void do_work() override
  {
    if (state_ == State::SUCCEEDED) {
      finish(true, 1.0, "Destination reached");
      reset();
      return;
    }

    if (state_ == State::FAILED) {
      finish(false, 0.0, failure_reason_);
      reset();
      return;
    }

    if (state_ == State::RUNNING) {
      send_feedback(progress_, "Navigating with Nav2");
      return;
    }

    if (state_ == State::WAITING) {
      send_feedback(0.0, "Waiting for Nav2 result");
      return;
    }

    const auto & args = get_arguments();

    // PDDL parameters:
    // (move_to ?r ?from ?to)
    if (args.size() != 3) {
      failure_reason_ = "Invalid move_to arguments";
      state_ = State::FAILED;
      return;
    }

    const std::string destination = args[2];

    auto waypoint = waypoints_.find(destination);

    if (waypoint == waypoints_.end()) {
      failure_reason_ = "Unknown destination: " + destination;
      state_ = State::FAILED;
      return;
    }

    if (!nav_client_->wait_for_action_server(0s)) {
      send_feedback(0.0, "Waiting for Nav2 action server");
      return;
    }

    NavigateToPose::Goal goal;

    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();

    goal.pose.pose.position.x = waypoint->second.x;
    goal.pose.pose.position.y = waypoint->second.y;
    goal.pose.pose.position.z = 0.0;

    // Initial orientation: face along the +X world direction.
    // Marker detection will rotate the robot afterward.
    goal.pose.pose.orientation.w = 1.0;

    RCLCPP_INFO(
      get_logger(),
      "Navigating to %s at (%.2f, %.2f)",
      destination.c_str(),
      waypoint->second.x,
      waypoint->second.y);

    state_ = State::WAITING;
    progress_ = 0.0f;

    auto options =
      rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

    options.goal_response_callback =
      [this](GoalHandleNav::SharedPtr handle)
      {

        if (!handle) {
          failure_reason_ = "Nav2 rejected navigation goal";
          state_ = State::FAILED;
          return;
        }

        goal_handle_ = handle;
        state_ = State::RUNNING;

        RCLCPP_INFO(get_logger(), "Nav2 accepted goal");
      };

    options.feedback_callback =
      [this](
        GoalHandleNav::SharedPtr,
        const std::shared_ptr<
          const NavigateToPose::Feedback> feedback)
      {
        distance_remaining_ = feedback->distance_remaining;

        // This is a conservative progress indication, not
        // a precise percentage of the total route.
        progress_ = 0.5f;

        RCLCPP_DEBUG(
          get_logger(),
          "Distance remaining: %.2f m",
          distance_remaining_);
      };

    options.result_callback =
      [this](const GoalHandleNav::WrappedResult & result)
      {
        goal_handle_.reset();

        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(get_logger(), "Navigation completed");
          state_ = State::SUCCEEDED;
        } else {
          failure_reason_ = "Navigation failed or was canceled";
          RCLCPP_ERROR(
            get_logger(), "%s", failure_reason_.c_str());
          state_ = State::FAILED;
        }
      };

    nav_client_->async_send_goal(goal, options);
  }

  void reset()
  {
    state_ = State::IDLE;
    progress_ = 0.0f;
    distance_remaining_ = 0.0;
    failure_reason_.clear();
    goal_handle_.reset();
  }

  std::map<std::string, Point> waypoints_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandleNav::SharedPtr goal_handle_;

  State state_ = State::IDLE;
  float progress_ = 0.0f;
  double distance_remaining_ = 0.0;
  std::string failure_reason_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<MoveToExecutor>();

  node->initialize();

  node->set_parameter(
    rclcpp::Parameter("action_name", "move_to"));

  node->trigger_transition(
    lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}
