#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using namespace std::chrono_literals;

class KeyTreasureExecutor : public plansys2::ActionExecutorClient
{
public:
  using GetClue = treasure_hunt_interfaces::srv::GetClue;

  explicit KeyTreasureExecutor(const std::string & action)
  : plansys2::ActionExecutorClient(action + "_executor"),
    action_(action)
  {
    marker_ids_ = {
      {"a", 1}, {"b", 2}, {"c", 3}, {"d", 4}
    };

    oracle_client_ = create_client<GetClue>("/get_clue");

    set_parameter(rclcpp::Parameter("action_name", action_));

    RCLCPP_INFO(
      get_logger(), "Executor ready for %s", action_.c_str());
  }

private:
  void do_work() override
  {
    if (!waiting_) {
      const auto & args = get_arguments();

      if (args.size() != 2) {
        finish(false, 0.0, "Invalid action arguments");
        return;
      }

      auto it = marker_ids_.find(args[1]);

      if (it == marker_ids_.end()) {
        finish(false, 0.0, "Unknown location");
        return;
      }

      if (!oracle_client_->service_is_ready()) {
        send_feedback(0.0, "Waiting for oracle");
        return;
      }

      expected_location_ = args[1];

      auto request = std::make_shared<GetClue::Request>();
      request->marker_id = it->second;

      pending_response_ =
        oracle_client_->async_send_request(request).future.share();

      start_time_ = std::chrono::steady_clock::now();
      waiting_ = true;

      RCLCPP_INFO(
        get_logger(), "%s at location %s",
        action_.c_str(), expected_location_.c_str());

      send_feedback(0.1, "Verifying with oracle");
      return;
    }

    if (pending_response_.wait_for(0s) ==
        std::future_status::ready)
    {
      bool success = false;

      try {
        auto response = pending_response_.get();

        std::string actual_location = response->location;
        for (auto & c : actual_location) {
          if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c - 'A' + 'a');
          }
        }

        bool correct_location =
          response->valid &&
          actual_location == expected_location_;

        if (action_ == "pick_key") {
          success = correct_location && response->key_here;
        } else if (action_ == "claim_treasure") {
          success = correct_location && response->treasure_here;
        }

      } catch (const std::exception & e) {
        RCLCPP_ERROR(
          get_logger(), "Oracle failed: %s", e.what());
      }

      waiting_ = false;

      if (success) {
        RCLCPP_INFO(
          get_logger(), "%s succeeded", action_.c_str());

        finish(true, 1.0, "Oracle verification succeeded");
      } else {
        finish(false, 0.0, "Oracle verification failed");
      }
      return;
    }

    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() -
      start_time_).count();

    if (elapsed > 10.0) {
      waiting_ = false;
      finish(false, 0.0, "Oracle timeout");
      return;
    }

    send_feedback(0.5, "Waiting for oracle response");
  }

  std::string action_;
  std::string expected_location_;
  std::map<std::string, int> marker_ids_;

  rclcpp::Client<GetClue>::SharedPtr oracle_client_;
  rclcpp::Client<GetClue>::SharedFuture pending_response_;

  bool waiting_ = false;
  std::chrono::steady_clock::time_point start_time_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  if (argc < 2) {
    RCLCPP_ERROR(
      rclcpp::get_logger("key_treasure_executor"),
      "Usage: key_treasure_executor pick_key|claim_treasure");
    rclcpp::shutdown();
    return 1;
  }

  std::string action = argv[1];

  if (action != "pick_key" && action != "claim_treasure") {
    RCLCPP_ERROR(
      rclcpp::get_logger("key_treasure_executor"),
      "Unknown action: %s", action.c_str());
    rclcpp::shutdown();
    return 1;
  }

  auto node = std::make_shared<KeyTreasureExecutor>(action);

  node->trigger_transition(
    lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}
