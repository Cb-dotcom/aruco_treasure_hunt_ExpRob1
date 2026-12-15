#include <chrono>
#include <cctype>
#include <future>
#include <map>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include <atomic>
#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using namespace std::chrono_literals;

class ReadClueExecutor : public plansys2::ActionExecutorClient
{
public:
  using GetClue = treasure_hunt_interfaces::srv::GetClue;

  ReadClueExecutor()
  : plansys2::ActionExecutorClient("read_clue_executor")
  {
    marker_ids_ = {
      {"a", 1},
      {"b", 2},
      {"c", 3},
      {"d", 4}
    };

    oracle_client_ = create_client<GetClue>("/get_clue");
    detected_marker_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/treasure_hunt/detected_marker_id",
      rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Int32::SharedPtr msg) {
        detected_marker_id_.store(msg->data);
      });

    RCLCPP_INFO(get_logger(), "Read clue executor ready");
  }

  void initialize()
  {
    problem_client_ =
      std::make_shared<plansys2::ProblemExpertClient>(*this);
  }

private:
  enum class State {
    IDLE,
    WAITING,
  };

  static std::string normalize(std::string value)
  {
    for (char & ch : value) {
      ch = static_cast<char>(
        std::tolower(static_cast<unsigned char>(ch)));
    }
    return value;
  }

  bool add_fact(const std::string & fact)
  {
    bool success = problem_client_->addPredicate(
      plansys2::Predicate(fact));

    RCLCPP_INFO(
      get_logger(),
      "Knowledge update: %s (%s)",
      fact.c_str(),
      success ? "accepted" : "not added");

    return success;
  }

  bool add_location_fact(
    const std::string & predicate,
    const std::string & location)
  {
    if (location.empty()) {
      return true;
    }

    auto loc = normalize(location);

    if (marker_ids_.count(loc) == 0) {
      RCLCPP_ERROR(
        get_logger(), "Unknown location %s", loc.c_str());
      return false;
    }

    return add_fact("(" + predicate + " " + loc + ")");
  }

  bool process_clue(const GetClue::Response & response)
  {
    if (!response.valid) {
      RCLCPP_ERROR(get_logger(), "Oracle returned invalid clue");
      return false;
    }

    if (normalize(response.location) != current_location_) {
      RCLCPP_ERROR(
        get_logger(),
        "Oracle location does not match expected marker");
      return false;
    }

    RCLCPP_INFO(
      get_logger(),
      "Oracle clue at %s: %s",
      response.location.c_str(),
      response.description.c_str());

    bool success = true;

    for (const auto & location : response.clue_locations) {
      success = add_location_fact("target", location) && success;
    }

    if (!response.key_location.empty()) {
      success = add_location_fact(
        "target", response.key_location) && success;
      success = add_location_fact(
        "key_at", response.key_location) && success;
    }

    if (!response.treasure_location.empty()) {
      success = add_location_fact(
        "target", response.treasure_location) && success;
      success = add_location_fact(
        "treasure_at", response.treasure_location) && success;
    }

    if (response.key_here) {
      success = add_location_fact(
        "key_at", current_location_) && success;
    }

    if (response.treasure_here) {
      success = add_location_fact(
        "treasure_at", current_location_) && success;
    }

    return success;
  }

  void do_work() override
  {
    if (state_ == State::IDLE) {
      const auto & args = get_arguments();

      // PDDL: read_clue ?r ?l
      if (args.size() != 2) {
        finish(false, 0.0, "Invalid read_clue arguments");
        return;
      }

      current_location_ = normalize(args[1]);

      auto marker = marker_ids_.find(current_location_);

      if (marker == marker_ids_.end()) {
        finish(false, 0.0, "Unknown clue location");
        return;
      }

      if (!oracle_client_->service_is_ready()) {
        send_feedback(0.0, "Waiting for oracle");
        return;
      }

      auto request = std::make_shared<GetClue::Request>();
      const int observed_id = detected_marker_id_.load();
      if (observed_id != marker->second) {
        RCLCPP_ERROR(get_logger(),
          "Expected camera detection ID %d at %s, received %d",
          marker->second, current_location_.c_str(), observed_id);
        finish(false, 0.0, "No matching camera-detected marker ID");
        return;
      }
      request->marker_id = observed_id;

      RCLCPP_INFO(
        get_logger(),
        "Requesting clue for marker %d at %s",
        marker->second, current_location_.c_str());

      pending_response_ =
        oracle_client_->async_send_request(request).future.share();

      request_start_ = std::chrono::steady_clock::now();
      state_ = State::WAITING;

      send_feedback(0.1, "Oracle request sent");
      return;
    }

    if (pending_response_.wait_for(0s) ==
        std::future_status::ready)
    {
      bool success = false;

      try {
        auto response = pending_response_.get();
        success = process_clue(*response);
      } catch (const std::exception & exception) {
        RCLCPP_ERROR(
          get_logger(),
          "Oracle error: %s", exception.what());
      }

      state_ = State::IDLE;

      if (success) {
        finish(true, 1.0, "Clue read and knowledge updated");
      } else {
        finish(false, 0.0, "Could not apply oracle clue");
      }
      return;
    }

    double elapsed =
      std::chrono::duration<double>(
        std::chrono::steady_clock::now() -
        request_start_).count();

    if (elapsed > 10.0) {
      state_ = State::IDLE;
      finish(false, 0.0, "Oracle response timeout");
      return;
    }

    send_feedback(0.5, "Waiting for oracle response");
  }

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr detected_marker_sub_;
  std::atomic<int> detected_marker_id_{-1};
  std::map<std::string, int> marker_ids_;

  rclcpp::Client<GetClue>::SharedPtr oracle_client_;
  rclcpp::Client<GetClue>::SharedFuture pending_response_;

  std::shared_ptr<plansys2::ProblemExpertClient> problem_client_;

  std::string current_location_;
  State state_ = State::IDLE;
  std::chrono::steady_clock::time_point request_start_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ReadClueExecutor>();
  node->initialize();

  node->set_parameter(
    rclcpp::Parameter("action_name", "read_clue"));

  node->trigger_transition(
    lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}
