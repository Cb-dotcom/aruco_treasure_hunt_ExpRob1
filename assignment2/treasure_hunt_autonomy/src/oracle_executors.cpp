#include "treasure_hunt_autonomy/oracle_executors.hpp"

#include <algorithm>
#include <cctype>
#include <memory>
#include <string>

#include "lifecycle_msgs/msg/state.hpp"

namespace treasure_hunt_autonomy
{
namespace
{

// The oracle writes "A", PDDL uses "a".
std::string to_pddl(std::string location)
{
  std::transform(
    location.begin(), location.end(), location.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return location;
}

}  // namespace

OracleExecutor::OracleExecutor(const std::string & action)
: plansys2::ActionExecutorClient(action)
{
  timeout_ = declare_parameter<double>("timeout_sec", 10.0);
  oracle_ = create_client<GetClue>(
    declare_parameter<std::string>("oracle_service", "/get_clue"));
  detected_marker_sub_ = create_subscription<std_msgs::msg::Int32>(
    declare_parameter<std::string>("detected_marker_topic", "/detected_marker"),
    rclcpp::QoS(1).transient_local(),
    [this](const std_msgs::msg::Int32::SharedPtr msg) {detected_marker_ = msg->data;});
}

plansys2::CallbackReturnT OracleExecutor::on_activate(const rclcpp_lifecycle::State & state)
{
  request_sent_ = false;
  return ActionExecutorClient::on_activate(state);
}

void OracleExecutor::do_work()
{
  if ((now() - get_start_time()).seconds() > timeout_) {
    RCLCPP_ERROR(get_logger(), "No answer from the oracle");
    finish(false, 0.0, "oracle timeout");
  } else if (!request_sent_ && detected_marker_ && oracle_->service_is_ready()) {
    auto request = std::make_shared<GetClue::Request>();
    request->marker_id = *detected_marker_;
    oracle_->async_send_request(
      request, [this](rclcpp::Client<GetClue>::SharedFuture future) {on_response(*future.get());});
    request_sent_ = true;
  } else {
    send_feedback(0.5, "asking the oracle");
  }
}

void OracleExecutor::on_response(const GetClue::Response & clue)
{
  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return;  // answer after a timeout or a cancel
  }
  const std::string location = get_arguments().at(1);
  const bool success =
    clue.valid && to_pddl(clue.location) == location && handle_clue(clue, location);
  if (success) {
    RCLCPP_INFO(get_logger(), "Done at %s", location.c_str());
  } else {
    RCLCPP_ERROR(
      get_logger(), "Failed at %s, the oracle says: '%s'", location.c_str(),
      clue.description.c_str());
  }
  finish(success, success ? 1.0 : 0.0, clue.description);
}

ReadClueExecutor::ReadClueExecutor()
: OracleExecutor("read_clue"),
  problem_(std::make_unique<plansys2::ProblemExpertClient>(*this))
{
}

bool ReadClueExecutor::handle_clue(
  const GetClue::Response & clue, const std::string & location)
{
  RCLCPP_INFO(get_logger(), "Clue at %s: %s", location.c_str(), clue.description.c_str());
  bool ok = true;
  for (const auto & next : clue.clue_locations) {
    ok = add_fact("target", next) && ok;
  }
  if (!clue.key_location.empty()) {
    ok = add_fact("key_at", clue.key_location) && add_fact("target", clue.key_location) && ok;
  }
  if (!clue.treasure_location.empty()) {
    ok = add_fact("treasure_at", clue.treasure_location) &&
      add_fact("target", clue.treasure_location) && ok;
  }
  // The key or the treasure can be right here, with no earlier clue about it.
  if (clue.key_here) {
    ok = add_fact("key_at", location) && ok;
  }
  if (clue.treasure_here) {
    ok = add_fact("treasure_at", location) && ok;
  }
  return ok;
}

bool ReadClueExecutor::add_fact(const std::string & predicate, const std::string & location)
{
  const std::string fact = "(" + predicate + " " + to_pddl(location) + ")";
  const bool ok = problem_->addPredicate(plansys2::Predicate(fact));
  RCLCPP_INFO(get_logger(), "  new fact: %s%s", fact.c_str(), ok ? "" : " (REJECTED)");
  return ok;
}

}  // namespace treasure_hunt_autonomy
