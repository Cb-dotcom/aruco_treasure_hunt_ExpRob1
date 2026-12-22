#ifndef TREASURE_HUNT_AUTONOMY__ORACLE_EXECUTORS_HPP_
#define TREASURE_HUNT_AUTONOMY__ORACLE_EXECUTORS_HPP_

#include <memory>
#include <optional>
#include <string>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

namespace treasure_hunt_autonomy
{

/// Base of the actions that ask the oracle about the marker in view: (action ?r ?l).
/// It checks that the oracle places the detected marker in ?l, then calls handle_clue().
class OracleExecutor : public plansys2::ActionExecutorClient
{
public:
  explicit OracleExecutor(const std::string & action);

protected:
  using GetClue = treasure_hunt_interfaces::srv::GetClue;

  /// What the action does with the answer. Returns false if the action fails.
  virtual bool handle_clue(const GetClue::Response & clue, const std::string & location) = 0;

private:
  plansys2::CallbackReturnT on_activate(const rclcpp_lifecycle::State & state) override;
  void do_work() override;
  void on_response(const GetClue::Response & clue);

  double timeout_;
  bool request_sent_{false};
  std::optional<int> detected_marker_;  // id stored by search_marker
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr detected_marker_sub_;
  rclcpp::Client<GetClue>::SharedPtr oracle_;
};

/// (read_clue ?r ?l): translates the clue into new facts of the PlanSys2 problem.
class ReadClueExecutor : public OracleExecutor
{
public:
  ReadClueExecutor();

private:
  bool handle_clue(const GetClue::Response & clue, const std::string & location) override;
  bool add_fact(const std::string & predicate, const std::string & location);

  std::unique_ptr<plansys2::ProblemExpertClient> problem_;
};

/// (pick_key ?r ?l): succeeds if the oracle confirms that the key is here.
class PickKeyExecutor : public OracleExecutor
{
public:
  PickKeyExecutor()
  : OracleExecutor("pick_key") {}

private:
  bool handle_clue(const GetClue::Response & clue, const std::string &) override
  {
    return clue.key_here;
  }
};

/// (claim_treasure ?r ?l): succeeds if the oracle confirms that the treasure is here.
class ClaimTreasureExecutor : public OracleExecutor
{
public:
  ClaimTreasureExecutor()
  : OracleExecutor("claim_treasure") {}

private:
  bool handle_clue(const GetClue::Response & clue, const std::string &) override
  {
    return clue.treasure_here;
  }
};

}  // namespace treasure_hunt_autonomy

#endif  // TREASURE_HUNT_AUTONOMY__ORACLE_EXECUTORS_HPP_
