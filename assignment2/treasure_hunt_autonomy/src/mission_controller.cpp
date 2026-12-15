#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "plansys2_planner/PlannerClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"
#include "plansys2_msgs/action/execute_plan.hpp"

using namespace std::chrono_literals;

class MissionController : public rclcpp::Node
{
public:
  MissionController()
  : Node("treasure_mission_controller")
  {
  }

  void initialize()
  {
    domain_ = std::make_shared<plansys2::DomainExpertClient>(*this);
    problem_ = std::make_shared<plansys2::ProblemExpertClient>(*this);
    planner_ = std::make_shared<plansys2::PlannerClient>(*this);
    executor_ = std::make_shared<plansys2::ExecutorClient>(*this);

    // Initialize only if the Problem Expert has no instances.
    // Existing knowledge is preserved when restarting this node.
    if (problem_->getInstances().empty()) {
      RCLCPP_INFO(get_logger(), "Initializing treasure hunt knowledge");

      bool ok = problem_->addInstance(plansys2::Instance("rosbot", "robot"));
      for (const auto & location :
           {"start", "a", "b", "c", "d"}) {
        ok = problem_->addInstance(plansys2::Instance(location, "location")) && ok;
      }

      ok = problem_->addPredicate(
        plansys2::Predicate("(robot_at rosbot start)")) && ok;
      ok = problem_->addPredicate(
        plansys2::Predicate("(robot_free rosbot)")) && ok;
      ok = problem_->addPredicate(
        plansys2::Predicate("(target a)")) && ok;

      if (!ok) {
        RCLCPP_ERROR(get_logger(), "Knowledge initialization failed");
        state_ = State::FAILED;
        return;
      }
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Existing PlanSys2 knowledge detected; preserving it");
    }

    state_ = State::SELECT_GOAL;
  }

  bool finished() const
  {
    return state_ == State::COMPLETE || state_ == State::FAILED;
  }

  bool succeeded() const
  {
    return state_ == State::COMPLETE;
  }

  void step()
  {
    switch (state_) {
      case State::SELECT_GOAL:
        select_goal();
        break;

      case State::EXECUTING:
        monitor_execution();
        break;

      case State::COMPLETE:
      case State::FAILED:
        break;
    }
  }

private:
  enum class State {
    SELECT_GOAL,
    EXECUTING,
    COMPLETE,
    FAILED
  };

  bool knows(const std::string & predicate)
  {
    return problem_->existPredicate(plansys2::Predicate(predicate));
  }

  bool any_known(const std::string & fact_name)
  {
    for (const auto & location : {"a", "b", "c", "d"}) {
      if (knows("(" + fact_name + " " + location + ")")) {
        return true;
      }
    }
    return false;
  }

  std::optional<std::string> choose_goal()
  {
    if (knows("(treasure_found)")) {
      return std::nullopt;
    }

    // Highest priority: acquire a known key.
    if (!knows("(has_key rosbot)") && any_known("key_at")) {
      return "(and (has_key rosbot))";
    }

    // Once equipped, claim the known treasure.
    if (knows("(has_key rosbot)") && any_known("treasure_at")) {
      return "(and (treasure_found))";
    }

    // Otherwise investigate targets revealed by the oracle.
    // The set of target predicates, not a fixed route, drives the choice.
    for (const auto & location : {"a", "b", "c", "d"}) {
      const std::string loc(location);

      if (knows("(target " + loc + ")") &&
          !knows("(clue_read " + loc + ")")) {
        return "(and (clue_read " + loc + "))";
      }
    }

    return std::nullopt;
  }

  void select_goal()
  {
    if (knows("(treasure_found)")) {
      RCLCPP_INFO(get_logger(), "MISSION COMPLETE: treasure found!");
      state_ = State::COMPLETE;
      return;
    }

    auto next_goal = choose_goal();

    if (!next_goal.has_value()) {
      RCLCPP_ERROR(
        get_logger(),
        "No achievable objective identified from current clues");
      state_ = State::FAILED;
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "Selected goal: %s", next_goal->c_str());

    if (!problem_->setGoal(plansys2::Goal(*next_goal))) {
      RCLCPP_ERROR(get_logger(), "Could not set planning goal");
      state_ = State::FAILED;
      return;
    }

    auto plan = planner_->getPlan(
      domain_->getDomain(),
      problem_->getProblem());

    if (!plan.has_value()) {
      RCLCPP_ERROR(
        get_logger(),
        "Planner could not find a plan for %s",
        next_goal->c_str());
      state_ = State::FAILED;
      return;
    }

    for (const auto & item : plan->items) {
      RCLCPP_INFO(
        get_logger(),
        "Plan: %.3f %s [%.3f]",
        item.time, item.action.c_str(), item.duration);
    }

    if (!executor_->start_plan_execution(plan.value())) {
      RCLCPP_ERROR(get_logger(), "Could not start plan execution");
      state_ = State::FAILED;
      return;
    }

    state_ = State::EXECUTING;
  }

  void monitor_execution()
  {
    if (executor_->execute_and_check_plan()) {
      return;
    }

    auto result = executor_->getResult();

    if (!result.has_value()) {
      RCLCPP_ERROR(get_logger(), "Plan ended without a result");
      state_ = State::FAILED;
      return;
    }

    if (result->result ==
        plansys2_msgs::action::ExecutePlan::Result::SUCCESS) {
      RCLCPP_INFO(
        get_logger(),
        "Plan completed; inspecting newly discovered knowledge");
      state_ = State::SELECT_GOAL;
    } else {
      RCLCPP_ERROR(
        get_logger(),
        "Plan execution failed or was canceled. Stopping mission.");
      state_ = State::FAILED;
    }
  }

  State state_ = State::FAILED;

  std::shared_ptr<plansys2::DomainExpertClient> domain_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_;
  std::shared_ptr<plansys2::PlannerClient> planner_;
  std::shared_ptr<plansys2::ExecutorClient> executor_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<MissionController>();
  node->initialize();

  rclcpp::executors::SingleThreadedExecutor ros_executor;
  ros_executor.add_node(node);

  rclcpp::WallRate rate(5.0);

  while (rclcpp::ok() && !node->finished()) {
    node->step();
    ros_executor.spin_some();
    rate.sleep();
  }

  const bool success = node->succeeded();

  ros_executor.remove_node(node);
  node.reset();

  rclcpp::shutdown();
  return success ? 0 : 1;
}
