#include "treasure_hunt_autonomy/mission_controller.hpp"

#include <memory>
#include <string>
#include <vector>

#include "plansys2_msgs/action/execute_plan.hpp"
#include "treasure_hunt_autonomy/locations.hpp"

namespace treasure_hunt_autonomy
{

MissionController::MissionController()
: rclcpp::Node("mission_controller"),
  domain_(std::make_unique<plansys2::DomainExpertClient>(*this)),
  problem_(std::make_unique<plansys2::ProblemExpertClient>(*this)),
  planner_(std::make_unique<plansys2::PlannerClient>(*this)),
  executor_(std::make_unique<plansys2::ExecutorClient>(*this))
{
  locations_file_ = declare_parameter<std::string>("locations_file", "");
  robot_ = declare_parameter<std::string>("robot", "rosbot");
  start_location_ = declare_parameter<std::string>("start_location", "start");
  first_target_ = declare_parameter<std::string>("first_target", "a");
}

bool MissionController::run()
{
  if (!init_knowledge()) {
    RCLCPP_ERROR(get_logger(), "[FAILED] could not set the initial knowledge");
    return false;
  }

  while (rclcpp::ok()) {
    if (const auto plan = plan_for("(and (treasure_found))")) {
      const bool found = execute(*plan);
      RCLCPP_INFO(get_logger(), found ? "[DONE] treasure found!" : "[FAILED] plan failed");
      return found;
    }

    // Not enough knowledge yet: explore, i.e. read all the clues known and not read.
    const auto unread = unread_clues();
    if (unread.empty()) {
      RCLCPP_ERROR(get_logger(), "[FAILED] no clue left to read, the hunt cannot be completed");
      return false;
    }
    std::string goal = "(and";
    for (const auto & location : unread) {
      goal += " (clue_read " + location + ")";
    }
    goal += ")";

    const auto plan = plan_for(goal);
    if (!plan || !execute(*plan)) {  // read_clue adds the new facts while the plan runs
      RCLCPP_ERROR(get_logger(), "[FAILED] exploration failed");
      return false;
    }
  }
  return false;
}

bool MissionController::init_knowledge()
{
  bool ok = problem_->clearKnowledge();
  ok = problem_->addInstance(plansys2::Instance(robot_, "robot")) && ok;
  for (const auto & [name, waypoint] : load_locations(locations_file_)) {
    ok = problem_->addInstance(plansys2::Instance(name, "location")) && ok;
  }
  for (const auto & fact : {
      "(robot_at " + robot_ + " " + start_location_ + ")",
      "(robot_free " + robot_ + ")",
      "(target " + first_target_ + ")"})
  {
    ok = problem_->addPredicate(plansys2::Predicate(fact)) && ok;
  }
  return ok;
}

std::vector<std::string> MissionController::unread_clues()
{
  std::vector<std::string> unread;
  for (const auto & predicate : problem_->getPredicates()) {
    if (predicate.name != "target") {
      continue;
    }
    const std::string & location = predicate.parameters.at(0).name;
    if (!problem_->existPredicate(plansys2::Predicate("(clue_read " + location + ")"))) {
      unread.push_back(location);
    }
  }
  return unread;
}

std::optional<plansys2_msgs::msg::Plan> MissionController::plan_for(const std::string & goal)
{
  problem_->setGoal(plansys2::Goal(goal));
  const auto plan = planner_->getPlan(domain_->getDomain(), problem_->getProblem());
  if (!plan) {
    RCLCPP_INFO(get_logger(), "[PLANNING] %s: no plan", goal.c_str());
    return std::nullopt;
  }
  RCLCPP_INFO(get_logger(), "[PLANNING] %s:", goal.c_str());
  for (const auto & item : plan->items) {
    RCLCPP_INFO(get_logger(), "  %7.3f: %s [%.0f]", item.time, item.action.c_str(), item.duration);
  }
  return plan;
}

bool MissionController::execute(const plansys2_msgs::msg::Plan & plan)
{
  RCLCPP_INFO(get_logger(), "[EXECUTING] %zu actions", plan.items.size());
  if (!executor_->start_plan_execution(plan)) {
    return false;
  }
  rclcpp::WallRate rate(10.0);
  while (rclcpp::ok() && executor_->execute_and_check_plan()) {
    rate.sleep();
  }
  const auto result = executor_->getResult();
  return result && result->result == plansys2_msgs::action::ExecutePlan::Result::SUCCESS;
}

}  // namespace treasure_hunt_autonomy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const bool success = std::make_shared<treasure_hunt_autonomy::MissionController>()->run();
  rclcpp::shutdown();
  return success ? 0 : 1;
}
