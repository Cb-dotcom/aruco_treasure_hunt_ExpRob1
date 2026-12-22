#ifndef TREASURE_HUNT_AUTONOMY__MISSION_CONTROLLER_HPP_
#define TREASURE_HUNT_AUTONOMY__MISSION_CONTROLLER_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"
#include "plansys2_msgs/msg/plan.hpp"
#include "plansys2_planner/PlannerClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"

namespace treasure_hunt_autonomy
{

/// Mission loop: plan for the treasure; while that is not possible, go and read the known clues.
class MissionController : public rclcpp::Node
{
public:
  MissionController();

  /// Runs the whole mission. Returns true if the treasure was found.
  bool run();

private:
  bool init_knowledge();
  std::vector<std::string> unread_clues();
  std::optional<plansys2_msgs::msg::Plan> plan_for(const std::string & goal);
  bool execute(const plansys2_msgs::msg::Plan & plan);

  std::string locations_file_;
  std::string robot_;
  std::string start_location_;
  std::string first_target_;

  std::unique_ptr<plansys2::DomainExpertClient> domain_;
  std::unique_ptr<plansys2::ProblemExpertClient> problem_;
  std::unique_ptr<plansys2::PlannerClient> planner_;
  std::unique_ptr<plansys2::ExecutorClient> executor_;
};

}  // namespace treasure_hunt_autonomy

#endif  // TREASURE_HUNT_AUTONOMY__MISSION_CONTROLLER_HPP_
