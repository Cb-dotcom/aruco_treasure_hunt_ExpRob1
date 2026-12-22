// The five PDDL actions, one lifecycle node each, in a single process.

#include <memory>
#include <vector>

#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "treasure_hunt_autonomy/move_to_executor.hpp"
#include "treasure_hunt_autonomy/oracle_executors.hpp"
#include "treasure_hunt_autonomy/search_marker_executor.hpp"

int main(int argc, char ** argv)
{
  using namespace treasure_hunt_autonomy;  // NOLINT(build/namespaces)
  rclcpp::init(argc, argv);

  const std::vector<plansys2::ActionExecutorClient::Ptr> actions = {
    std::make_shared<MoveToExecutor>(),
    std::make_shared<SearchMarkerExecutor>(),
    std::make_shared<ReadClueExecutor>(),
    std::make_shared<PickKeyExecutor>(),
    std::make_shared<ClaimTreasureExecutor>(),
  };

  rclcpp::executors::MultiThreadedExecutor executor;
  for (const auto & action : actions) {
    // Each node is named after the PDDL action it executes.
    action->set_parameter(rclcpp::Parameter("action_name", action->get_name()));
    action->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
    executor.add_node(action->get_node_base_interface());
  }
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
