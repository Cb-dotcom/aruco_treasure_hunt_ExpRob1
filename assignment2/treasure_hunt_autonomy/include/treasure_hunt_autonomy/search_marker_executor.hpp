#ifndef TREASURE_HUNT_AUTONOMY__SEARCH_MARKER_EXECUTOR_HPP_
#define TREASURE_HUNT_AUTONOMY__SEARCH_MARKER_EXECUTOR_HPP_

#include <cstdint>
#include <map>
#include <string>

#include "aruco_hunt_interfaces/msg/marker_detection_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

namespace treasure_hunt_autonomy
{

/// (search_marker ?r ?l): rotates in place until the marker of ?l is detected, then stores its id
/// on a latched topic for the oracle actions.
class SearchMarkerExecutor : public plansys2::ActionExecutorClient
{
public:
  SearchMarkerExecutor();

private:
  using MarkerDetectionArray = aruco_hunt_interfaces::msg::MarkerDetectionArray;

  plansys2::CallbackReturnT on_deactivate(const rclcpp_lifecycle::State & state) override;
  void do_work() override;
  void on_detections(const MarkerDetectionArray & detections);
  void rotate(double angular_velocity);

  std::map<std::string, std::int64_t> marker_ids_;  // location -> id of its marker
  double angular_velocity_;
  double timeout_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr detected_marker_pub_;
  rclcpp::Subscription<MarkerDetectionArray>::SharedPtr detections_sub_;
};

}  // namespace treasure_hunt_autonomy

#endif  // TREASURE_HUNT_AUTONOMY__SEARCH_MARKER_EXECUTOR_HPP_
