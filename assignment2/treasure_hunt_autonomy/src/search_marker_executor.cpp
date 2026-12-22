#include "treasure_hunt_autonomy/search_marker_executor.hpp"

#include <algorithm>
#include <string>

#include "lifecycle_msgs/msg/state.hpp"
#include "treasure_hunt_autonomy/locations.hpp"

namespace treasure_hunt_autonomy
{

SearchMarkerExecutor::SearchMarkerExecutor()
: plansys2::ActionExecutorClient("search_marker")
{
  const auto locations = load_locations(declare_parameter<std::string>("locations_file", ""));
  for (const auto & [name, waypoint] : locations) {
    marker_ids_[name] = declare_parameter<std::int64_t>("marker_ids." + name, -1);  // -1: none
  }
  angular_velocity_ = declare_parameter<double>("angular_velocity", 0.4);
  timeout_ = declare_parameter<double>("timeout_sec", 40.0);

  // rclcpp::create_publisher: plain publishers, not tied to the lifecycle state of the action.
  cmd_vel_pub_ = rclcpp::create_publisher<geometry_msgs::msg::Twist>(
    *this, declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel"), 10);
  detected_marker_pub_ = rclcpp::create_publisher<std_msgs::msg::Int32>(
    *this, declare_parameter<std::string>("detected_marker_topic", "/detected_marker"),
    rclcpp::QoS(1).transient_local());
  detections_sub_ = create_subscription<MarkerDetectionArray>(
    declare_parameter<std::string>("detections_topic", "/aruco/detections"), 10,
    [this](const MarkerDetectionArray::SharedPtr msg) {on_detections(*msg);});
}

plansys2::CallbackReturnT SearchMarkerExecutor::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  rotate(0.0);  // found, timed out or cancelled: always stop
  return ActionExecutorClient::on_deactivate(state);
}

void SearchMarkerExecutor::do_work()
{
  const double elapsed = (now() - get_start_time()).seconds();
  if (elapsed > timeout_) {
    RCLCPP_ERROR(get_logger(), "No marker found at %s", get_arguments().at(1).c_str());
    finish(false, 0.0, "marker not found");
    return;
  }
  rotate(angular_velocity_);
  send_feedback(static_cast<float>(elapsed / timeout_), "searching");
}

void SearchMarkerExecutor::on_detections(const MarkerDetectionArray & detections)
{
  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return;
  }
  const std::string & location = get_arguments().at(1);
  const auto expected = marker_ids_.find(location);
  const bool found = expected != marker_ids_.end() && std::any_of(
    detections.markers.begin(), detections.markers.end(),
    [&](const auto & marker) {return marker.id == expected->second;});
  if (!found) {
    return;
  }

  std_msgs::msg::Int32 detected;
  detected.data = static_cast<std::int32_t>(expected->second);
  detected_marker_pub_->publish(detected);
  RCLCPP_INFO(get_logger(), "Marker %d found at %s", detected.data, location.c_str());
  finish(true, 1.0, "marker found");
}

void SearchMarkerExecutor::rotate(double angular_velocity)
{
  geometry_msgs::msg::Twist cmd;
  cmd.angular.z = angular_velocity;
  cmd_vel_pub_->publish(cmd);
}

}  // namespace treasure_hunt_autonomy
