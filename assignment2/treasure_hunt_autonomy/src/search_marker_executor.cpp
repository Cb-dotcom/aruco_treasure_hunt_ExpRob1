#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/image.hpp"
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include "cv_bridge/cv_bridge.hpp"  // Jazzy
#else
#include "cv_bridge/cv_bridge.h"  // Humble
#endif
#include "opencv2/aruco.hpp"
#include "opencv2/imgproc.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"

using namespace std::chrono_literals;

class SearchMarkerExecutor : public plansys2::ActionExecutorClient
{
public:
  SearchMarkerExecutor()
  : plansys2::ActionExecutorClient("search_marker_executor")
  {
    marker_ids_ = {
      {"a", 1},
      {"b", 2},
      {"c", 3},
      {"d", 4}
    };

    dictionary_ = cv::aruco::getPredefinedDictionary(
      cv::aruco::DICT_ARUCO_ORIGINAL);

    detector_parameters_ =
      cv::aruco::DetectorParameters::create();

    detected_marker_pub_ = create_publisher<std_msgs::msg::Int32>(
      "/treasure_hunt/detected_marker_id",
      rclcpp::QoS(1).reliable().transient_local());

    velocity_pub_ =
      create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image",
      rclcpp::SensorDataQoS(),
      std::bind(
        &SearchMarkerExecutor::image_callback,
        this,
        std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Marker search executor ready");
  }

private:
  void image_callback(
    const sensor_msgs::msg::Image::SharedPtr msg)
  {
    int expected = expected_id_.load();

    if (expected < 0 || found_.load()) {
      return;
    }

    try {
      auto cv_image = cv_bridge::toCvCopy(msg, "bgr8");

      cv::Mat gray;
      cv::cvtColor(
        cv_image->image, gray, cv::COLOR_BGR2GRAY);

      std::vector<int> ids;
      std::vector<std::vector<cv::Point2f>> corners;

      cv::aruco::detectMarkers(
        gray, dictionary_, corners, ids,
        detector_parameters_);

      for (int id : ids) {
        if (id == expected) {
          {
            std_msgs::msg::Int32 marker_message;
            marker_message.data = id;
            detected_marker_pub_->publish(marker_message);
          }
          found_.store(true);
          stop_robot();

          RCLCPP_INFO(
            get_logger(),
            "Detected expected ArUco marker %d", id);
          break;
        }
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Camera processing failed: %s", e.what());
    }
  }

  void do_work() override
  {
    if (!searching_) {
      const auto & args = get_arguments();

      // PDDL: search_marker ?r ?l
      if (args.size() != 2) {
        stop_robot();
        finish(false, 0.0, "Invalid action arguments");
        return;
      }

      auto location = marker_ids_.find(args[1]);

      if (location == marker_ids_.end()) {
        stop_robot();
        finish(false, 0.0, "Unknown marker location");
        return;
      }

      {
        std_msgs::msg::Int32 marker_message;
        marker_message.data = -1;
        detected_marker_pub_->publish(marker_message);
      }
      expected_id_.store(location->second);
      found_.store(false);
      start_time_ = std::chrono::steady_clock::now();
      searching_ = true;

      RCLCPP_INFO(
        get_logger(),
        "Searching at %s for marker ID %d",
        args[1].c_str(), location->second);
    }

    if (found_.load()) {
      stop_robot();
      expected_id_.store(-1);
      searching_ = false;
      finish(true, 1.0, "Expected ArUco marker detected");
      return;
    }

    double elapsed =
      std::chrono::duration<double>(
        std::chrono::steady_clock::now() -
        start_time_).count();

    if (elapsed > 35.0) {
      stop_robot();
      expected_id_.store(-1);
      searching_ = false;

      finish(false, 0.0, "Marker search timed out");
      return;
    }

    geometry_msgs::msg::Twist command;
    command.angular.z = 0.3;
    velocity_pub_->publish(command);

    send_feedback(
      static_cast<float>(
        std::min(elapsed / 35.0, 0.95)),
      "Rotating and searching for marker");
  }

  void stop_robot()
  {
    geometry_msgs::msg::Twist stop;
    velocity_pub_->publish(stop);
  }

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr detected_marker_pub_;
  std::map<std::string, int> marker_ids_;

  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters>
    detector_parameters_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr
    image_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr
    velocity_pub_;

  std::atomic<int> expected_id_{-1};
  std::atomic<bool> found_{false};

  bool searching_ = false;

  std::chrono::steady_clock::time_point start_time_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<SearchMarkerExecutor>();

  node->set_parameter(
    rclcpp::Parameter("action_name", "search_marker"));

  node->trigger_transition(
    lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}
