#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "apriltag_msgs/msg/april_tag_detection_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "jazzy_robot/pid.hpp"

namespace {
using TagArray = apriltag_msgs::msg::AprilTagDetectionArray;
using Point = geometry_msgs::msg::PointStamped;
using Twist = geometry_msgs::msg::TwistStamped;
using Scalar = std_msgs::msg::Float64;

/// Converts observations into velocity commands.
class Approach : public rclcpp::Node {
 public:
  Approach() : Node("pid_approach_node"), tf_(get_clock()), listener_(tf_) {
    declare_parameter("mode", "apriltag");
    declare_parameter("target_tag_id", 0);
    declare_parameter("target_tag_frame", "tag_0");
    declare_parameter("target_distance", 0.80);
    declare_parameter("yolo_target_height", 0.55);
    declare_parameter("search_when_lost", false);
    declare_parameter("search_ang_vel", 0.35);
    declare_parameter("detection_timeout", 0.6);
    declare_parameter("kp_ang", 1.50);
    declare_parameter("ki_ang", 0.02);
    declare_parameter("kd_ang", 0.25);
    declare_parameter("kp_lin", 0.45);
    declare_parameter("ki_lin", 0.01);
    declare_parameter("kd_lin", 0.08);
    declare_parameter("max_ang_vel", 1.2);
    declare_parameter("max_lin_vel", 0.35);

    tags_sub_ = create_subscription<TagArray>(
        "/detections", 10,
        [this](TagArray::ConstSharedPtr msg) { tags_ = msg; });
    yolo_sub_ = create_subscription<Point>(
        "/yolo/frame_centroid", 10,
        [this](Point::ConstSharedPtr msg) { yolo_ = msg; });
    cmd_pub_ = create_publisher<Twist>("/diff_drive_controller/cmd_vel", 10);
    angle_pub_ = create_publisher<Scalar>("/pid/angular_error", 10);
    range_pub_ = create_publisher<Scalar>("/pid/linear_error", 10);
    timer_ =
        rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(50),
                             [this] { Control(); });
  }

 private:
  bool IsFresh(const builtin_interfaces::msg::Time& stamp,
               const rclcpp::Time& now) const {
    const auto age =
        (now - rclcpp::Time(stamp, now.get_clock_type())).seconds();
    return age >= 0.0 && age <= get_parameter("detection_timeout").as_double();
  }

  jazzy_robot::Gains ReadGains(const std::string& axis) const {
    return {get_parameter("kp_" + axis).as_double(),
            get_parameter("ki_" + axis).as_double(),
            get_parameter("kd_" + axis).as_double(),
            std::max(0.0, get_parameter("max_" + axis + "_vel").as_double())};
  }

  /// Bearing in radians & range error in meters. Usable when function returns true.
  bool GetTagErrors(const rclcpp::Time& now, double& angle, double& distance) {
    if (!tags_ || !IsFresh(tags_->header.stamp, now)) {
      return false;
    }
    const auto id = get_parameter("target_tag_id").as_int();
    const auto& detections = tags_->detections;
    if (std::none_of(detections.begin(), detections.end(),
                     [id](const auto& tag) { return tag.id == id; })) {
      return false;
    }
    try {
      // Use pose at image capture time to correspond to the detection.
      const auto transform = tf_.lookupTransform(
          "base_link", get_parameter("target_tag_frame").as_string(),
          rclcpp::Time(tags_->header.stamp, now.get_clock_type()));
      const auto& p = transform.transform.translation;
      angle = std::atan2(p.y, p.x);
      distance =
          std::hypot(p.x, p.y) - get_parameter("target_distance").as_double();
      return std::isfinite(angle) && std::isfinite(distance);
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  void Control() {
    const auto now = get_clock()->now();
    const double dt = (now - previous_).seconds();
    previous_ = now;
    if (now.nanoseconds() == 0) {
      return;
    }

    Twist command;
    command.header.stamp = now;
    command.header.frame_id = "base_link";

    const auto mode = get_parameter("mode").as_string();
    const auto target =
        std::make_pair(get_parameter("target_tag_id").as_int(),
                       get_parameter("target_tag_frame").as_string());
    // Clear controller history.
    if (mode != last_mode_ || target != last_target_ || dt <= 0.0 || dt > 1.0) {
      angular_.Reset();
      linear_.Reset();
      last_mode_ = mode;
      last_target_ = target;
      cmd_pub_->publish(command);
      return;
    }

    double angle = 0.0;
    double distance = 0.0;
    bool found = false;
    if (mode == "apriltag") {
      found = GetTagErrors(now, angle, distance);
    } else if (mode == "yolo" && yolo_ && IsFresh(yolo_->header.stamp, now)) {
      // Image offset: box height ratio are proxies for heading & range.
      angle = yolo_->point.x;
      distance =
          get_parameter("yolo_target_height").as_double() - yolo_->point.z;
      found = std::isfinite(angle) && std::isfinite(distance);
    }

    // Command zero velocity on target loss unless searchenabled.
    if (!found) {
      angular_.Reset();
      linear_.Reset();
      if ((mode == "apriltag" || mode == "yolo") &&
          get_parameter("search_when_lost").as_bool()) {
        const double limit = ReadGains("ang").limit;
        command.twist.angular.z = std::clamp(
            get_parameter("search_ang_vel").as_double(), -limit, limit);
      }
    } else {
      Scalar sample;
      sample.data = angle;
      angle_pub_->publish(sample);
      sample.data = distance;
      range_pub_->publish(sample);
      const double angle_tolerance = mode == "apriltag" ? 0.02 : 0.03;
      if (std::abs(angle) < angle_tolerance && std::abs(distance) < 0.02) {
        angular_.Reset();
        linear_.Reset();
      } else {
        // Reduce forward motion while the robot turn toward to target.
        const double forward_scale = mode == "apriltag"
                                         ? std::max(0.0, std::cos(angle))
                                         : std::max(0.0, 1.0 - std::abs(angle));
        command.twist.linear.x =
            linear_.Update(distance, dt, ReadGains("lin")) * forward_scale;
        command.twist.angular.z = angular_.Update(angle, dt, ReadGains("ang"));
      }
    }
    cmd_pub_->publish(command);
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  jazzy_robot::Pid angular_, linear_;
  rclcpp::Time previous_{0, 0, RCL_ROS_TIME};
  std::string last_mode_;
  std::pair<std::int64_t, std::string> last_target_;
  TagArray::ConstSharedPtr tags_;
  Point::ConstSharedPtr yolo_;
  rclcpp::Subscription<TagArray>::SharedPtr tags_sub_;
  rclcpp::Subscription<Point>::SharedPtr yolo_sub_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<Scalar>::SharedPtr angle_pub_, range_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Approach>());
  rclcpp::shutdown();
}
