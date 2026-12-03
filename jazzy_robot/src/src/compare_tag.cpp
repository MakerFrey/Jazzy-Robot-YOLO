#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

#include "apriltag_msgs/msg/april_tag_detection_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace {
using Image = sensor_msgs::msg::Image;
using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
using Point = geometry_msgs::msg::PointStamped;
using Clock = std::chrono::steady_clock;
constexpr double kMissing = std::numeric_limits<double>::quiet_NaN();

/// Camera dimensions & detection results for image timestamp.
struct Frame {
  Clock::time_point queued{Clock::now()};
  builtin_interfaces::msg::Time stamp;
  unsigned width = 0, height = 0;
  bool tag_processed = false, yolo_processed = false;
  double tag_u = kMissing, tag_v = kMissing;
  double yolo_x = kMissing, yolo_y = kMissing;
};

/// Joins detections from the same camera frame and records their pixel offsets.
class Comparison : public rclcpp::Node {
 public:
  Comparison() : Node("comparison_logger"), tf_(get_clock()), listener_(tf_) {
    tag_id_ = declare_parameter("target_tag_id", 4);
    tag_frame_ = declare_parameter("target_tag_frame", "tag_4");
    const auto path =
        declare_parameter("output_csv", "jazzy_robot/logger/logs.csv");
    output_.open(path);
    if (!output_) {
      throw std::runtime_error("Could not open CSV at " + path);
    }
    output_ << "stamp_ns,tag_processed,tag_hit,yolo_processed,yolo_hit,range_m,"
               "tag_u_px,tag_v_px,yolo_u_px,yolo_v_px,du_px,dv_px\n";
    output_ << std::setprecision(10);
    image_sub_ = create_subscription<Image>(
        "/camera/image_raw", rclcpp::SensorDataQoS(),
        [this](Image::ConstSharedPtr image) {
          if (auto* sample = GetFrame(image->header.stamp)) {
            sample->width = image->width;
            sample->height = image->height;
          }
        });
    tag_sub_ = create_subscription<Tags>(
        "/detections", 20, [this](Tags::ConstSharedPtr tags) {
          if (auto* sample = GetFrame(tags->header.stamp)) {
            sample->tag_processed = true;
            for (const auto& tag : tags->detections) {
              if (tag.id == tag_id_) {
                sample->tag_u = tag.centre.x;
                sample->tag_v = tag.centre.y;
                break;
              }
            }
          }
        });
    yolo_sub_ = create_subscription<Point>(
        "/yolo/frame_centroid", 20, [this](Point::ConstSharedPtr point) {
          if (auto* sample = GetFrame(point->header.stamp)) {
            sample->yolo_processed = true;
            sample->yolo_x = point->point.x;
            sample->yolo_y = point->point.y;
          }
        });
    timer_ =
        create_wall_timer(std::chrono::milliseconds(200), [this] { Flush(); });
  }

  ~Comparison() override { Flush(true); }

 private:
  /// Finds or creates the record for a stamp, unless already written.
  Frame* GetFrame(const builtin_interfaces::msg::Time& stamp) {
    const auto key = rclcpp::Time(stamp).nanoseconds();
    if (key <= last_written_) {
      return nullptr;
    }
    auto& sample = frames_[key];
    sample.stamp = stamp;
    return &sample;
  }

  void Flush(bool all = false) {
    while (!frames_.empty()) {
      const auto it = frames_.begin();
      const auto& sample = it->second;
      // Leave time for late detector callbacks and bound the pending frame
      // count.
      if (!all && Clock::now() - sample.queued < std::chrono::seconds(3) &&
          frames_.size() < 180) {
        break;
      }
      const bool tag_hit = std::isfinite(sample.tag_u);
      const bool yolo_hit = std::isfinite(sample.yolo_x);
      double range = kMissing;
      if (tag_hit && !all) {
        try {
          const auto transform = tf_.lookupTransform(
              "base_link", tag_frame_, rclcpp::Time(sample.stamp));
          range = std::hypot(transform.transform.translation.x,
                             transform.transform.translation.y);
        } catch (const tf2::TransformException&) {
          // The detection remains a valid image measurement without its TF.
        }
      }
      // Convert the normalized YOLO center back to the original image pixels.
      const double u = yolo_hit && sample.width
                           ? sample.width * (1.0 - sample.yolo_x) / 2.0
                           : kMissing;
      const double v = yolo_hit && sample.height
                           ? sample.height * (1.0 - sample.yolo_y) / 2.0
                           : kMissing;
      if (sample.width && sample.height) {
        output_ << it->first << ',' << sample.tag_processed << ',' << tag_hit
                << ',' << sample.yolo_processed << ',' << yolo_hit << ','
                << range << ',' << sample.tag_u << ',' << sample.tag_v << ','
                << u << ',' << v << ',' << u - sample.tag_u << ','
                << v - sample.tag_v << '\n';
      }
      last_written_ = it->first;
      frames_.erase(it);
    }
    output_.flush();
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  int tag_id_;
  std::string tag_frame_;
  std::ofstream output_;
  std::map<std::int64_t, Frame> frames_;
  std::int64_t last_written_ = -1;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  rclcpp::Subscription<Tags>::SharedPtr tag_sub_;
  rclcpp::Subscription<Point>::SharedPtr yolo_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Comparison>());
  rclcpp::shutdown();
}
