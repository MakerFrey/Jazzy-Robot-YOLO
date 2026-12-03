#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include "opencv2/dnn.hpp"
#include "opencv2/imgproc.hpp"
#include "torch/script.h"
#include "torch/types.h"

#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace {
using Image = sensor_msgs::msg::Image;
using Point = geometry_msgs::msg::PointStamped;
constexpr int kInputSide = 640;
constexpr int kCocoClasses = 80;

/// Publishes a YOLO centroid & annotated camera image for selected class.
class Centroid : public rclcpp::Node {
 public:
  Centroid() : Node("yolo_centroid_node") {
    const auto model_path =
        declare_parameter("model", "jazzy_robot/YOLO/yolo11n.torchscript");
    declare_parameter("target_class_id", 10);  // fire hydrant
    declare_parameter("conf_threshold", 0.35);
    model_ = torch::jit::load(model_path, torch::kCPU);
    model_.eval();
    image_pub_ = create_publisher<Image>("/yolo/image_annotated", 10);
    hit_pub_ = create_publisher<Point>("/yolo/target_centroid", 10);
    frame_pub_ = create_publisher<Point>("/yolo/frame_centroid", 10);
    input_ = create_subscription<Image>(
        "/camera/image_raw", rclcpp::SensorDataQoS().keep_last(1),
        [this](Image::ConstSharedPtr image) {
          try {
            Process(image);
          } catch (const std::exception& error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000, "%s",
                                  error.what());
          }
        });
  }

 private:
  void Process(const Image::ConstSharedPtr& image) {
    torch::NoGradGuard guard;
    auto output_image = cv_bridge::toCvCopy(image, "bgr8");
    auto& bgr = output_image->image;
    // Preserve aspect ratio & pad resized image to model input size.
    const double scale = std::min(static_cast<double>(kInputSide) / bgr.cols,
                                  static_cast<double>(kInputSide) / bgr.rows);
    const int width = std::lround(bgr.cols * scale);
    const int height = std::lround(bgr.rows * scale);
    const int left = (kInputSide - width) / 2;
    const int top = (kInputSide - height) / 2;
    cv::Mat rgb;
    cv::resize(bgr, rgb, {width, height});
    cv::cvtColor(rgb, rgb, cv::COLOR_BGR2RGB);
    cv::copyMakeBorder(rgb, rgb, top, kInputSide - height - top, left,
                       kInputSide - width - left, cv::BORDER_CONSTANT,
                       cv::Scalar(114, 114, 114));

    // Convert RGB bytes to normalized channel-first floats.
    auto tensor = torch::from_blob(rgb.data, {1, kInputSide, kInputSide, 3},
                                   torch::kUInt8);
    tensor = tensor.permute({0, 3, 1, 2})
                 .to(torch::kFloat32)
                 .div_(255.0)
                 .contiguous();
    const auto result = model_.forward({tensor}).toTensor().contiguous();
    if (result.dim() != 3 || result.size(0) != 1 ||
        result.size(1) != 4 + kCocoClasses) {
      throw std::runtime_error(
          "Expected raw YOLO11 COCO output [1,84,N]; export without NMS.");
    }

    const auto predictions = result.accessor<float, 3>();
    const auto target = get_parameter("target_class_id").as_int();
    const auto threshold = get_parameter("conf_threshold").as_double();
    if (target < 0 || target >= kCocoClasses || threshold < 0.0 ||
        threshold > 1.0) {
      throw std::runtime_error(
          "Set a COCO class ID from 0 to 79 and a threshold from 0 to 1.");
    }
    std::vector<cv::Rect2d> boxes;
    std::vector<float> scores;
    for (std::int64_t i = 0; i < result.size(2); ++i) {
      const auto score = predictions[0][4 + target][i];
      if (score < threshold) {
        continue;
      }
      int best_class = 0;
      for (int c = 1; c < kCocoClasses; ++c) {
        if (predictions[0][4 + c][i] > predictions[0][4 + best_class][i]) {
          best_class = c;
        }
      }
      if (best_class != target) {
        continue;
      }
      const auto cx = predictions[0][0][i], cy = predictions[0][1][i];
      const auto bw = predictions[0][2][i], bh = predictions[0][3][i];
      const double x1 =
          std::clamp((cx - bw / 2.0 - left) / scale, 0.0, double(bgr.cols));
      const double y1 =
          std::clamp((cy - bh / 2.0 - top) / scale, 0.0, double(bgr.rows));
      const double x2 =
          std::clamp((cx + bw / 2.0 - left) / scale, 0.0, double(bgr.cols));
      const double y2 =
          std::clamp((cy + bh / 2.0 - top) / scale, 0.0, double(bgr.rows));
      if (x2 > x1 && y2 > y1) {
        boxes.emplace_back(x1, y1, x2 - x1, y2 - y1);
        scores.push_back(score);
      }
    }

    std::vector<int> retained;
    cv::dnn::NMSBoxes(boxes, scores, threshold, 0.45f, retained);
    Point point;
    point.header = image->header;
    point.point.x = point.point.y = point.point.z =
        std::numeric_limits<double>::quiet_NaN();
    double largest = 0.0;
    const cv::Scalar detection_blue(255, 0, 0);  // Blue, also OpenCV uses BGR.
    for (const auto i : retained) {
      const auto& box = boxes[i];
      const double x = box.x + box.width / 2.0, y = box.y + box.height / 2.0;
      cv::rectangle(bgr, box, detection_blue, 2);
      cv::drawMarker(bgr, {cvRound(x), cvRound(y)}, {0, 0, 255});
      cv::putText(
          bgr,
          cv::format("class %ld %.2f (%.0f, %.0f)", target, scores[i], x, y),
          {cvRound(box.x), std::max(15, cvRound(box.y) - 4)},
          cv::FONT_HERSHEY_SIMPLEX, 0.5, detection_blue, 1);
      if (box.area() > largest) {
        largest = box.area();
        point.point.x = 1.0 - 2.0 * x / bgr.cols;
        point.point.y = 1.0 - 2.0 * y / bgr.rows;
        point.point.z = box.height / bgr.rows;
      }
    }
    // Publish NaNs on a miss to distinguish processed frames from skipped ones.
    frame_pub_->publish(point);
    if (largest > 0.0) {
      hit_pub_->publish(point);
    }
    image_pub_->publish(*output_image->toImageMsg());
  }

  torch::jit::Module model_;
  rclcpp::Subscription<Image>::SharedPtr input_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Publisher<Point>::SharedPtr hit_pub_, frame_pub_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Centroid>());
  rclcpp::shutdown();
}
