// Converts a disparity image into a depth image, which stereo_image_proc does not offer.
//
//   in:   disparity  stereo_msgs/DisparityImage
//   out:  depth      sensor_msgs/Image, 32FC1: distance along the optical axis in metres
//
// As REP 118 prescribes, NaN marks pixels without a measurement and +infinity
// marks objects beyond max_depth.
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "stereo_msgs/msg/disparity_image.hpp"

namespace stereo_depth
{

class DepthImageNode : public rclcpp::Node
{
public:
  explicit DepthImageNode(const rclcpp::NodeOptions & options)
  : Node("depth_image_node", options),
    max_depth_(static_cast<float>(declare_parameter("max_depth", 10.0)))
  {
    // Subscribe only while someone needs depth, so that nothing is computed in vain.
    rclcpp::PublisherOptions publisher_options;
    publisher_options.event_callbacks.matched_callback =
      [this](rclcpp::MatchedInfo & info) {
        if (info.current_count == 0) {
          subscription_.reset();
        } else if (!subscription_) {
          subscription_ = create_subscription<stereo_msgs::msg::DisparityImage>(
            "disparity", rclcpp::SensorDataQoS(),
            [this](stereo_msgs::msg::DisparityImage::ConstSharedPtr message) {convert(*message);});
        }
      };
    publisher_ = create_publisher<sensor_msgs::msg::Image>("depth", rclcpp::QoS(5), publisher_options);
  }

private:
  void convert(const stereo_msgs::msg::DisparityImage & disparity)
  {
    const auto & input = disparity.image;
    const size_t row_size = input.width * sizeof(float);
    if (input.encoding != sensor_msgs::image_encodings::TYPE_32FC1 ||
      input.step < row_size || input.data.size() < static_cast<size_t>(input.step) * input.height)
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Expected a complete 32FC1 disparity image, got %s",
        input.encoding.c_str());
      return;
    }

    auto depth = std::make_unique<sensor_msgs::msg::Image>();
    depth->header = disparity.header;
    depth->height = input.height;
    depth->width = input.width;
    depth->encoding = input.encoding;
    depth->is_bigendian = input.is_bigendian;
    depth->step = static_cast<uint32_t>(row_size);
    depth->data.resize(row_size * input.height);

    const float focal_times_baseline = disparity.f * disparity.t;
    for (size_t row = 0; row < input.height; ++row) {
      const uint8_t * source = &input.data[row * input.step];
      uint8_t * target = &depth->data[row * row_size];
      for (size_t column = 0; column < input.width; ++column) {
        float value;
        std::memcpy(&value, source + column * sizeof(float), sizeof(float));
        value = to_depth(value, disparity.min_disparity, focal_times_baseline);
        std::memcpy(target + column * sizeof(float), &value, sizeof(float));
      }
    }
    publisher_->publish(std::move(depth));
  }

  float to_depth(float disparity, float min_disparity, float focal_times_baseline) const
  {
    // The matcher marks pixels without a match with a value below the search range.
    if (!(disparity >= min_disparity) || disparity < 0.0F) {
      return std::numeric_limits<float>::quiet_NaN();
    }
    const float depth = focal_times_baseline / disparity;       // infinite for zero disparity
    return depth <= max_depth_ ? depth : std::numeric_limits<float>::infinity();
  }

  const float max_depth_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::Subscription<stereo_msgs::msg::DisparityImage>::SharedPtr subscription_;
};

}  // namespace stereo_depth

RCLCPP_COMPONENTS_REGISTER_NODE(stereo_depth::DepthImageNode)
