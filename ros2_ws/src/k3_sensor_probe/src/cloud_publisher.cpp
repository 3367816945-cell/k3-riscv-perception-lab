#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

using namespace std::chrono_literals;

class CloudPublisher : public rclcpp::Node {
 public:
  CloudPublisher() : Node("k3_cloud_publisher") {
    points_ = static_cast<std::size_t>(
        this->declare_parameter<std::int64_t>("points", 64000));
    hz_ = this->declare_parameter<double>("hz", 10.0);
    duration_s_ = this->declare_parameter<double>("duration_s", 7.0);

    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/k3_test/pointcloud", rclcpp::QoS(10).reliable());
    const auto period = std::chrono::duration<double>(1.0 / hz_);
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { publish_cloud(); });
    start_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(this->get_logger(),
                "Publishing %zu points at %.1f Hz for %.1f seconds",
                points_, hz_, duration_s_);
  }

 private:
  void publish_cloud() {
    const auto elapsed = std::chrono::duration<double>(
                             std::chrono::steady_clock::now() - start_)
                             .count();
    if (elapsed >= duration_s_) {
      RCLCPP_INFO(this->get_logger(), "RESULT sent=%zu", sequence_);
      rclcpp::shutdown();
      return;
    }

    sensor_msgs::msg::PointCloud2 message;
    message.header.stamp = this->now();
    message.header.frame_id = "base_link";
    message.height = 1;
    message.width = static_cast<std::uint32_t>(points_);
    message.is_bigendian = false;
    message.is_dense = true;
    message.point_step = 16;
    message.row_step = message.width * message.point_step;
    message.data.resize(message.row_step);

    const auto field = [](const std::string& name, std::uint32_t offset) {
      sensor_msgs::msg::PointField result;
      result.name = name;
      result.offset = offset;
      result.datatype = sensor_msgs::msg::PointField::FLOAT32;
      result.count = 1;
      return result;
    };
    message.fields = {field("x", 0), field("y", 4), field("z", 8),
                      field("intensity", 12)};

    for (std::size_t index = 0; index < points_; ++index) {
      const float phase = static_cast<float>(index) * 0.0001F + sequence_ * 0.01F;
      const float values[4] = {
          std::cos(phase) * 20.0F,
          std::sin(phase) * 20.0F,
          std::sin(phase * 0.37F),
          static_cast<float>(index % 256U),
      };
      std::memcpy(message.data.data() + index * 16, values, sizeof(values));
    }
    publisher_->publish(message);
    ++sequence_;
  }

  std::size_t points_{64000};
  double hz_{10.0};
  double duration_s_{7.0};
  std::size_t sequence_{0};
  std::chrono::steady_clock::time_point start_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudPublisher>());
  rclcpp::shutdown();
  return 0;
}

