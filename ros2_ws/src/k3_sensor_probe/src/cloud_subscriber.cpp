#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <numeric>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using namespace std::chrono_literals;

class CloudSubscriber : public rclcpp::Node {
 public:
  CloudSubscriber() : Node("k3_cloud_subscriber") {
    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/k3_test/pointcloud", rclcpp::QoS(10).reliable(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
          receive(message);
        });
    report_timer_ = this->create_wall_timer(1s, [this]() { report(); });
    RCLCPP_INFO(this->get_logger(), "Subscriber ready");
  }

 private:
  void receive(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& message) {
    const auto received = this->now();
    const double latency_ms =
        (received - rclcpp::Time(message->header.stamp)).seconds() * 1000.0;
    latencies_ms_.push_back(latency_ms);
    total_bytes_ += message->data.size();
    ++received_;
  }

  void report() {
    if (received_ == 0) {
      RCLCPP_INFO(this->get_logger(), "RESULT received=0 bytes=0 mean_latency_ms=0");
      return;
    }
    const double mean_latency =
        std::accumulate(latencies_ms_.begin(), latencies_ms_.end(), 0.0) /
        static_cast<double>(latencies_ms_.size());
    RCLCPP_INFO(this->get_logger(),
                "RESULT received=%zu bytes=%zu mean_latency_ms=%.3f",
                received_, total_bytes_, mean_latency);
  }

  std::size_t received_{0};
  std::size_t total_bytes_{0};
  std::vector<double> latencies_ms_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr report_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudSubscriber>());
  rclcpp::shutdown();
  return 0;
}

