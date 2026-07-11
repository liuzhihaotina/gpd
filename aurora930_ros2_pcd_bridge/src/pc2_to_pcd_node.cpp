#include <chrono>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class Pc2ToPcdNode : public rclcpp::Node {
 public:
  Pc2ToPcdNode() : Node("aurora930_pc2_to_pcd_node") {
    topic_name_ = this->declare_parameter<std::string>("topic_name", "/aurora/points2");
    output_dir_ = this->declare_parameter<std::string>("output_dir", "/tmp/aurora930_pcd");
    file_prefix_ = this->declare_parameter<std::string>("file_prefix", "aurora930");
    save_every_frame_ = this->declare_parameter<bool>("save_every_frame", true);
    auto_shutdown_ = this->declare_parameter<bool>("auto_shutdown", false);
    queue_size_ = this->declare_parameter<int>("queue_size", 10);

    std::filesystem::create_directories(output_dir_);

    RCLCPP_INFO(get_logger(), "Subscribing to topic: %s", topic_name_.c_str());
    RCLCPP_INFO(get_logger(), "Saving PCD to: %s", output_dir_.c_str());

    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        topic_name_, rclcpp::QoS(queue_size_),
        std::bind(&Pc2ToPcdNode::callback, this, std::placeholders::_1));
  }

 private:
  void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    pcl::PointCloud<pcl::PointXYZRGB> cloud;
    pcl::fromROSMsg(*msg, cloud);

    if (cloud.empty()) {
      RCLCPP_WARN(get_logger(), "Received an empty point cloud, skip saving.");
      return;
    }

    const auto stamp = msg->header.stamp;
    std::ostringstream filename;
    filename << output_dir_ << "/" << file_prefix_ << "_"
             << stamp.sec << "_" << std::setw(9) << std::setfill('0') << stamp.nanosec << ".pcd";

    const std::string path = filename.str();
    const int ret = pcl::io::savePCDFileBinary(path, cloud);
    if (ret == 0) {
      RCLCPP_INFO(get_logger(), "Saved %zu points to %s", cloud.size(), path.c_str());
      if (!save_every_frame_) {
        RCLCPP_INFO(get_logger(), "save_every_frame=false, shutting down after first save.");
        rclcpp::shutdown();
      }
    } else {
      RCLCPP_ERROR(get_logger(), "Failed to save PCD: %s", path.c_str());
    }
  }

  std::string topic_name_;
  std::string output_dir_;
  std::string file_prefix_;
  bool save_every_frame_{true};
  bool auto_shutdown_{false};
  int queue_size_{10};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Pc2ToPcdNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
