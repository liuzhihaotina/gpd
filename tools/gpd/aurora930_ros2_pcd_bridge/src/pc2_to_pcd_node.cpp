#include <chrono>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.hpp>
#include <opencv2/imgcodecs.hpp>

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;

class Pc2ToPcdNode : public rclcpp::Node {
 public:
  Pc2ToPcdNode() : Node("aurora930_pc2_to_pcd_node") {
    // I/O
    topic_name_ = this->declare_parameter<std::string>("topic_name", "/aurora/points2");
    output_dir_ = this->declare_parameter<std::string>("output_dir", "/ws/tools/gpd/aurora930_ros2_pcd_bridge/pcd");
    file_prefix_ = this->declare_parameter<std::string>("file_prefix", "aurora930");
    save_every_frame_ = this->declare_parameter<bool>("save_every_frame", true);
    auto_shutdown_ = this->declare_parameter<bool>("auto_shutdown", false);
    queue_size_ = this->declare_parameter<int>("queue_size", 10);
    save_raw_ = this->declare_parameter<bool>("save_raw", false);

    // RGB image capture (synced with each point cloud frame).
    save_image_ = this->declare_parameter<bool>("save_image", true);
    image_topic_ = this->declare_parameter<std::string>("image_topic", "/aurora/rgb/image_raw");

    // Post-processing master switch
    enable_filtering_ = this->declare_parameter<bool>("enable_filtering", true);

    // CropBox (workspace clipping). Default range roughly matches segment_object.py workspace.
    enable_crop_ = this->declare_parameter<bool>("enable_crop", true);
    crop_min_x_ = this->declare_parameter<double>("crop_min_x", -0.5);
    crop_max_x_ = this->declare_parameter<double>("crop_max_x", 0.5);
    crop_min_y_ = this->declare_parameter<double>("crop_min_y", -0.5);
    crop_max_y_ = this->declare_parameter<double>("crop_max_y", 0.5);
    crop_min_z_ = this->declare_parameter<double>("crop_min_z", 0.0);
    crop_max_z_ = this->declare_parameter<double>("crop_max_z", 1.5);

    // VoxelGrid downsample
    enable_voxel_ = this->declare_parameter<bool>("enable_voxel", true);
    voxel_leaf_ = this->declare_parameter<double>("voxel_leaf", 0.003);

    // Statistical Outlier Removal
    enable_sor_ = this->declare_parameter<bool>("enable_sor", true);
    sor_mean_k_ = this->declare_parameter<int>("sor_mean_k", 30);
    sor_stddev_ = this->declare_parameter<double>("sor_stddev", 1.0);

    // Radius Outlier Removal
    enable_ror_ = this->declare_parameter<bool>("enable_ror", false);
    ror_radius_ = this->declare_parameter<double>("ror_radius", 0.02);
    ror_min_neighbors_ = this->declare_parameter<int>("ror_min_neighbors", 8);

    // Planar (table) removal
    enable_plane_removal_ = this->declare_parameter<bool>("enable_plane_removal", false);
    plane_dist_thresh_ = this->declare_parameter<double>("plane_dist_thresh", 0.01);
    plane_max_iter_ = this->declare_parameter<int>("plane_max_iter", 100);

    std::filesystem::create_directories(output_dir_);

    RCLCPP_INFO(get_logger(), "Subscribing to topic: %s", topic_name_.c_str());
    RCLCPP_INFO(get_logger(), "Saving PCD to: %s", output_dir_.c_str());
    RCLCPP_INFO(get_logger(), "Post-processing filtering: %s",
                enable_filtering_ ? "ON" : "OFF");

    if (save_image_) {
      // NOTE: the Aurora930 driver stamps the point cloud with a broken time
      // base (~1000x smaller than the RGB image stamp), so message_filters
      // ApproximateTime pairing by header.stamp never matches. Instead we cache
      // the latest RGB frame and grab it when a cloud arrives. Both streams run
      // at ~15 Hz, so the newest photo is <70 ms from the cloud -- fine for
      // visual quality inspection.
      RCLCPP_INFO(get_logger(), "Also capturing RGB image from: %s (nearest-frame pairing)",
                  image_topic_.c_str());
      image_only_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
          image_topic_, rclcpp::QoS(queue_size_),
          [this](const sensor_msgs::msg::Image::SharedPtr img) {
            std::lock_guard<std::mutex> lock(image_mutex_);
            latest_image_ = img;
          });
      subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          topic_name_, rclcpp::QoS(queue_size_),
          std::bind(&Pc2ToPcdNode::callback, this, std::placeholders::_1));
    } else {
      subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          topic_name_, rclcpp::QoS(queue_size_),
          std::bind(&Pc2ToPcdNode::callback, this, std::placeholders::_1));
    }
  }

 private:
  // Cloud callback. When save_image is on, grabs the latest cached RGB frame.
  void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    sensor_msgs::msg::Image::ConstSharedPtr image;
    if (save_image_) {
      std::lock_guard<std::mutex> lock(image_mutex_);
      image = latest_image_;  // may be null until the first photo arrives
    }
    handleFrame(msg, image);
  }

  // Shared save logic. When image_msg is non-null, a matching PNG is written
  // next to the PCD using the point cloud's timestamp as basename.
  void handleFrame(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,
                   const sensor_msgs::msg::Image::ConstSharedPtr &image_msg) {
    CloudT::Ptr cloud(new CloudT);
    pcl::fromROSMsg(*msg, *cloud);

    if (cloud->empty()) {
      RCLCPP_WARN(get_logger(), "Received an empty point cloud, skip saving.");
      return;
    }

    const std::size_t raw_size = cloud->size();

    if (save_raw_) {
      saveCloud(*cloud, msg->header.stamp, "_raw");
    }

    if (enable_filtering_) {
      cloud = process(cloud);
      if (cloud->empty()) {
        RCLCPP_WARN(get_logger(),
                    "Filtered cloud is empty (raw %zu points); check filter params, skip saving.",
                    raw_size);
        return;
      }
    }

    if (saveCloud(*cloud, msg->header.stamp, "")) {
      bool image_ok = true;
      if (image_msg) {
        // Name the photo after the *cloud* stamp so viewer pairing is trivial.
        image_ok = saveImage(image_msg, msg->header.stamp);
      }
      const char *img_note = " (no image)";
      if (save_image_) {
        img_note = image_msg ? (image_ok ? " + photo" : " (photo FAILED)")
                             : " (waiting for first photo)";
      }
      RCLCPP_INFO(get_logger(), "Saved %zu points (raw %zu)%s.", cloud->size(), raw_size,
                  img_note);
      if (!save_every_frame_) {
        RCLCPP_INFO(get_logger(), "save_every_frame=false, shutting down after first save.");
        rclcpp::shutdown();
      }
    }
  }

  // Runs the configurable PCL post-processing pipeline.
  CloudT::Ptr process(const CloudT::Ptr &input) {
    CloudT::Ptr cloud(new CloudT(*input));

    // 1. Remove NaN / non-finite points.
    std::vector<int> nan_index;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, nan_index);

    // 2. Workspace clipping (CropBox).
    if (enable_crop_ && !cloud->empty()) {
      pcl::CropBox<PointT> crop;
      crop.setInputCloud(cloud);
      crop.setMin(Eigen::Vector4f(crop_min_x_, crop_min_y_, crop_min_z_, 1.0f));
      crop.setMax(Eigen::Vector4f(crop_max_x_, crop_max_y_, crop_max_z_, 1.0f));
      CloudT::Ptr out(new CloudT);
      crop.filter(*out);
      cloud = out;
    }

    // 3. VoxelGrid downsample.
    if (enable_voxel_ && !cloud->empty() && voxel_leaf_ > 0.0) {
      pcl::VoxelGrid<PointT> vg;
      vg.setInputCloud(cloud);
      const float leaf = static_cast<float>(voxel_leaf_);
      vg.setLeafSize(leaf, leaf, leaf);
      CloudT::Ptr out(new CloudT);
      vg.filter(*out);
      cloud = out;
    }

    // 4a. Statistical Outlier Removal.
    if (enable_sor_ && !cloud->empty()) {
      pcl::StatisticalOutlierRemoval<PointT> sor;
      sor.setInputCloud(cloud);
      sor.setMeanK(sor_mean_k_);
      sor.setStddevMulThresh(sor_stddev_);
      CloudT::Ptr out(new CloudT);
      sor.filter(*out);
      cloud = out;
    }

    // 4b. Radius Outlier Removal.
    if (enable_ror_ && !cloud->empty()) {
      pcl::RadiusOutlierRemoval<PointT> ror;
      ror.setInputCloud(cloud);
      ror.setRadiusSearch(ror_radius_);
      ror.setMinNeighborsInRadius(ror_min_neighbors_);
      CloudT::Ptr out(new CloudT);
      ror.filter(*out);
      cloud = out;
    }

    // 5. Planar (table) removal.
    if (enable_plane_removal_ && cloud->size() > 3) {
      pcl::ModelCoefficients::Ptr coeff(new pcl::ModelCoefficients);
      pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
      pcl::SACSegmentation<PointT> seg;
      seg.setOptimizeCoefficients(true);
      seg.setModelType(pcl::SACMODEL_PLANE);
      seg.setMethodType(pcl::SAC_RANSAC);
      seg.setMaxIterations(plane_max_iter_);
      seg.setDistanceThreshold(plane_dist_thresh_);
      seg.setInputCloud(cloud);
      seg.segment(*inliers, *coeff);
      if (!inliers->indices.empty()) {
        pcl::ExtractIndices<PointT> extract;
        extract.setInputCloud(cloud);
        extract.setIndices(inliers);
        extract.setNegative(true);  // keep everything except the plane
        CloudT::Ptr out(new CloudT);
        extract.filter(*out);
        cloud = out;
      }
    }

    return cloud;
  }

  bool saveCloud(const CloudT &cloud, const builtin_interfaces::msg::Time &stamp,
                 const std::string &suffix) {
    std::ostringstream filename;
    filename << output_dir_ << "/" << file_prefix_ << "_" << stamp.sec << "_"
             << std::setw(9) << std::setfill('0') << stamp.nanosec << suffix << ".pcd";
    const std::string path = filename.str();
    const int ret = pcl::io::savePCDFileBinary(path, cloud);
    if (ret != 0) {
      RCLCPP_ERROR(get_logger(), "Failed to save PCD: %s", path.c_str());
      return false;
    }
    return true;
  }

  // Writes the RGB frame as a PNG using the same timestamped basename as the
  // PCD, so <prefix>_<sec>_<nsec>.pcd pairs with <prefix>_<sec>_<nsec>.png.
  bool saveImage(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg,
                 const builtin_interfaces::msg::Time &stamp) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      // Driver publishes BGR888; bgr8 is OpenCV's native order for imwrite.
      cv_ptr = cv_bridge::toCvShare(image_msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge conversion failed: %s", e.what());
      return false;
    }

    std::ostringstream filename;
    filename << output_dir_ << "/" << file_prefix_ << "_" << stamp.sec << "_"
             << std::setw(9) << std::setfill('0') << stamp.nanosec << ".png";
    const std::string path = filename.str();
    if (!cv::imwrite(path, cv_ptr->image)) {
      RCLCPP_ERROR(get_logger(), "Failed to save PNG: %s", path.c_str());
      return false;
    }
    return true;
  }

  // I/O params
  std::string topic_name_;
  std::string output_dir_;
  std::string file_prefix_;
  bool save_every_frame_{true};
  bool auto_shutdown_{false};
  int queue_size_{10};
  bool save_raw_{false};

  // filter switches / params
  bool enable_filtering_{true};
  bool enable_crop_{true};
  double crop_min_x_{-0.5}, crop_max_x_{0.5};
  double crop_min_y_{-0.5}, crop_max_y_{0.5};
  double crop_min_z_{0.0}, crop_max_z_{1.5};
  bool enable_voxel_{true};
  double voxel_leaf_{0.003};
  bool enable_sor_{true};
  int sor_mean_k_{30};
  double sor_stddev_{1.0};
  bool enable_ror_{false};
  double ror_radius_{0.02};
  int ror_min_neighbors_{8};
  bool enable_plane_removal_{false};
  double plane_dist_thresh_{0.01};
  int plane_max_iter_{100};

  // RGB image capture
  bool save_image_{true};
  std::string image_topic_;

  // Point-cloud subscription (also used when save_image=true).
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;

  // Latest cached RGB frame, paired with each cloud by arrival (see setup note:
  // the driver's cloud timestamp is unreliable, so we can't sync by stamp).
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_only_sub_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_image_;
  std::mutex image_mutex_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Pc2ToPcdNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
