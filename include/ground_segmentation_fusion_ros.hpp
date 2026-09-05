#ifndef GROUND_SEGMENTATION_FUSION_ROS_HPP_
#define GROUND_SEGMENTATION_FUSION_ROS_HPP_

/******************************************************************************
 * Ground Segmentation + Obstacle Detection — Fusion Node
 * 
 * الگوریتم‌ها: csf / gem / gpf
 * خروجی‌های obstacle:
 *   /obstacle_markers  ← جعبه‌های ۳D در RViz2
 *   /obstacle_poses    ← مرکز هر مانع
 ******************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/common.h>
#include <pcl/common/centroid.h>
#include <mutex>

#include "ground_segmentation.hpp"

using PointT = pcl::PointXYZ;

struct FusionSegmentationOutput {
    pcl::PointCloud<PointT>::Ptr ground;
    pcl::PointCloud<PointT>::Ptr obstacle;
    FusionSegmentationOutput() {
        ground   = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
        obstacle = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);
    }
};

// ============================================================
//  Plugin Interface
// ============================================================
class FusionAlgorithmPlugin {
public:
    virtual ~FusionAlgorithmPlugin() = default;
    virtual std::string getName() const = 0;
    virtual void declareParameters(rclcpp::Node* node) = 0;
    virtual void fetchParameters(rclcpp::Node* node) = 0;
    virtual void process(const pcl::PointCloud<PointT>::Ptr& input,
                         FusionSegmentationOutput& output) = 0;
};

class CSFFusionPlugin : public FusionAlgorithmPlugin {
public:
    std::string getName() const override { return "csf"; }
    void declareParameters(rclcpp::Node* node) override;
    void fetchParameters(rclcpp::Node* node) override;
    void process(const pcl::PointCloud<PointT>::Ptr& input,
                 FusionSegmentationOutput& output) override;
private:
    GroundSegmentation seg_;
};

class GEMFusionPlugin : public FusionAlgorithmPlugin {
public:
    std::string getName() const override { return "gem"; }
    void declareParameters(rclcpp::Node* node) override;
    void fetchParameters(rclcpp::Node* node) override;
    void process(const pcl::PointCloud<PointT>::Ptr& input,
                 FusionSegmentationOutput& output) override;
private:
    GEMSegmentation seg_;
};

class GPFFusionPlugin : public FusionAlgorithmPlugin {
public:
    std::string getName() const override { return "gpf"; }
    void declareParameters(rclcpp::Node* node) override;
    void fetchParameters(rclcpp::Node* node) override;
    void process(const pcl::PointCloud<PointT>::Ptr& input,
                 FusionSegmentationOutput& output) override;
private:
    GPFSegmentation seg_;
};

// ============================================================
//  Fusion + Obstacle Detection Node
// ============================================================
class GroundSegmentationFusionNode : public rclcpp::Node {
public:
    GroundSegmentationFusionNode();

private:
    std::unique_ptr<FusionAlgorithmPlugin> createPlugin(const std::string& name);

    void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void depthCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void tryProcessFusion();

    // ── Obstacle Detection ───────────────────────────────────────────────
    void detectObstacles(const pcl::PointCloud<PointT>::Ptr& obstacle_cloud,
                         const std_msgs::msg::Header& header);

    pcl::PointCloud<PointT>::Ptr transformCloud(
        const sensor_msgs::msg::PointCloud2& msg,
        const std::string& source_frame,
        const std::string& target_frame);

    pcl::PointCloud<PointT>::Ptr voxelDownsample(
        const pcl::PointCloud<PointT>::Ptr& cloud, double leaf_size);

    void publishCloud(
        const std_msgs::msg::Header& header,
        const pcl::PointCloud<PointT>::Ptr& cloud,
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub);

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr depth_sub_;

    std::unique_ptr<FusionAlgorithmPlugin> algorithm_;
    std::string algorithm_name_;

    // ── Publishers ───────────────────────────────────────────────────────
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fused_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr algo_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr algo_obstacle_pub_;

    // ← جدید
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obstacle_markers_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr obstacle_poses_pub_;

    // ── Parameters ───────────────────────────────────────────────────────
    std::string lidar_topic_;
    std::string depth_topic_;
    std::string target_frame_;
    double lidar_voxel_leaf_;
    double depth_voxel_leaf_;
    double cluster_tolerance_;
    int    min_cluster_size_;
    int    max_cluster_size_;
    double max_obstacle_height_;
    double wall_aspect_ratio_;

    sensor_msgs::msg::PointCloud2::SharedPtr latest_lidar_msg_;
    sensor_msgs::msg::PointCloud2::SharedPtr latest_depth_msg_;
    std::mutex buffer_mutex_;
};

#endif // GROUND_SEGMENTATION_FUSION_ROS_HPP_
