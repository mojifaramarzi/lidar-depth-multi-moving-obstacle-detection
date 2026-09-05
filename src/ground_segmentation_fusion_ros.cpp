#include "ground_segmentation_fusion_ros.hpp"

// ╔══════════════════════════════════════════════════════════════╗
// ║  Plugin Implementations (CSF / GEM / GPF)                  ║
// ╚══════════════════════════════════════════════════════════════╝

void CSFFusionPlugin::declareParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->declare_parameter("csf.enable_csf",         p.enable_csf);
    node->declare_parameter("csf.enable_voxel",       p.enable_voxel);
    node->declare_parameter("csf.enable_passthrough", p.enable_passthrough);
    node->declare_parameter("csf.enable_outlier",     p.enable_outlier);
    node->declare_parameter("csf.enable_ransac1",     p.enable_ransac1);
    node->declare_parameter("csf.enable_ransac2",     p.enable_ransac2);
    node->declare_parameter("csf.cloth_resolution",    p.cloth_resolution);
    node->declare_parameter("csf.rigidness",           p.rigidness);
    node->declare_parameter("csf.time_step",           p.time_step);
    node->declare_parameter("csf.class_threshold",     p.class_threshold);
    node->declare_parameter("csf.iterations",          p.iterations);
    node->declare_parameter("csf.normal_k_search",     p.normal_k_search);
    node->declare_parameter("csf.normal_z_threshold",  p.normal_z_threshold);
    node->declare_parameter("csf.voxel_leaf_x",        p.voxel_leaf_x);
    node->declare_parameter("csf.voxel_leaf_y",        p.voxel_leaf_y);
    node->declare_parameter("csf.voxel_leaf_z",        p.voxel_leaf_z);
    node->declare_parameter("csf.passthrough_min_z",   p.passthrough_min_z);
    node->declare_parameter("csf.passthrough_max_z",   p.passthrough_max_z);
    node->declare_parameter("csf.radius_search",       p.radius_search);
    node->declare_parameter("csf.min_neighbors",       p.min_neighbors);
    node->declare_parameter("csf.ransac_max_iterations",     p.ransac_max_iterations);
    node->declare_parameter("csf.ransac_distance_threshold", p.ransac_distance_threshold);
    node->declare_parameter("csf.ransac_eps_angle_deg",      p.ransac_eps_angle_deg);
    node->declare_parameter("csf.ransac_inlier_threshold",   p.ransac_inlier_threshold);
}

void CSFFusionPlugin::fetchParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->get_parameter("csf.enable_csf",         p.enable_csf);
    node->get_parameter("csf.enable_voxel",       p.enable_voxel);
    node->get_parameter("csf.enable_passthrough", p.enable_passthrough);
    node->get_parameter("csf.enable_outlier",     p.enable_outlier);
    node->get_parameter("csf.enable_ransac1",     p.enable_ransac1);
    node->get_parameter("csf.enable_ransac2",     p.enable_ransac2);
    node->get_parameter("csf.cloth_resolution",    p.cloth_resolution);
    node->get_parameter("csf.rigidness",           p.rigidness);
    node->get_parameter("csf.time_step",           p.time_step);
    node->get_parameter("csf.class_threshold",     p.class_threshold);
    node->get_parameter("csf.iterations",          p.iterations);
    node->get_parameter("csf.normal_k_search",     p.normal_k_search);
    node->get_parameter("csf.normal_z_threshold",  p.normal_z_threshold);
    node->get_parameter("csf.voxel_leaf_x",        p.voxel_leaf_x);
    node->get_parameter("csf.voxel_leaf_y",        p.voxel_leaf_y);
    node->get_parameter("csf.voxel_leaf_z",        p.voxel_leaf_z);
    node->get_parameter("csf.passthrough_min_z",   p.passthrough_min_z);
    node->get_parameter("csf.passthrough_max_z",   p.passthrough_max_z);
    node->get_parameter("csf.radius_search",       p.radius_search);
    node->get_parameter("csf.min_neighbors",       p.min_neighbors);
    node->get_parameter("csf.ransac_max_iterations",     p.ransac_max_iterations);
    node->get_parameter("csf.ransac_distance_threshold", p.ransac_distance_threshold);
    node->get_parameter("csf.ransac_eps_angle_deg",      p.ransac_eps_angle_deg);
    node->get_parameter("csf.ransac_inlier_threshold",   p.ransac_inlier_threshold);
}

void CSFFusionPlugin::process(const pcl::PointCloud<PointT>::Ptr& input,
                              FusionSegmentationOutput& output)
{
    SegmentationOutput csf_out, ransac1_out, ransac2_out, final_out;
    seg_.process(input, csf_out, ransac1_out, ransac2_out, final_out);
    *output.ground   = *final_out.ground;
    *output.obstacle = *final_out.obstacle;
}

void GEMFusionPlugin::declareParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->declare_parameter("gem.lidar_height",       p.lidar_height);
    node->declare_parameter("gem.cell_size",          p.cell_size);
    node->declare_parameter("gem.th_ground",          p.th_ground);
    node->declare_parameter("gem.th_height_diff",     p.th_height_diff);
    node->declare_parameter("gem.min_cell_points",    p.min_cell_points);
    node->declare_parameter("gem.smooth_radius",      p.smooth_radius);
    node->declare_parameter("gem.normal_k_search",    p.normal_k_search);
    node->declare_parameter("gem.normal_z_threshold", p.normal_z_threshold);
    node->declare_parameter("gem.voxel_leaf_x",       p.voxel_leaf_x);
    node->declare_parameter("gem.voxel_leaf_y",       p.voxel_leaf_y);
    node->declare_parameter("gem.voxel_leaf_z",       p.voxel_leaf_z);
    node->declare_parameter("gem.passthrough_min_z",  p.passthrough_min_z);
    node->declare_parameter("gem.passthrough_max_z",  p.passthrough_max_z);
    node->declare_parameter("gem.radius_search",      p.radius_search);
    node->declare_parameter("gem.min_neighbors",      p.min_neighbors);
}

void GEMFusionPlugin::fetchParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->get_parameter("gem.lidar_height",       p.lidar_height);
    node->get_parameter("gem.cell_size",          p.cell_size);
    node->get_parameter("gem.th_ground",          p.th_ground);
    node->get_parameter("gem.th_height_diff",     p.th_height_diff);
    node->get_parameter("gem.min_cell_points",    p.min_cell_points);
    node->get_parameter("gem.smooth_radius",      p.smooth_radius);
    node->get_parameter("gem.normal_k_search",    p.normal_k_search);
    node->get_parameter("gem.normal_z_threshold", p.normal_z_threshold);
    node->get_parameter("gem.voxel_leaf_x",       p.voxel_leaf_x);
    node->get_parameter("gem.voxel_leaf_y",       p.voxel_leaf_y);
    node->get_parameter("gem.voxel_leaf_z",       p.voxel_leaf_z);
    node->get_parameter("gem.passthrough_min_z",  p.passthrough_min_z);
    node->get_parameter("gem.passthrough_max_z",  p.passthrough_max_z);
    node->get_parameter("gem.radius_search",      p.radius_search);
    node->get_parameter("gem.min_neighbors",      p.min_neighbors);
}

void GEMFusionPlugin::process(const pcl::PointCloud<PointT>::Ptr& input,
                              FusionSegmentationOutput& output)
{
    SegmentationOutput gem_out, final_out;
    seg_.process(input, gem_out, final_out);
    *output.ground   = *final_out.ground;
    *output.obstacle = *final_out.obstacle;
}

void GPFFusionPlugin::declareParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->declare_parameter("gpf.num_iter",           p.num_iter);
    node->declare_parameter("gpf.num_lpr",            p.num_lpr);
    node->declare_parameter("gpf.th_seeds",           p.th_seeds);
    node->declare_parameter("gpf.th_dist",            p.th_dist);
    node->declare_parameter("gpf.normal_k_search",    p.normal_k_search);
    node->declare_parameter("gpf.normal_z_threshold", p.normal_z_threshold);
    node->declare_parameter("gpf.voxel_leaf_x",       p.voxel_leaf_x);
    node->declare_parameter("gpf.voxel_leaf_y",       p.voxel_leaf_y);
    node->declare_parameter("gpf.voxel_leaf_z",       p.voxel_leaf_z);
    node->declare_parameter("gpf.passthrough_min_z",  p.passthrough_min_z);
    node->declare_parameter("gpf.passthrough_max_z",  p.passthrough_max_z);
    node->declare_parameter("gpf.radius_search",      p.radius_search);
    node->declare_parameter("gpf.min_neighbors",      p.min_neighbors);
}

void GPFFusionPlugin::fetchParameters(rclcpp::Node* node)
{
    auto& p = seg_.params;
    node->get_parameter("gpf.num_iter",           p.num_iter);
    node->get_parameter("gpf.num_lpr",            p.num_lpr);
    node->get_parameter("gpf.th_seeds",           p.th_seeds);
    node->get_parameter("gpf.th_dist",            p.th_dist);
    node->get_parameter("gpf.normal_k_search",    p.normal_k_search);
    node->get_parameter("gpf.normal_z_threshold", p.normal_z_threshold);
    node->get_parameter("gpf.voxel_leaf_x",       p.voxel_leaf_x);
    node->get_parameter("gpf.voxel_leaf_y",       p.voxel_leaf_y);
    node->get_parameter("gpf.voxel_leaf_z",       p.voxel_leaf_z);
    node->get_parameter("gpf.passthrough_min_z",  p.passthrough_min_z);
    node->get_parameter("gpf.passthrough_max_z",  p.passthrough_max_z);
    node->get_parameter("gpf.radius_search",      p.radius_search);
    node->get_parameter("gpf.min_neighbors",      p.min_neighbors);
}

void GPFFusionPlugin::process(const pcl::PointCloud<PointT>::Ptr& input,
                              FusionSegmentationOutput& output)
{
    SegmentationOutput gpf_out, final_out;
    seg_.process(input, gpf_out, final_out);
    *output.ground   = *final_out.ground;
    *output.obstacle = *final_out.obstacle;
}


// ╔══════════════════════════════════════════════════════════════╗
// ║  GroundSegmentationFusionNode + Obstacle Detection          ║
// ╚══════════════════════════════════════════════════════════════╝

GroundSegmentationFusionNode::GroundSegmentationFusionNode()
    : Node("ground_segmentation_fusion_node")
{
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    declare_parameter("algorithm",       std::string("csf"));
    declare_parameter("lidar_topic",     std::string("/rslidar_points"));
    declare_parameter("depth_topic",     std::string("/camera/camera/depth/color/points"));
    declare_parameter("target_frame",    std::string("base_link"));
    declare_parameter("lidar_voxel_leaf", 0.05);
    declare_parameter("depth_voxel_leaf", 0.05);

    // ← پارامترهای obstacle detection
    declare_parameter("cluster_tolerance",    0.30);
    declare_parameter("min_cluster_size",     20);
    declare_parameter("max_cluster_size",     50000);
    declare_parameter("max_obstacle_height",  1.50);   // [m] حداکثر ارتفاع مانع
    declare_parameter("wall_aspect_ratio",    3.00);   // حداکثر نسبت ارتفاع/عرض

    get_parameter("algorithm",       algorithm_name_);
    get_parameter("lidar_topic",     lidar_topic_);
    get_parameter("depth_topic",     depth_topic_);
    get_parameter("target_frame",    target_frame_);
    get_parameter("lidar_voxel_leaf", lidar_voxel_leaf_);
    get_parameter("depth_voxel_leaf", depth_voxel_leaf_);
    get_parameter("cluster_tolerance",    cluster_tolerance_);
    get_parameter("min_cluster_size",     min_cluster_size_);
    get_parameter("max_cluster_size",     max_cluster_size_);
    get_parameter("max_obstacle_height",  max_obstacle_height_);
    get_parameter("wall_aspect_ratio",    wall_aspect_ratio_);

    algorithm_ = createPlugin(algorithm_name_);
    if (!algorithm_) {
        RCLCPP_ERROR(get_logger(),
            "Algorithm '%s' invalid, falling back to csf.",
            algorithm_name_.c_str());
        algorithm_ = std::make_unique<CSFFusionPlugin>();
        algorithm_name_ = "csf";
    }
    algorithm_->declareParameters(this);
    algorithm_->fetchParameters(this);

    // ── Publishers ───────────────────────────────────────────────────────
    fused_pub_        = create_publisher<sensor_msgs::msg::PointCloud2>("/fused_cloud",        10);
    ground_pub_       = create_publisher<sensor_msgs::msg::PointCloud2>("/ground_cloud",       10);
    obstacle_pub_     = create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle_cloud",     10);
    algo_ground_pub_  = create_publisher<sensor_msgs::msg::PointCloud2>("/algo/ground",        10);
    algo_obstacle_pub_= create_publisher<sensor_msgs::msg::PointCloud2>("/algo/obstacle",      10);

    // ← جدید: obstacle detection publishers
    obstacle_markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/obstacle_markers", 10);
    obstacle_poses_pub_   = create_publisher<geometry_msgs::msg::PoseArray>("/obstacle_poses", 10);

    // ── Subscribers ──────────────────────────────────────────────────────
    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic_, rclcpp::QoS(10).reliable(),
        std::bind(&GroundSegmentationFusionNode::lidarCallback, this, std::placeholders::_1));

    depth_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        depth_topic_, rclcpp::QoS(10).reliable(),
        std::bind(&GroundSegmentationFusionNode::depthCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "================================================");
    RCLCPP_INFO(get_logger(), "  Ground Segmentation + Obstacle Detection");
    RCLCPP_INFO(get_logger(), "  Algorithm     : %s", algorithm_name_.c_str());
    RCLCPP_INFO(get_logger(), "  LiDAR topic   : %s", lidar_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  Depth topic   : %s", depth_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  Target frame  : %s", target_frame_.c_str());
    RCLCPP_INFO(get_logger(), "  Cluster tol   : %.2f m", cluster_tolerance_);
    RCLCPP_INFO(get_logger(), "  Max height    : %.2f m", max_obstacle_height_);
    RCLCPP_INFO(get_logger(), "  Wall ratio    : %.1f",   wall_aspect_ratio_);
    RCLCPP_INFO(get_logger(), "================================================");
}

std::unique_ptr<FusionAlgorithmPlugin> GroundSegmentationFusionNode::createPlugin(const std::string& name)
{
    if (name == "csf") return std::make_unique<CSFFusionPlugin>();
    if (name == "gem") return std::make_unique<GEMFusionPlugin>();
    if (name == "gpf") return std::make_unique<GPFFusionPlugin>();
    return nullptr;
}

void GroundSegmentationFusionNode::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    latest_lidar_msg_ = msg;
    tryProcessFusion();
}

void GroundSegmentationFusionNode::depthCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    latest_depth_msg_ = msg;
    tryProcessFusion();
}

void GroundSegmentationFusionNode::tryProcessFusion()
{
    if (!latest_lidar_msg_ || !latest_depth_msg_) return;

    RCLCPP_INFO(get_logger(), "[FUSION] Processing...");

    auto lidar_cloud = transformCloud(*latest_lidar_msg_, 
        latest_lidar_msg_->header.frame_id, target_frame_);
    auto depth_cloud = transformCloud(*latest_depth_msg_,
        latest_depth_msg_->header.frame_id, target_frame_);
    if (!lidar_cloud || !depth_cloud) return;

    auto lidar_ds = voxelDownsample(lidar_cloud, lidar_voxel_leaf_);
    auto depth_ds = voxelDownsample(depth_cloud, depth_voxel_leaf_);

    pcl::PointCloud<PointT>::Ptr fused(new pcl::PointCloud<PointT>);
    *fused += *lidar_ds;
    *fused += *depth_ds;

    RCLCPP_INFO(get_logger(), "[FUSION] LiDAR: %zu | Depth: %zu | Fused: %zu",
        lidar_ds->size(), depth_ds->size(), fused->size());

    publishCloud(latest_lidar_msg_->header, fused, fused_pub_);

    FusionSegmentationOutput result;
    algorithm_->process(fused, result);

    RCLCPP_INFO(get_logger(), "[FUSION] Ground: %zu | Obstacle: %zu",
        result.ground->size(), result.obstacle->size());

    publishCloud(latest_lidar_msg_->header, result.ground,   ground_pub_);
    publishCloud(latest_lidar_msg_->header, result.obstacle, obstacle_pub_);
    publishCloud(latest_lidar_msg_->header, result.ground,   algo_ground_pub_);
    publishCloud(latest_lidar_msg_->header, result.obstacle, algo_obstacle_pub_);

    // ← جدید: تشخیص موانع
    detectObstacles(result.obstacle, latest_lidar_msg_->header);
}


// ╔══════════════════════════════════════════════════════════════╗
// ║  Obstacle Detection — Euclidean Clustering + BBox           ║
// ╚══════════════════════════════════════════════════════════════╝

void GroundSegmentationFusionNode::detectObstacles(
    const pcl::PointCloud<PointT>::Ptr& obstacle_cloud,
    const std_msgs::msg::Header& header)
{
    if (obstacle_cloud->empty()) {
        // اگر مانعی نیست، markerهای قبلی را پاک کن
        visualization_msgs::msg::MarkerArray clear_markers;
        visualization_msgs::msg::Marker delete_all;
        delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
        clear_markers.markers.push_back(delete_all);
        obstacle_markers_pub_->publish(clear_markers);
        return;
    }

    // ── ۱. ساخت درخت جستجو ──────────────────────────────────────────────
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(obstacle_cloud);

    // ── ۲. Euclidean Cluster Extraction ───────────────────────────────────
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<PointT> ec;
    ec.setClusterTolerance(cluster_tolerance_);
    ec.setMinClusterSize(min_cluster_size_);
    ec.setMaxClusterSize(max_cluster_size_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(obstacle_cloud);
    ec.extract(cluster_indices);

    // ── ۳. ساخت MarkerArray و PoseArray ──────────────────────────────────
    visualization_msgs::msg::MarkerArray marker_array;
    geometry_msgs::msg::PoseArray pose_array;
    pose_array.header = header;
    pose_array.header.frame_id = target_frame_;

    // پاک کردن markerهای قدیمی
    visualization_msgs::msg::Marker delete_all;
    delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(delete_all);

    // پالت رنگ برای موانع مختلف
    const std::vector<std::tuple<float,float,float>> colors = {
        {1.0f, 0.0f, 0.0f},  // قرمز
        {0.0f, 1.0f, 0.0f},  // سبز
        {0.0f, 0.0f, 1.0f},  // آبی
        {1.0f, 1.0f, 0.0f},  // زرد
        {1.0f, 0.0f, 1.0f},  // بنفش
        {0.0f, 1.0f, 1.0f},  // فیروزه‌ای
        {1.0f, 0.5f, 0.0f},  // نارنجی
        {0.5f, 0.0f, 1.0f},  // بنفش تیره
    };

    int id = 0;
    for (const auto& indices : cluster_indices)
    {
        if (indices.indices.empty()) continue;

        // استخراج ابر نقاط این کلاستر
        pcl::PointCloud<PointT>::Ptr cluster(new pcl::PointCloud<PointT>);
        for (int idx : indices.indices)
            cluster->points.push_back(obstacle_cloud->points[idx]);

        // محاسبه AABB (Axis-Aligned Bounding Box)
        pcl::PointXYZ min_pt, max_pt;
        pcl::getMinMax3D(*cluster, min_pt, max_pt);

        double height = max_pt.z - min_pt.z;
        double width_x = max_pt.x - min_pt.x;
        double width_y = max_pt.y - min_pt.y;
        double width = std::max(width_x, width_y);

        // ── فیلتر دیوار ─────────────────────────────────────────────────
        // ۱. اگر خیلی بلند باشد → دیوار/ساختمان
        if (height > max_obstacle_height_) {
            RCLCPP_DEBUG(get_logger(), "[OBSTACLE] Rejected: too tall (%.2f m)", height);
            continue;
        }

        // ۲. اگر ارتفاع خیلی بیشتر از عرض باشد → دیوار باریک
        if (width > 0.05 && height / width > wall_aspect_ratio_) {
            RCLCPP_DEBUG(get_logger(), "[OBSTACLE] Rejected: wall-like (h=%.2f, w=%.2f, ratio=%.1f)",
                height, width, height/width);
            continue;
        }

        // محاسبه مرکز
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*cluster, centroid);

        // انتخاب رنگ
        auto [r, g, b] = colors[id % colors.size()];

        // ── Marker: جعبه ۳D ──────────────────────────────────────────────
        visualization_msgs::msg::Marker marker;
        marker.header = header;
        marker.header.frame_id = target_frame_;
        marker.ns = "obstacles";
        marker.id = id++;
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = centroid[0];
        marker.pose.position.y = centroid[1];
        marker.pose.position.z = centroid[2];
        marker.pose.orientation.w = 1.0;
        marker.scale.x = std::max(0.05, double(max_pt.x - min_pt.x));
        marker.scale.y = std::max(0.05, double(max_pt.y - min_pt.y));
        marker.scale.z = std::max(0.05, double(max_pt.z - min_pt.z));
        marker.color.a = 0.5;  // نیمه‌شفاف
        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.lifetime = rclcpp::Duration::from_seconds(0.5);

        marker_array.markers.push_back(marker);

        // ── Marker: نقطه مرکز ────────────────────────────────────────────
        visualization_msgs::msg::Marker center_marker;
        center_marker.header = marker.header;
        center_marker.ns = "obstacle_centers";
        center_marker.id = id + 1000;
        center_marker.type = visualization_msgs::msg::Marker::SPHERE;
        center_marker.action = visualization_msgs::msg::Marker::ADD;
        center_marker.pose = marker.pose;
        center_marker.scale.x = 0.15;
        center_marker.scale.y = 0.15;
        center_marker.scale.z = 0.15;
        center_marker.color.a = 1.0;
        center_marker.color.r = r;
        center_marker.color.g = g;
        center_marker.color.b = b;
        center_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
        marker_array.markers.push_back(center_marker);

        // ── PoseArray: مرکز مانع ─────────────────────────────────────────
        geometry_msgs::msg::Pose pose;
        pose.position.x = centroid[0];
        pose.position.y = centroid[1];
        pose.position.z = centroid[2];
        pose.orientation.w = 1.0;
        pose_array.poses.push_back(pose);
    }

    obstacle_markers_pub_->publish(marker_array);
    obstacle_poses_pub_->publish(pose_array);

    RCLCPP_INFO(get_logger(), "[OBSTACLE] Clusters: %zu total, %d valid obstacles (walls filtered)",
        cluster_indices.size(), id);
}


// ╔══════════════════════════════════════════════════════════════╗
// ║  Helper Functions                                           ║
// ╚══════════════════════════════════════════════════════════════╝

pcl::PointCloud<PointT>::Ptr GroundSegmentationFusionNode::transformCloud(
    const sensor_msgs::msg::PointCloud2& msg,
    const std::string& source_frame,
    const std::string& target_frame)
{
    geometry_msgs::msg::TransformStamped tf;
    try {
        tf = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "TF failed (%s → %s): %s", source_frame.c_str(), target_frame.c_str(), ex.what());
        return nullptr;
    }

    sensor_msgs::msg::PointCloud2 transformed_msg;
    tf2::doTransform(msg, transformed_msg, tf);

    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
    pcl::fromROSMsg(transformed_msg, *cloud);
    return cloud;
}

pcl::PointCloud<PointT>::Ptr GroundSegmentationFusionNode::voxelDownsample(
    const pcl::PointCloud<PointT>::Ptr& cloud, double leaf_size)
{
    if (leaf_size <= 1e-6 || cloud->empty()) return cloud;
    pcl::PointCloud<PointT>::Ptr out(new pcl::PointCloud<PointT>);
    pcl::VoxelGrid<PointT> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(leaf_size, leaf_size, leaf_size);
    vg.filter(*out);
    return out;
}

void GroundSegmentationFusionNode::publishCloud(
    const std_msgs::msg::Header& header,
    const pcl::PointCloud<PointT>::Ptr& cloud,
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub)
{
    if (cloud->empty()) return;
    cloud->width    = cloud->points.size();
    cloud->height   = 1;
    cloud->is_dense = true;

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header.stamp = header.stamp;
    msg.header.frame_id = target_frame_;
    pub->publish(msg);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundSegmentationFusionNode>());
    rclcpp::shutdown();
    return 0;
}
