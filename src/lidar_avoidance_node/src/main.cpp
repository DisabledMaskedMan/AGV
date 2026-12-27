#include "global.hpp"
#include "logFile.hpp"

struct WallLineResult
{
    bool intersect;       // 是否相交
    float min_distance;   // 最短距离(m)
};

// 最近障碍平面压缩到XY平面，计算AGV右侧边与墙壁关系
WallLineResult checkAGVRightEdgeToWall(
        pcl::PointCloud<PointType>::Ptr nearestcloud,
        Eigen::Vector2f edge_start,
        Eigen::Vector2f edge_end)
{

    WallLineResult result;
    result.intersect = false;
    result.min_distance = -1;

    if(nearestcloud == nullptr || nearestcloud->empty())
    {
        return result;
    }

    // ============================
    // 1. 投影墙壁点到水平面
    // ============================
    pcl::PointCloud<pcl::PointXY>::Ptr wall_xy(
        new pcl::PointCloud<pcl::PointXY>);

    for(auto &p:*nearestcloud)
    {
        pcl::PointXY pt;

        pt.x = p.x;
        pt.y = p.y;

        wall_xy->push_back(pt);
    }

    if(wall_xy->size()<10)
        return result;

    // ============================
    // 2. 二维直线拟合
    // ax+by+c=0
    // ============================
    Eigen::Vector2f centroid(0,0);

    for(auto &p:*wall_xy)
    {
        centroid.x() += p.x;
        centroid.y() += p.y;
    }

    centroid/=wall_xy->size();

    Eigen::Matrix2f covariance;
    covariance.setZero();

    for(auto &p:*wall_xy)
    {
        Eigen::Vector2f q(
            p.x-centroid.x(),
            p.y-centroid.y());

        covariance += q*q.transpose();
    }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> solver(covariance);

    // 最小特征值对应方向为法向量
    Eigen::Vector2f normal =
        solver.eigenvectors().col(0);

    float a=normal.x();
    float b=normal.y();

    float c=
        -(a*centroid.x()+b*centroid.y());

    // ============================
    // 3. 判断线段是否与直线相交
    // ============================
    float d1 =
        a*edge_start.x()
        +b*edge_start.y()
        +c;

    float d2 =
        a*edge_end.x()
        +b*edge_end.y()
        +c;

    if(d1*d2<=0)
    {
        result.intersect=true;
        result.min_distance=0;
        return result;
    }
    // ============================
    // 4. 不相交，计算最短距离
    // ============================
    float dis1 =
        fabs(d1)/sqrt(a*a+b*b);


    float dis2 =
        fabs(d2)/sqrt(a*a+b*b);


    result.min_distance =
        std::min(dis1,dis2);


    return result;
}

/////mid360 to pcl
void convertMid360CustomToPCL(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& msg,
                          pcl::PointCloud<PointType>& cloud) {
    cloud.clear();
    cloud.width = static_cast<uint32_t>(msg->point_num);
    cloud.height = 1;
    cloud.is_dense = false;
    cloud.header.frame_id = msg->header.frame_id;

    for (const auto& livox_point : msg->points) {
        pcl::PointXYZINormal pcl_point;
        pcl_point.x = livox_point.x;
        pcl_point.y = livox_point.y;
        pcl_point.z = livox_point.z;
        pcl_point.intensity = static_cast<float>(livox_point.reflectivity) / 255.0f;
        pcl_point.normal_x = 0.0;
        pcl_point.normal_y = 0.0;
        pcl_point.normal_z = 0.0;
        cloud.push_back(pcl_point);
    }
}

void getnearestObstacleWidthAndHeight(pcl::PointCloud<PointType>::Ptr filtered_cloud,
    lidar_avoidance_node::msg::Plcmsg &obstacle_topic_cmd,
    float minZ ) {
    filtered_cloud = filterZMin(filtered_cloud, minZ, 0.20);
    std::vector<pcl::PointCloud<PointType>::Ptr> clusters = euclideanCluster(filtered_cloud, tolerance_distance, tolerance_min_num, tolerance_max_num);

    if (clusters.empty()) {
        return;
    }

    p_allobject_list = clusters;
    PointType nearestObstacle = findNearestObstacle(clusters);
    pcl::PointCloud<PointType>::Ptr obstacle_clouds = findNearestCluster(clusters, nearestObstacle);
    p_nearobject_cloud = obstacle_clouds;

    double nearestObstacleHeight = getObstacleHeight(obstacle_clouds);
    if (nearestObstacleHeight == 0) {
        std::cout << "dont fint Nearest obstacle .." << std::endl;
    }
    obstacle_topic_cmd.obstacle_height = int(nearestObstacleHeight * 100);

    double nearestObstacleWidth = getObstacleWidth(obstacle_clouds);
    obstacle_topic_cmd.obstacle_width = int(nearestObstacleWidth * 100);
}

void getPlanHeightAndWidth(pcl::PointCloud<PointType>::Ptr obstacle_clouds, lidar_avoidance_node::msg::Plcmsg &obstacle_topic_cmd) {
    double nearestObstacleHeight = getObstacleHeight(obstacle_clouds);
    if (nearestObstacleHeight == 0) {
        std::cout << "dont fint Nearest obstacle .." << std::endl;
    }
    obstacle_topic_cmd.obstacle_height = int(nearestObstacleHeight * 100);

    double nearestObstacleWidth = getObstacleWidth(obstacle_clouds);
    obstacle_topic_cmd.obstacle_width = int(nearestObstacleWidth * 100);
}

void getNearPointCloudLevelDistance_360(
  pcl::PointCloud<PointType>::Ptr filtered_cloud,
  lidar_avoidance_node::msg::Plcmsg &obstacle_topic_msg,
  float &minZ ) {
    int valid_point_count = 0;
    float min_distance_sq = std::numeric_limits<float>::max();

    float min_level_region1_distance = std::numeric_limits<float>::max();
    float min_level_region2_distance = std::numeric_limits<float>::max();
    float min_level_region3_distance = std::numeric_limits<float>::max();

    for (const auto& point : *filtered_cloud) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
        valid_point_count++;

        float dist_sq = (point.x * point.x + point.y * point.y + point.z * point.z);
        if (dist_sq < min_distance_sq && dist_sq > 1e-6f) {
            min_distance_sq = dist_sq;
        }

        float level_distance = (point.x * point.x + point.y * point.y);
        float y = point.y;
        float x = point.x;
        float azimuth1 = atan2(y, x) * 180 / M_PI;
        if (azimuth1 >= region_angle_11 && azimuth1 <= region_angle_12) {
            if (level_distance < min_level_region1_distance && level_distance > 1e-6f) {
                min_level_region1_distance = level_distance;
            }
        }
        float azimuth2 = atan2(y, x) * 180 / M_PI;
        if (azimuth2 >= region_angle_21 && azimuth2 <= region_angle_22) {
            if (level_distance < min_level_region2_distance && level_distance > 1e-6f) {
                min_level_region2_distance = level_distance;
            }
        }
        float azimuth3 = atan2(y, x) * 180 / M_PI;
        if (azimuth3 >= region_angle_31 && azimuth3 <= region_angle_32) {
            if (level_distance < min_level_region3_distance && level_distance > 1e-6f) {
                min_level_region3_distance = level_distance;
            }
        }

        if (minZ > point.z) minZ = point.z;
    }

    float cur_min_distance = (min_distance_sq != std::numeric_limits<float>::max())
        ? std::sqrt(min_distance_sq)
        : -1.0f;
    float cur_min_level_region1_distance = (min_level_region1_distance != std::numeric_limits<float>::max())
        ? std::sqrt(min_level_region1_distance)
        : -1.0f;
    float cur_min_level_region2_distance = (min_level_region2_distance != std::numeric_limits<float>::max())
        ? std::sqrt(min_level_region2_distance)
        : -1.0f;
    float cur_min_level_region3_distance = (min_level_region3_distance != std::numeric_limits<float>::max())
        ? std::sqrt(min_level_region3_distance)
        : -1.0f;

    obstacle_topic_msg.lid_status = 0;
    bool b_move = true;
    if ((cur_min_level_region1_distance < min_distance) && cur_min_level_region1_distance != -1) {
        obstacle_topic_msg.lid_direction = lid_direction;
        obstacle_topic_msg.lid_status += 100;
        b_move = false;
    }
    if ((cur_min_level_region2_distance < min_distance) && cur_min_level_region2_distance != -1) {
        obstacle_topic_msg.lid_direction = lid_direction;
        obstacle_topic_msg.lid_status += 10;
        b_move = false;
    }
    if ((cur_min_level_region3_distance < min_distance) && cur_min_level_region3_distance != -1) {
        obstacle_topic_msg.lid_direction = lid_direction;
        obstacle_topic_msg.lid_status += 1;
        b_move = false;
    }
    if (b_move) {
        obstacle_topic_msg.lid_direction = lid_direction;
        obstacle_topic_msg.lid_status = 0;
    }

    obstacle_topic_msg.obstacle_distance = cur_min_distance * 100;
}

float getPlaneDistanceToOrigin(const pcl::PointCloud<PointType>::Ptr& nearestcloud) {
    if (!nearestcloud || nearestcloud->size() < 3) {
        return -1.0f;
    }

    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);

    pcl::SACSegmentation<PointType> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(500);
    seg.setDistanceThreshold(point_to_plane_distance);
    seg.setInputCloud(nearestcloud);    // KD-Tree（k 维树）是一种用于快速查找空间点的树结构。

    seg.segment(*inliers, *coefficients);

    if (inliers->indices.empty() || coefficients->values.size() < 4) {
        return -1.0f;
    }

    const float a = coefficients->values[0];
    const float b = coefficients->values[1];
    const float c = coefficients->values[2];
    const float d = coefficients->values[3];
    const float normal_norm = std::sqrt(a * a + b * b + c * c);

    if (normal_norm < 1e-6f) {
        return -1.0f;
    }

    return std::fabs(d) / normal_norm;

pcl::PointCloud<PointType>::Ptr filterPositiveElevation(
    const pcl::PointCloud<PointType>::Ptr& input_cloud,
    float min_elevation_deg = 0.0f,
    float max_elevation_deg = 57.0f)
{
    pcl::PointCloud<PointType>::Ptr output_cloud(new pcl::PointCloud<PointType>);

    if (!input_cloud || input_cloud->empty()) {
        return output_cloud;
    }

    output_cloud->reserve(input_cloud->size());
    output_cloud->header = input_cloud->header;

    for (const auto& point : input_cloud->points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            continue;
        }

        const float horizontal_distance = std::sqrt(point.x * point.x + point.y * point.y);
        if (horizontal_distance < 1e-6f) {
            continue;
        }

        const float elevation_deg = std::atan2(point.z, horizontal_distance) * 180.0f / static_cast<float>(M_PI);
        if (elevation_deg < min_elevation_deg || elevation_deg > max_elevation_deg) {
            continue;
        }

        output_cloud->push_back(point);
    }

    output_cloud->width = output_cloud->size();
    output_cloud->height = 1;
    output_cloud->is_dense = true;

    return output_cloud;
}

// 110
void livox_pcl_cbk360(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg) {
    pcl::PointCloud<PointType> cloud;
    convertMid360CustomToPCL(msg, cloud);   // 将Livox自定义消息转换为PCL点云
    cleanPointCloud(cloud.makeShared());    // 去除 NaN

    pcl::PointCloud<PointType>::Ptr filtered_cloud(new pcl::PointCloud<PointType>);

    pcl::PointCloud<PointType>::Ptr downsampled_cloud =
        filterCloud(cloud.makeShared(), 0.03f);   // 3 cm 体素降采样

    adaptiveRadiusOutlierRemoval(downsampled_cloud, filtered_cloud);   // 半径离群点滤波，删除稀疏/异常点
    filtered_cloud = filterPositiveElevation(filtered_cloud, 0.0f, 57.0f);
    //p_raw_cloud = filtered_cloud;

    lidar_avoidance_node::msg::Plcmsg obstacle_topic_msg;
    float minZ = 0.0;
    // getNearPointCloudLevelDistance_360(filtered_cloud, obstacle_topic_msg, minZ);

    pcl::PointCloud<PointType>::Ptr nearestcloud = nullptr;
    p_allobject_list = getMultyPlan(filtered_cloud, nearestcloud, point_to_plane_distance, minZ);

    if (nearestcloud != nullptr && !nearestcloud->empty()) {
        p_nearobject_cloud = nearestcloud;
        getPlanHeightAndWidth(p_nearobject_cloud, obstacle_topic_msg);
    }

    float ransac_distance = getPlaneDistanceToOrigin(nearestcloud);
    obstacle_topic_msg.ransac_distance = (ransac_distance >= 0.0f)
        ? static_cast<int32_t>(std::round(ransac_distance * 100.0f))
        : -1;

    // WallLineResult WLR = checkAGVRightEdgeToWall(nearestcloud, Eigen::Vector2f(-0.2575f, 0.165f), Eigen::Vector2f(1.6225f, 0.165f));
    // float ransac_distance = WLR.min_distance;
    // obstacle_topic_msg.ransac_distance = (ransac_distance >= 0.0f)
    //     ? static_cast<int32_t>(std::round(ransac_distance * 100.0f))
    //     : -1;

    // if (WLR.intersect) {
    //     obstacle_topic_msg.lid_status = 1; // 相交，表示有障碍物
    // } else {
    //     obstacle_topic_msg.lid_status = 0; // 不相交，表示没有障碍物
    // }

    RCLCPP_INFO(rclcpp::get_logger("lidar_avoidance_node"), "RANSAC plane distance: %.4f m, %d cm", ransac_distance, obstacle_topic_msg.ransac_distance);

    obstacle_pub->publish(obstacle_topic_msg);

    int lidar_status = obstacle_topic_msg.lid_direction * 10 + 1;
    logFile::getInstance()->setLidarStatus_avoidance(lidar_status);
}

// 143
void livox_pcl_cbk360_2(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg) {
    pcl::PointCloud<PointType> cloud;
    convertMid360CustomToPCL(msg, cloud);
    cleanPointCloud(cloud.makeShared());

    pcl::PointCloud<PointType>::Ptr filtered_cloud(new pcl::PointCloud<PointType>);

    pcl::PointCloud<PointType>::Ptr downsampled_cloud =
        filterCloud(cloud.makeShared(), 0.03f);   // 3 cm 体素降采样

    adaptiveRadiusOutlierRemoval(cloud.makeShared(), filtered_cloud);
    filtered_cloud = filterPositiveElevation(filtered_cloud, 0.0f, 57.0f);
    //p_raw_cloud = filtered_cloud;

    lidar_avoidance_node::msg::Plcmsg obstacle_topic_msg_2;
    float minZ = 0.0;
    // getNearPointCloudLevelDistance_360(filtered_cloud, obstacle_topic_msg_2, minZ);

    pcl::PointCloud<PointType>::Ptr nearestcloud = nullptr;
    p_allobject_list = getMultyPlan(filtered_cloud, nearestcloud, point_to_plane_distance, minZ);

    if (nearestcloud != nullptr && !nearestcloud->empty()) {
        p_nearobject_cloud = nearestcloud;
        getPlanHeightAndWidth(p_nearobject_cloud, obstacle_topic_msg_2);
    }

    float ransac_distance = getPlaneDistanceToOrigin(nearestcloud);
    obstacle_topic_msg_2.ransac_distance = (ransac_distance >= 0.0f)
        ? static_cast<int32_t>(std::round(ransac_distance * 100.0f))
        : -1;

    // WallLineResult WLR = checkAGVRightEdgeToWall(nearestcloud, Eigen::Vector2f(-0.2575f, 0.165f), Eigen::Vector2f(1.6225f, 0.165f));
    // float ransac_distance = WLR.min_distance;
    // obstacle_topic_msg_2.ransac_distance = (ransac_distance >= 0.0f)
    //     ? static_cast<int32_t>(std::round(ransac_distance * 100.0f))
    //     : -1;

    // if (WLR.intersect) {
    //     obstacle_topic_msg_2.lid_status = 1; // 相交，表示有障碍物
    // } else {
    //     obstacle_topic_msg_2.lid_status = 0; // 不相交，表示没有障碍物
    // }

    RCLCPP_INFO(rclcpp::get_logger("lidar_avoidance_node"), "RANSAC plane distance: %.4f m, %d cm", ransac_distance, obstacle_topic_msg_2.ransac_distance);

    obstacle_pub2->publish(obstacle_topic_msg_2);

    int lidar_status = obstacle_topic_msg_2.lid_direction * 10 + 1;
    logFile::getInstance()->setLidarStatus_avoidance(lidar_status);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("lidar_avoidance_node");

    node->declare_parameter("region_angle_11", -30.0f);
    node->declare_parameter("region_angle_12", 30.0f);
    node->declare_parameter("region_angle_21", 30.0f);
    node->declare_parameter("region_angle_22", 150.0f);
    node->declare_parameter("region_angle_31", -30.0f);
    node->declare_parameter("region_angle_32", -150.0f);

    node->declare_parameter("common/min_distance", 0.01f);
    node->declare_parameter("common/tolerance_distance", 0.1f);
    node->declare_parameter("common/point_to_plane_distance", 0.1f);
    node->declare_parameter("common/filter_z_height", 0.1f);
    node->declare_parameter("common/tolerance_min_num", 50);
    node->declare_parameter("common/tolerance_max_num", 1000);
    node->declare_parameter("lid_direction", 1);
    node->declare_parameter("lid_topic", std::string("/livox/lidar_192_168_1_110"));
    node->declare_parameter("lid_topic2", std::string("/livox/lidar_192_168_1_143"));
    node->declare_parameter("showPointCloud", false);

    node->get_parameter("region_angle_11", region_angle_11);
    node->get_parameter("region_angle_12", region_angle_12);
    node->get_parameter("region_angle_21", region_angle_21);
    node->get_parameter("region_angle_22", region_angle_22);
    node->get_parameter("region_angle_31", region_angle_31);
    node->get_parameter("region_angle_32", region_angle_32);
    node->get_parameter("common/min_distance", min_distance);
    node->get_parameter("common/tolerance_distance", tolerance_distance);
    node->get_parameter("common/point_to_plane_distance", point_to_plane_distance);
    node->get_parameter("common/filter_z_height", filter_z_height);
    node->get_parameter("common/tolerance_min_num", tolerance_min_num);
    node->get_parameter("common/tolerance_max_num", tolerance_max_num);
    node->get_parameter("lid_direction", lid_direction);
    node->get_parameter("lid_topic", lid_topic);
    node->get_parameter("lid_topic2", lid_topic2);
    bool showPointCloud = false;
    node->get_parameter("showPointCloud", showPointCloud);

    std::cout << "lid_direction:" << lid_direction << std::endl;

    obstacle_pub = node->create_publisher<lidar_avoidance_node::msg::Plcmsg>("/obstacle_topic", 10);
    obstacle_pub2 = node->create_publisher<lidar_avoidance_node::msg::Plcmsg>("/obstacle_topic2", 10);

    std::string map_file_path;
    //node->get_parameter_or("common/map_file_path", map_file_path, std::string("/livox/lidar"));
    node->get_parameter_or("common/map_file_path", map_file_path, std::string("/home/neardi/ws_livox/logs"));
    logFile::getInstance(map_file_path, node.get(), 2, lid_direction)->writeInfoInFile("mlio2 lidar avoidance node start!");
    logFile::getInstance()->setCurrentLidarId_avoidance(lid_direction);

    laser_sub = node->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        lid_topic,
        10,
        std::bind(&livox_pcl_cbk360, std::placeholders::_1));

    laser_sub2 = node->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        lid_topic2,
        10,
        std::bind(&livox_pcl_cbk360_2, std::placeholders::_1));

    // std::thread view_show_thread;
    // const char* display_env = std::getenv("DISPLAY");
    // const char* wayland_env = std::getenv("WAYLAND_DISPLAY");
    // if (showPointCloud && display_env == nullptr && wayland_env == nullptr) {
    //     RCLCPP_WARN(
    //         rclcpp::get_logger("lidar_avoidance_node"),
    //         "PCLVisualizer requires a desktop OpenGL session. DISPLAY/WAYLAND_DISPLAY is not set; disabling point cloud visualization.");
    //     showPointCloud = false;
    // }

    // if (showPointCloud) {
    //     view_show_thread = std::thread(view_show_fun);
    // }

    rclcpp::spin(node);
    // if (showPointCloud) {
    //     b_exit_td = true;
    //     std::cout << "b_exit_td: " << b_exit_td << std::endl;
    //     if (view_show_thread.joinable()) view_show_thread.join();
    // }

    rclcpp::shutdown();
    return 0;
}
