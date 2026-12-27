#ifndef BLOBAL_H
#define BLOBAL_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/visualization/pcl_visualizer.h>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/int32.hpp>
#include "lidar_avoidance_node/msg/plcmsg.hpp"

#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <omp.h>
#include <cmath>

#include <pcl/segmentation/region_growing.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/centroid.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/passthrough.h>

#include <vector>
#include <algorithm>
#include <thread>

#include "utils.h"
#include <csignal>
#include <mutex>
#include <ctime>
#include <pcl/filters/radius_outlier_removal.h>
#include <limits>

#include <pcl/filters/passthrough.h>

typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

std::mutex near_cloud_mutex;

pcl::PointCloud<PointType>::Ptr p_nearobject_cloud(new pcl::PointCloud<PointType>);
pcl::PointCloud<PointType>::Ptr p_raw_cloud(new pcl::PointCloud<PointType>);
std::vector<pcl::PointCloud<PointType>::Ptr> p_allobject_list;

//////////////variable list /////////////////////////
rclcpp::Publisher<lidar_avoidance_node::msg::Plcmsg>::SharedPtr obstacle_pub;
rclcpp::Publisher<lidar_avoidance_node::msg::Plcmsg>::SharedPtr obstacle_pub2;
rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr laser_sub;
rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr laser_sub2;
std::string  lid_topic;
std::string  lid_topic2;
int lid_type;
int lid_direction;
float min_distance;
float tolerance_distance;
float point_to_plane_distance,filter_z_height;
int tolerance_min_num,tolerance_max_num;

float region_angle_11,region_angle_12;
float region_angle_21,region_angle_22;
float region_angle_31,region_angle_32;
////////////////function list////////////////
void myRadiusOutlierRemoval(pcl::PointCloud<PointType>::Ptr cloud,pcl::PointCloud<PointType>::Ptr cloud_filtered);
void myStatisticalOutlierRemoval(pcl::PointCloud<PointType>::Ptr cloud,pcl::PointCloud<PointType>::Ptr cloud_filtered);
///////识别不同的障碍物
void initCamera(pcl::visualization::PCLVisualizer::Ptr& viewer) {
    viewer->setBackgroundColor(0, 0, 0); // 设置背景颜色为黑色
}
///体素网格滤波 下采样（滤波）
pcl::PointCloud<PointType>::Ptr filterCloud(pcl::PointCloud<PointType>::Ptr cloud, float filterRes) {
    pcl::VoxelGrid<PointType> sor;
    pcl::PointCloud<PointType>::Ptr cloudFiltered(new pcl::PointCloud<PointType>);
    sor.setInputCloud(cloud);
    sor.setLeafSize(filterRes, filterRes, filterRes);
    sor.filter(*cloudFiltered);
    return cloudFiltered;
}


/////地面分割  使用RANSAC算法将点云数据分割为地面和障碍物。
pcl::PointCloud<PointType>::Ptr segmentGround(pcl::PointCloud<PointType>::Ptr cloud, double maxDistance) {
     
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::SACSegmentation<PointType> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(1000);
    seg.setDistanceThreshold(maxDistance);
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    pcl::ExtractIndices<PointType> extract;
    pcl::PointCloud<PointType>::Ptr cloudWithoutGround(new pcl::PointCloud<PointType>);
    extract.setInputCloud(cloud);
    extract.setIndices(inliers);
    extract.setNegative(false);///get plane object
    extract.filter(*cloudWithoutGround);

    return cloudWithoutGround;
}
////remove outlier from plane 半径选择：需结合点云密度（例如室内场景0.05-0.1m，室外LiDAR数据0.3-1.0m）
void myRadiusOutlierRemovalFromPlane(pcl::PointCloud<PointType>::Ptr cloud,pcl::PointCloud<PointType>::Ptr cloud_filtered){
    pcl::RadiusOutlierRemoval<PointType> ror;
    ror.setInputCloud(cloud);
    ror.setRadiusSearch(0.07);         // 搜索半径（单位：米）
    ror.setMinNeighborsInRadius(70);   // 半径内最少邻点数（低于此值则视为离群点）
    ror.filter(*cloud_filtered);
}
// 计算点云密度并自动设置合理参数

void adaptiveRadiusOutlierRemoval(
     pcl::PointCloud<PointType>::Ptr input_cloud,
     pcl::PointCloud<PointType>::Ptr output_cloud,
    float density_multiplier = 1.5f,
    float neighbor_ratio = 0.3f) {
    
    if (input_cloud->empty()) {
        std::cerr << "Input cloud is empty!" << std::endl;
        *output_cloud = *input_cloud;
        return;
    }
    
    // 1. 计算点云密度（平均最近邻距离的倒数）
    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(input_cloud);
    
    std::vector<float> avg_distances(input_cloud->size(), 0.0f);
    #pragma omp parallel for
    for (size_t i = 0; i < input_cloud->size(); ++i) {
        std::vector<int> indices(2);  // 获取最近的两个点（自身和最近邻）
        std::vector<float> distances(2);
        
        if (kdtree.nearestKSearch(input_cloud->points[i], 2, indices, distances) > 1) {
            avg_distances[i] = std::sqrt(distances[1]);  // 距离是平方，需要开方
        }
    }
    
    // 计算平均距离（去除异常值）
    std::vector<float> valid_distances;
    for (const auto& dist : avg_distances) {
        if (dist > 0.0f) {
            valid_distances.push_back(dist);
        }
    }
    
    if (valid_distances.empty()) {
        std::cerr << "No valid distances found!" << std::endl;
        *output_cloud = *input_cloud;
        return;
    }
    
    // 排序并去除极端值
    std::sort(valid_distances.begin(), valid_distances.end());
    size_t trim_size = valid_distances.size() / 10;  // 去除前5%和后5%
    float sum = 0.0f;
    for (size_t i = trim_size; i < valid_distances.size() - trim_size; ++i) {
        sum += valid_distances[i];
    }
    
    float avg_distance = sum / (valid_distances.size() - 2 * trim_size);
    float density = 1.0f / (avg_distance * avg_distance);  // 近似面密度
    
    // 2. 基于密度自动计算参数
    float radius = density_multiplier * avg_distance;
    int min_neighbors = static_cast<int>(neighbor_ratio * M_PI * radius * radius * density);
    
    // 确保参数在合理范围内
    radius = std::max(0.01f, std::min(1.0f, radius));
    min_neighbors = std::max(1, std::min(1000, min_neighbors));
    
    // std::cout << "Calculated parameters - Radius: " << radius 
    //           << ", Min neighbors: " << min_neighbors 
    //           << ", Estimated density: " << density << " points/m²" << std::endl;
    
    // 3. 应用半径离群点去除
    pcl::RadiusOutlierRemoval<PointType> ror;
    ror.setInputCloud(input_cloud);
    ror.setRadiusSearch(radius);
    ror.setMinNeighborsInRadius(min_neighbors);
    ror.filter(*output_cloud);
    
    // std::cout << "Filtered " << input_cloud->size() - output_cloud->size() 
    //           << " outliers from " << input_cloud->size() << " points." << std::endl;
}

pcl::PointCloud<PointType>::Ptr removeZRangePointCloud(pcl::PointCloud<PointType>::Ptr cloud){

    pcl::PointCloud<PointType>::Ptr cloud_filtered(new pcl::PointCloud<PointType>);

    // 设置滤波器参数
    pcl::PassThrough<PointType> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(0.90, std::numeric_limits<float>::max()); // 单位：米
    pass.setNegative(true); // 取反，保留3cm以上的点
    pass.filter(*cloud_filtered);
    return cloud_filtered;
}
pcl::PointCloud<PointType>::Ptr filterZMin(pcl::PointCloud<PointType>::Ptr cloud, float minZ,float z_segment) {
    pcl::PointCloud<PointType>::Ptr filtered_cloud(new pcl::PointCloud<PointType>);
    float maxZ = minZ + z_segment;
    for (const auto& point : *cloud) {
        if (point.z < maxZ) continue; // 跳过Z<3cm的点
        filtered_cloud->push_back(point);
    }
    return filtered_cloud;
}
/// @brief 该函数用于从点云中提取多个平行于 Z 轴的垂直平面
/// @param cloud 输入点云，函数会从中提取平面
/// @param nearestcloud  输出参数，存储距离原点最近的平面点云
/// @param maxDistance  RANSAC 算法的距离阈值，决定点到平面的最大距离
/// @param minZ 
/// @return 
std::vector<pcl::PointCloud<PointType>::Ptr> getMultyPlan(
    pcl::PointCloud<PointType>::Ptr cloud, 
    pcl::PointCloud<PointType>::Ptr &nearestcloud,
    double maxDistance,
    float minZ) {
    
    // 初始化分割对象 - 配置 RANSAC 分割器寻找平行于 Z 轴的平面（垂直平面）
    pcl::SACSegmentation<PointType> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PARALLEL_PLANE); // 关键设置，确保提取的是平行于 Z 轴的平面（垂直平面）
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(1000);
    seg.setDistanceThreshold(maxDistance);
    seg.setAxis(Eigen::Vector3f(0, 0, 1)); // 设置 Z 轴为参考方向
    // seg.setEpsAngle(5.0 * M_PI / 180.0); // 可选的容差角度（例如5度）

    pcl::ExtractIndices<PointType> extract;
    int plane_num = 0;
    const int min_points_per_plane = 30;
    const int max_planes = 20;
    
    std::vector<pcl::PointCloud<PointType>::Ptr> clusters;
    float min_distance_sq = std::numeric_limits<float>::max();
    nearestcloud.reset(new pcl::PointCloud<PointType>); // 初始化 nearestcloud
    
    ///平面提取循环
    while (cloud->size() > min_points_per_plane && plane_num < max_planes) {
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        seg.setInputCloud(cloud);
        seg.segment(*inliers, *coefficients);//// 执行 RANSAC 分割

        if (inliers->indices.empty()) {
            std::cerr << "未检测到更多平面:" << plane_num << std::endl;
            break;
        }

        // 提取当前平面点云
        pcl::PointCloud<PointType>::Ptr plane_cloud(new pcl::PointCloud<PointType>);
        extract.setInputCloud(cloud);
        extract.setIndices(inliers);
        extract.setNegative(false);// // 提取平面点云
        extract.filter(*plane_cloud);

        if (plane_cloud->empty()) {
            std::cerr << "未提取到更多平面:" << plane_num << std::endl;
            break;
        }

        // 从原始点云中移除当前平面点
        pcl::PointCloud<PointType>::Ptr temp_cloud(new pcl::PointCloud<PointType>);
        extract.setNegative(true);// // 从原始点云中移除已检测的点
        extract.filter(*temp_cloud);
        cloud.swap(temp_cloud);

        plane_num++;

        // 检查平面是否为垂直平面（平行于Z轴）
        const float normal_z_threshold = 0.1f; // 法向量Z分量应接近0（垂直平面）
        if (std::fabs(coefficients->values[2]) > normal_z_threshold) {
            continue; // 跳过非垂直平面
        }

        // 可选：根据需求添加其他过滤条件（如平面点云的高度范围）

        // 计算当前平面到原点的最近距离
        float current_min_sq = std::numeric_limits<float>::max();
        for (const auto& point : plane_cloud->points) {
            float dist_sq = point.x * point.x + point.y * point.y + point.z * point.z;
            if (dist_sq < current_min_sq) {
                current_min_sq = dist_sq;
            }
        }

        // 更新最近点云
        if (current_min_sq < min_distance_sq) {
            min_distance_sq = current_min_sq;
            *nearestcloud = *plane_cloud;
        }

        clusters.push_back(plane_cloud);
    }

    return clusters;
}
//////get multy plan 
std::vector<pcl::PointCloud<PointType>::Ptr> getMultyPlan2(
    pcl::PointCloud<PointType>::Ptr cloud, 
    pcl::PointCloud<PointType>::Ptr &nearestcloud,
    double maxDistance,
    float minZ){
    
  
    // 初始化分割对象 配置 RANSAC 分割器，寻找垂直于 Z 轴的平面（即垂直平面，如墙壁）
    pcl::SACSegmentation<PointType> seg;
    seg.setOptimizeCoefficients(true);     // 优化模型系数
    ///SACMODEL_PLANE：普通平面分割，无方向约束，可能误检倾斜平面
    //SACMODEL_PARALLEL_PLANE：提取与参考轴平行的平面（如天花板）
    //SACMODEL_NORMAL_PLANE：结合点云法向量进行分割，适用于复杂场景
    ////SACMODEL_PERPENDICULAR_PLANE:垂直平面 用于提取与指定参考轴垂直的平面
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE); //// 垂直于给定轴的平面 //垂直平面：SACMODEL_PERPENDICULAR_PLANE 平行平面:SACMODEL_PARALLEL_PLANE
    seg.setMethodType(pcl::SAC_RANSAC);     // RANSAC算法
    seg.setMaxIterations(1000);            // 最大迭代次数
    seg.setDistanceThreshold(maxDistance);        // 距离阈值（单位：米）
    seg.setAxis(Eigen::Vector3f(0,0,1)); //  设置 Z 轴方向
    // seg.setEpsAngle(0.1); //  // 可选：设置角度容差 弧度值
    ///seg.setEpsAngle(5.0 * M_PI / 180.0); // 5度容差
    // 初始化提取对象
    pcl::ExtractIndices<PointType> extract;
    int plane_num = 0;
    const int min_points_per_plane = 30; // 平面最小点数
    const int max_planes = 20;            // 最大平面数量
    
     // 分割 multy plan
    std::vector<pcl::PointCloud<PointType>::Ptr> clusters;
    
    float min_distance_sq = std::numeric_limits<float>::max();

    while (cloud->size() > min_points_per_plane && plane_num < max_planes) {
        // 执行分割
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        seg.setInputCloud(cloud);
        seg.segment(*inliers, *coefficients);

        if (inliers->indices.empty()) {
            std::cerr << "未检测到更多平面:"<<plane_num << std::endl;
            break;
        }

        // 提取当前平面
        pcl::PointCloud<PointType>::Ptr plane_cloud(new pcl::PointCloud<PointType>);
        pcl::PointCloud<PointType>::Ptr filtered_cloud (new pcl::PointCloud<PointType>);
        extract.setInputCloud(cloud);
        extract.setIndices(inliers);
        extract.setNegative(false); // 提取平面内点
        extract.filter(*filtered_cloud);
         
        plane_cloud = filtered_cloud;
        if (filtered_cloud->empty()) {
            std::cerr << "未提取到更多平面:"<<plane_num << std::endl;
            break;
        }
        /////////////////////////////start//////////////////////////
        // ----------------- 条件1：法向量垂直度检查 -----------------
        // 过滤参数配置
        const float vertical_threshold = 0.85;     // 法向量Z分量阈值（绝对值）
        const float z_variation_threshold = 0.2;   // Z值最大变化量（米）

        float normal_z = fabs(coefficients->values[2]); // 法向量Z分量绝对值
        bool is_horizontal = (normal_z > vertical_threshold);

        // ----------------- 条件2：Z值变化量检查 -----------------
        float min_z = std::numeric_limits<float>::max();
        float max_z = -std::numeric_limits<float>::max();
        bool b_nearObject = false;
        // float min_distance_sq = std::numeric_limits<float>::max();
        for (const auto& point : plane_cloud->points) {
            if (point.z < min_z) min_z = point.z;
            if (point.z > max_z) max_z = point.z;

            ///to base point distace,get near pointcloud object
            float dist_sq = (point.x * point.x + point.y * point.y + point.z * point.z);
            if ( dist_sq < min_distance_sq  && dist_sq > 1e-6f ) {
                min_distance_sq = dist_sq;
                
                b_nearObject = true;
            }
        }
        float z_variation = max_z - min_z;
        bool is_flat = (z_variation < z_variation_threshold);
         
        // 从过滤后的点云中移除该平面
        ////////////////////end////////
        // 从原始点云中移除已检测平面点
        extract.setNegative(true); // 提取剩余点
        pcl::PointCloud<PointType>::Ptr temp_cloud(new pcl::PointCloud<PointType>);
        extract.filter(*temp_cloud);
        cloud.swap(temp_cloud);

        plane_num++;
        ////////////////////////////////
        // ----------------- 综合判断是否移除 -----------------
        if (is_horizontal && is_flat) {
            // std::cout << "移除平面 " 
            //           << " | 法向量Z: " << normal_z 
            //           << " | Z变化量: " << z_variation 
            //           << " | 点数: " << plane_cloud->size() 
            //           << std::endl;
        }else{
            ////remove outlier pointcloud
            pcl::PointCloud<PointType>::Ptr temp_filtered; 
            filtered_cloud = filterZMin(filtered_cloud,minZ,filter_z_height);

            // myRadiusOutlierRemovalFromPlane(temp_filtered,filtered_cloud);
            if(!filtered_cloud->empty()){
                // 保存当前平面
                clusters.push_back(filtered_cloud);
                ///current plane cloud object,it is near object
                if(b_nearObject){
                    nearestcloud = filtered_cloud;
                } 
            }
        }   
    }

    return clusters;
}
///////识别不同的障碍物
std::vector<pcl::PointCloud<PointType>::Ptr> euclideanCluster(pcl::PointCloud<PointType>::Ptr cloud, double clusterTolerance, int minSize, int maxSize) {
    pcl::search::KdTree<PointType>::Ptr tree(new pcl::search::KdTree<PointType>);
    tree->setInputCloud(cloud);

    std::vector<pcl::PointIndices> clusterIndices;
    pcl::EuclideanClusterExtraction<PointType> ec;
    ec.setClusterTolerance(clusterTolerance);
    ec.setMinClusterSize(minSize);
    ec.setMaxClusterSize(maxSize);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);
    ec.extract(clusterIndices);
    
    // 分割各簇
    std::vector<pcl::PointCloud<PointType>::Ptr> clusters;
    for (const auto& indices : clusterIndices) {
        pcl::PointCloud<PointType>::Ptr cloudCluster(new pcl::PointCloud<PointType>);
        for (const auto& index : indices.indices) {
            cloudCluster->points.push_back(cloud->points[index]);
        }
        cloudCluster->width = cloudCluster->points.size();
        cloudCluster->height = 1;
        cloudCluster->is_dense = true;
        clusters.push_back(cloudCluster);
    }
 
    return clusters;
}

////////找到最近的障碍物  计算每个聚类的质心，并找到离激光雷达最近的障碍物
PointType findNearestObstacle(const std::vector<pcl::PointCloud<PointType>::Ptr>& clusters) {
    PointType nearestObstacle;
    double minDistance = std::numeric_limits<double>::max();

    for (const auto& cluster : clusters) {
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*cluster, centroid);
        
        pcl::PointXYZINormal center;
        center.x = centroid[0];
        center.y = centroid[1];
        center.z = centroid[2];
        double distance = std::sqrt(center.x * center.x + center.y * center.y);

        if (distance < minDistance) {
            minDistance = distance;
            nearestObstacle = center;
        }
    }

    return nearestObstacle;
}
////计算最近障碍物的高度  对于最近的障碍物，计算其高度信息。这里假设高度为点云中所有点的Z坐标的最大值减去最小值。
double getObstacleHeight(pcl::PointCloud<PointType>::Ptr obstacle) {
    double minZ = std::numeric_limits<double>::max();
    double maxZ = std::numeric_limits<double>::lowest();
    if(obstacle==nullptr)
      return 0;
    for (const auto& point : obstacle->points) {
        if (point.z < minZ) minZ = point.z;
        if (point.z > maxZ) maxZ = point.z;
    }
    return maxZ - minZ;
    // return maxZ;
}
/// @brief 
/// @param 计算障碍物的宽度 
/// @return 
double getObstacleWidth(pcl::PointCloud<PointType>::Ptr cluster) {
    double minX = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();

    double minY = std::numeric_limits<double>::max();
    double maxY = std::numeric_limits<double>::lowest();
    
    if(cluster==nullptr)
      return 0;
    for (const auto& point : cluster->points) {
        ////x
        if (point.x < minX) {
            minX = point.x;
        }
        if (point.x > maxX) {
            maxX = point.x;
        }
        /////y
        if (point.y < minY) {
            minY = point.y;
        }
        if (point.y > maxY) {
            maxY = point.y;
        }
    }
    double widthX = maxX - minX;
    double widthY = maxY - minY;
    return widthX>widthY ? widthX : widthY;
}
 ////清洗无效点云
bool cleanPointCloud(PointCloudXYZI::Ptr source){
    pcl::PointCloud<PointType>::Ptr source_cloud_clean(new pcl::PointCloud<PointType>);
    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*source, *source_cloud_clean, indices);

    source = source_cloud_clean;

    return true;
}
// 适用场景：中等密度点云、分散噪声
//     参数调优：
//         setMeanK：若点云密度高（如室内场景），建议20-30；稀疏点云（如户外）可提升至50-100。
//         setStddevMulThresh：默认1.0过滤约5%离群点；若需更严格过滤，可设为0.5-0.8。
//适用场景：均匀密度点云，可有效去除分散噪声（如激光雷达的零星反射点）
void myStatisticalOutlierRemoval(pcl::PointCloud<PointType>::Ptr cloud,pcl::PointCloud<PointType>::Ptr cloud_filtered){
    // pcl::PointCloud<PointType>::Ptr cloud_filtered(new pcl::PointCloud<PointType>);
    pcl::StatisticalOutlierRemoval<PointType> sor;
    sor.setInputCloud(cloud);          // 输入原始点云
    sor.setMeanK(20);                  // 邻域分析点数（建议20-50）
    sor.setStddevMulThresh(0.2);       // 1.0 标准差倍数阈值（值越小，过滤越严格）
    sor.filter(*cloud_filtered);       // 输出滤波后点云
}
///////适用场景：局部密集离群点、稀疏区域噪声
///////////
    // 参数调优：
    //     小范围噪声（如传感器噪点）：半径0.2-0.5米，最小邻点3-5。
    //     大范围稀疏噪声（如漂浮物）：半径1.0-2.0米，邻点数10-20。

void myRadiusOutlierRemoval(pcl::PointCloud<PointType>::Ptr cloud,pcl::PointCloud<PointType>::Ptr cloud_filtered){
    pcl::RadiusOutlierRemoval<PointType> ror;
    ror.setInputCloud(cloud);
    ror.setRadiusSearch(0.07);         // 搜索半径（单位：米）
    ror.setMinNeighborsInRadius(50);   // 半径内最少邻点数（低于此值则视为离群点）
    ror.filter(*cloud_filtered);
}
/// @brief 
/////show all pcl
bool b_exit_td = false;
void view_show_fun(){
    // pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
    // initCamera(viewer);

     pcl::visualization::PCLVisualizer::Ptr viewer2(new pcl::visualization::PCLVisualizer("3D Viewer"));
    initCamera(viewer2);
    std::stringstream ss;
    ss << "near obstacle";
    std::unique_lock<std::mutex> lock_near_cloud(near_cloud_mutex);
    lock_near_cloud.unlock();
    int vp_1, vp_2,vp_3;
    viewer2->createViewPort(0.00, 0.0, 0.5, 1.0, vp_1); // Left viewport   
    viewer2->createViewPort(0.5, 0.0, 1.0, 1.0, vp_2); // Right viewport
    viewer2->addCoordinateSystem(0.1, "coordinate_system",vp_1);
    viewer2->addCoordinateSystem(0.1, "coordinate_system",vp_2);
    
    int r ,g,b;
    while (!viewer2->wasStopped() || !b_exit_td) {
        // 可视化 all object 显示 所有的对象点云
        viewer2->removeAllPointClouds();
        for (size_t i = 0; i < p_allobject_list.size(); i++) {
           ///生成[1, 255]的随机数
            r =  rand() % 255 ;
            g =  rand() % 255 ;
            b =  rand() % 255 ;
           
            pcl::visualization::PointCloudColorHandlerCustom<PointType> single_color2(p_allobject_list[i], r, g, b );
            std::stringstream ss2;
            ss2 << "obstacle" << i;
            // viewer2->removePointCloud(ss.str());
            lock_near_cloud.lock();
            viewer2->addPointCloud<PointType>(p_allobject_list[i], single_color2, ss2.str(),vp_1);
            lock_near_cloud.unlock();

            viewer2->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, ss2.str());
        }
        if(!p_raw_cloud->empty()){
            pcl::visualization::PointCloudColorHandlerCustom<PointType> raw_color(p_raw_cloud, 0, 255, 255);
            viewer2->removePointCloud("raw_pcl");
            lock_near_cloud.lock();
            viewer2->addPointCloud<PointType>(p_raw_cloud, raw_color, "raw_pcl", vp_1);
            lock_near_cloud.unlock();
            viewer2->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "raw_pcl");
        }

        /////显示最近阈值内的点云
        if(!p_nearobject_cloud->empty()){
            //show all plc  p_nearobject_cloud
            //  可视化
            //  移除所有点云
             ///白色:RGB255，255，255）Green(0, 255, 0) 黄色:Yellow( 255,255,0 ) GRE
            pcl::visualization::PointCloudColorHandlerCustom<PointType> single_color2(p_nearobject_cloud, 255, 255, 255);
            viewer2->removePointCloud("all_pcl");
            lock_near_cloud.lock();
            viewer2->addPointCloud<PointType>(p_nearobject_cloud, single_color2, "all_pcl",vp_2);
            lock_near_cloud.unlock();
            viewer2->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "all_pcl");
        }
        viewer2->spinOnce(500);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
#endif // BLOBAL_H
