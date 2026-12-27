#include "utils.h"


// 计算一个点云的质心
PointType computeCentroid(const pcl::PointCloud<PointType>::Ptr& cloud) {
    Eigen::Vector4f centroid;
    if (cloud->points.empty()) {
        centroid.setZero();
       
        pcl::PointXYZINormal center;
        center.x = centroid[0];
        center.y = centroid[1];
        center.z = centroid[2];
        
        return center;
    }

    pcl::compute3DCentroid(*cloud, centroid);

     
    pcl::PointXYZINormal center;
        center.x = centroid[0];
        center.y = centroid[1];
        center.z = centroid[2];
    return center;
}

// 找到最近的集群
pcl::PointCloud<PointType>::Ptr findNearestCluster(const std::vector<pcl::PointCloud<PointType>::Ptr>& clusters, const PointType& nearestObstacle) {
    if (clusters.empty()) {
        return nullptr; // 如果没有集群，返回空指针
    }

    double minDistance = std::numeric_limits<double>::max();
    pcl::PointCloud<PointType>::Ptr nearestCluster = nullptr;

    for (const auto& cluster : clusters) {
        PointType centroid = computeCentroid(cluster);
        double distance = pcl::euclideanDistance(centroid, nearestObstacle);

        if (distance < minDistance) {
            minDistance = distance;
            nearestCluster = cluster;
        }
    }

    return nearestCluster;
}
