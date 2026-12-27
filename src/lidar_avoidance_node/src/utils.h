#ifndef UTILS_H
#define UTILS_H

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vector>
#include <pcl/common/centroid.h>
#include <pcl/common/distances.h>
#include <limits>
typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

// 声明 findNearestCluster 函数
pcl::PointCloud<PointType>::Ptr findNearestCluster(const std::vector<pcl::PointCloud<PointType>::Ptr>& clusters, const PointType& nearestObstacle);

#endif // UTILS_H
