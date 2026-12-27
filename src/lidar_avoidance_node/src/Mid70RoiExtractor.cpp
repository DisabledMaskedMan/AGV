#include <ros/ros.h>
#include <livox_ros_driver/CustomMsg.h>          // Mid360自定义消息（ROS1版）
#include <livox_ros_driver2/CustomMsg.h> 
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/filter.h>                  // 用于 removeNaNFromPointCloud
#include "logFile.hpp"
#include "lidar_avoidance_node/plcmsg.h"

#include <pcl/common/common.h>          // 用于 getMinMax3D
#include <limits>                       // 用于 std::numeric_limits
 
// 定义点云类型（包含强度与法线，便于扩展）
typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

class Mid70RoiExtractor
{
public:
    Mid70RoiExtractor(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : nh_(nh), pnh_(pnh)
    {
        ///当前雷达坐标系自定义名称 cur_frame
        pnh_.param<std::string>("frame", cur_frame, "livox_frame");
        // ========== 读取第一个 ROI 参数（原有） ==========
        pnh_.param<double>("roi_x_min", roi1_x_min_, -10.0);
        pnh_.param<double>("roi_x_max", roi1_x_max_,  10.0);
        pnh_.param<double>("roi_y_min", roi1_y_min_, -10.0);
        pnh_.param<double>("roi_y_max", roi1_y_max_,  10.0);
        pnh_.param<double>("roi_z_min", roi1_z_min_,  -5.0);
        pnh_.param<double>("roi_z_max", roi1_z_max_,   5.0);

        pnh_.param<double>("box1_color_r", box1_color_r_, 0.0);
        pnh_.param<double>("box1_color_g", box1_color_g_, 1.0);
        pnh_.param<double>("box1_color_b", box1_color_b_, 0.0);
        pnh_.param<double>("box1_color_a", box1_color_a_, 0.3);

        ROS_INFO("ROI-1 scope: x[%.2f,%.2f], y[%.2f,%.2f], z[%.2f,%.2f]",
                 roi1_x_min_, roi1_x_max_, roi1_y_min_, roi1_y_max_, roi1_z_min_, roi1_z_max_);
        ROS_INFO("ROI-1 color: R=%.2f, G=%.2f, B=%.2f, A=%.2f",
                 box1_color_r_, box1_color_g_, box1_color_b_, box1_color_a_);

        // ========== 读取第二个 ROI 参数（新增） ==========
        pnh_.param<double>("roi2_x_min", roi2_x_min_, -5.0);
        pnh_.param<double>("roi2_x_max", roi2_x_max_,  5.0);
        pnh_.param<double>("roi2_y_min", roi2_y_min_, -2.0);
        pnh_.param<double>("roi2_y_max", roi2_y_max_,  2.0);
        pnh_.param<double>("roi2_z_min", roi2_z_min_, -1.0);
        pnh_.param<double>("roi2_z_max", roi2_z_max_,  1.0);

        pnh_.param<double>("box2_color_r", box2_color_r_, 1.0);
        pnh_.param<double>("box2_color_g", box2_color_g_, 0.0);
        pnh_.param<double>("box2_color_b", box2_color_b_, 0.0);
        pnh_.param<double>("box2_color_a", box2_color_a_, 0.3);

        ROS_INFO("ROI-2 scope: x[%.2f,%.2f], y[%.2f,%.2f], z[%.2f,%.2f]",
                 roi2_x_min_, roi2_x_max_, roi2_y_min_, roi2_y_max_, roi2_z_min_, roi2_z_max_);
        ROS_INFO("ROI-2 color: R=%.2f, G=%.2f, B=%.2f, A=%.2f",
                 box2_color_r_, box2_color_g_, box2_color_b_, box2_color_a_);

        // ========== 读取雷达标识参数（用于日志） ==========
        pnh_.param<int>("lid_direction", lid_direction_, 1);
        pnh_.param<std::string>("lid_topic", lid_topic_, "/livox/lidar");
        pnh_.param<int>("regional_points_threshold",regional_points_threshold,5 );
        // ========== 初始化日志（单例） ==========
        std::string map_file_path;
        nh_.param<std::string>("common/map_file_path", map_file_path, "/livox/lidar");
        logFile::getInstance(map_file_path, &nh, 2,lid_direction_)->writeInfoInFile("mlio2 lidar avoidance node start!");
        
        // 读取距离计算参考轴，默认使用 X 轴平面（即计算点到 X=0 平面的距离）
        pnh_.param<int>("distance_axis", distance_axis_, 0);
        if (distance_axis_ < 0 || distance_axis_ > 2) {
            ROS_WARN("distance_axis parameter out of range [0,2], reset to 0 (X-axis)");
            distance_axis_ = 0;
        }
        ROS_INFO("Distance reference axis: %s", 
                distance_axis_ == 0 ? "X" : (distance_axis_ == 1 ? "Y" : "Z"));

        // ========== 创建订阅与发布 ==========
        // 订阅原始雷达数据
        sub_ = nh_.subscribe<livox_ros_driver::CustomMsg>(
            lid_topic_, 10, &Mid70RoiExtractor::callback, this);

        // ROI-1 发布器（话题名保留原有）
        roi1_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("roi_points", 10);
        marker1_pub_ = nh_.advertise<visualization_msgs::Marker>("roi_box_marker", 10);

        // ROI-2 发布器（新增话题）
        roi2_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("roi2_points", 10);
        marker2_pub_ = nh_.advertise<visualization_msgs::Marker>("roi2_box_marker", 10);

        ////障碍物发布话题
        obstacle_pub = nh.advertise<lidar_avoidance_node::plcmsg>("/obstacle_topic", 10);

        ////原始点云发布器
        all_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/livox/cloud", 10);
    }

private:
    // ========== 辅助函数：将 CustomMsg 转为 PCL 点云 ==========
    void convertMid70CustomToPCL(const livox_ros_driver::CustomMsgConstPtr& msg,
                                  PointCloudXYZI& cloud)
    {
        cloud.clear();
        cloud.reserve(msg->points.size());

        for (const auto& pt : msg->points) {
            PointType p;
            p.x = pt.x;
            p.y = pt.y;
            p.z = pt.z;
            p.intensity = static_cast<float>(pt.reflectivity);
            // 法线、曲率暂时置零
            p.normal_x = p.normal_y = p.normal_z = 0.0f;
            p.curvature = 0.0f;
            cloud.push_back(p);
        }
        cloud.width = cloud.size();
        cloud.height = 1;
        cloud.is_dense = true;    
    }
    // 原始点云发布函数
    void publishAllCloud(const PointCloudXYZI& cloud, const std_msgs::Header& header) {
        sensor_msgs::PointCloud2 ros_cloud;
        pcl::toROSMsg(cloud, ros_cloud);          // 转换
        ros_cloud.header = header;
        ros_cloud.header.frame_id = cur_frame;
        all_cloud_pub_.publish(ros_cloud);
    }
    // ========== 辅助函数：去除点云中的 NaN 点（修复版） ==========
    PointCloudXYZI::Ptr cleanPointCloud(const PointCloudXYZI::Ptr& input)
    {
        PointCloudXYZI::Ptr output(new PointCloudXYZI);
        std::vector<int> indices;
        // removeNaNFromPointCloud 会返回去除 NaN 后的点云，并输出有效索引
        pcl::removeNaNFromPointCloud(*input, *output, indices);
        return output;
    }
    /**
     * @brief 计算点云的统计特征
     * @param cloud 输入点云
     * @param width   输出：x方向跨度（米）
     * @param height  输出：z方向跨度（米）
     * @param min_dist 输出：点云中所有点到指定坐标轴垂直平面（过原点）的最小距离（米）
     *                 该平面由成员变量 distance_axis_ 决定：
     *                 0 → 平面 X=0，距离 = |x|
     *                 1 → 平面 Y=0，距离 = |y|
     *                 2 → 平面 Z=0，距离 = |z|
     */
    void computeROIStatistics(const PointCloudXYZI& cloud,
                            double& width, double& height, double& min_dist)
    {
        if (cloud.empty()) {
            width = height = min_dist = 0.0;
            return;
        }

        // 1) 计算包围盒（用于宽度和高度）
        Eigen::Vector4f min_pt, max_pt;
        pcl::getMinMax3D(cloud, min_pt, max_pt);
        width  = max_pt[1] - min_pt[1];   // y方向跨度
        height = max_pt[2] - min_pt[2];   // z方向跨度
       
         
        // 2) 计算点到指定坐标轴垂直平面的最小距离（过原点）
        min_dist = std::numeric_limits<double>::max();
        for (const auto& pt : cloud.points) {
            double dist = 0.0;
            switch (distance_axis_) {
                case 0:  // X轴平面 (X=0)
                    dist = std::fabs(pt.x);
                    break;
                case 1:  // Y轴平面 (Y=0)
                    dist = std::fabs(pt.y);
                    break;
                case 2:  // Z轴平面 (Z=0)
                    dist = std::fabs(pt.z);
                    break;
                default:
                    dist = std::fabs(pt.x); // fallback to X
                    break;
            }
            if (dist < min_dist) min_dist = dist;
        }
        // 点云非空，min_dist 一定被更新
    }
    // ========== 通用函数：裁剪 ROI 并发布点云 + 包围盒 ==========
    void processAndPublishROI(const PointCloudXYZI::Ptr& full_cloud,
                              const std_msgs::Header& header,
                              double x_min, double x_max,
                              double y_min, double y_max,
                              double z_min, double z_max,
                              double color_r, double color_g, double color_b, double color_a,
                              ros::Publisher& cloud_pub,
                              ros::Publisher& marker_pub,
                              lidar_avoidance_node::plcmsg &obstacle_topic_msg,int regional_id)
    {
        // 1) 裁剪点云
        pcl::CropBox<PointType> crop;
        crop.setInputCloud(full_cloud);
        Eigen::Vector4f min_pt(x_min, y_min, z_min, 0);
        Eigen::Vector4f max_pt(x_max, y_max, z_max, 0);
        crop.setMin(min_pt);
        crop.setMax(max_pt);
        crop.setKeepOrganized(false);

        PointCloudXYZI cloud_roi;
        crop.filter(cloud_roi);

      
        
        // 计算统计信息
        double width, height, min_dist;
        computeROIStatistics(cloud_roi, width, height, min_dist);
        ////话题数据填充 单位米转换成厘米
        obstacle_topic_msg.obstacle_width = width*100;
        obstacle_topic_msg.obstacle_height = height*100;
        obstacle_topic_msg.obstacle_distance = min_dist*100;

        //  ROS_INFO("width= %d,height =%d,min_dist =%d",
        //          obstacle_topic_msg.obstacle_width,obstacle_topic_msg.obstacle_height,obstacle_topic_msg.obstacle_distance);

        ////设置雷达的方位 
       ///3:left_front   4:right_front  5:left_back   6:right_back    ------  1:mid360 back  2:mid360 front 
        obstacle_topic_msg.lid_direction = lid_direction_;
        //警示区
        if(regional_id == 1){
            ////使用regional_points_threshold 区域点云阈值，避免蚊虫 离群 微量点云的影响
            if(cloud_roi.size()>regional_points_threshold){
                ///该区域有点云数据  警示状态
                obstacle_topic_msg.lid_status = 3;
            }
        } 
        ///停止区
        if(regional_id == 2){
            ////使用regional_points_threshold 区域点云阈值，避免蚊虫 离群 微量点云的影响
            if(cloud_roi.size()>regional_points_threshold){
                ///该区域有点云数据  障碍物状态  
                obstacle_topic_msg.lid_status = 2;
            }
        }
        // 2) 发布点云
        sensor_msgs::PointCloud2 roi_msg;
        pcl::toROSMsg(cloud_roi, roi_msg);
        roi_msg.header = header;               // 直接复用输入消息的时间戳和 frame_id
        roi_msg.header.frame_id = cur_frame;
        cloud_pub.publish(roi_msg);

        // 3) 发布包围盒 Marker
        visualization_msgs::Marker box;
        box.header = header;
        box.ns = "roi_box";
        box.header.frame_id = cur_frame;
        box.id = 0;                            // 若多个 Marker 共用一个 ns，id 需区分，这里各发布器独立，id 可相同
        box.type = visualization_msgs::Marker::CUBE;
        box.action = visualization_msgs::Marker::ADD;

        box.pose.position.x = (x_min + x_max) / 2.0;
        box.pose.position.y = (y_min + y_max) / 2.0;
        box.pose.position.z = (z_min + z_max) / 2.0;
        box.pose.orientation.w = 1.0;          // 无旋转

        box.scale.x = x_max - x_min;
        box.scale.y = y_max - y_min;
        box.scale.z = z_max - z_min;

        box.color.r = color_r;
        box.color.g = color_g;
        box.color.b = color_b;
        box.color.a = color_a;

        box.lifetime = ros::Duration(0.0);     // 永久显示，每次回调刷新
        marker_pub.publish(box);
    }

    // ========== 主回调函数 ==========
    void callback(const livox_ros_driver::CustomMsgConstPtr& msg)
    {
        // 1) 将原始数据转为 PCL 点云
        PointCloudXYZI cloud_full;
        convertMid70CustomToPCL(msg, cloud_full);
        // // 在 convertMid70CustomToPCL 之后
        // Eigen::Vector4f min_pt_all, max_pt_all;
        // pcl::getMinMax3D(cloud_full, min_pt_all, max_pt_all);
        // ROS_INFO("Full cloud: x[%.2f, %.2f], y[%.2f, %.2f], z[%.2f, %.2f]",
        //         min_pt_all[0], max_pt_all[0],
        //         min_pt_all[1], max_pt_all[1],
        //         min_pt_all[2], max_pt_all[2]);
        // 发布原始点云
        publishAllCloud(cloud_full, msg->header);

        // 2) 清理 NaN 点（有效点云指针）
        PointCloudXYZI::Ptr clean_cloud = cleanPointCloud(cloud_full.makeShared());
        
        lidar_avoidance_node::plcmsg obstacle_topic_msg;
        ///没有障碍物: 正常区域 ,初始状态时正常 可行状态
        obstacle_topic_msg.lid_status = 1;
        
        
       

        /////先警示 ->再 停止，停止的优先度最高
        // 3) 处理 ROI-1（警示区）
        processAndPublishROI(clean_cloud, msg->header,
                             roi1_x_min_, roi1_x_max_,
                             roi1_y_min_, roi1_y_max_,
                             roi1_z_min_, roi1_z_max_,
                             box1_color_r_, box1_color_g_, box1_color_b_, box1_color_a_,
                             roi1_pub_, marker1_pub_,obstacle_topic_msg,1);

        // 4) 处理 ROI-2（停止区）: 优先度最高
        processAndPublishROI(clean_cloud, msg->header,
                             roi2_x_min_, roi2_x_max_,
                             roi2_y_min_, roi2_y_max_,
                             roi2_z_min_, roi2_z_max_,
                             box2_color_r_, box2_color_g_, box2_color_b_, box2_color_a_,
                             roi2_pub_, marker2_pub_,obstacle_topic_msg,2);
        
        ///publish topic 
        obstacle_pub.publish(obstacle_topic_msg);

        ///refresh avoidance lidar mid360 status(7:back 8:front):  (7 8)1: on line
        int lidar_status = obstacle_topic_msg.lid_direction*10+1;
        logFile::getInstance()->setLidarStatus_avoidance(lidar_status);
    }

    // ========== 成员变量 ==========
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Subscriber sub_;

    // ROI-1 参数
    double roi1_x_min_, roi1_x_max_, roi1_y_min_, roi1_y_max_, roi1_z_min_, roi1_z_max_;
    double box1_color_r_, box1_color_g_, box1_color_b_, box1_color_a_;
    ros::Publisher roi1_pub_, marker1_pub_;

    // ROI-2 参数（新增）
    double roi2_x_min_, roi2_x_max_, roi2_y_min_, roi2_y_max_, roi2_z_min_, roi2_z_max_;
    double box2_color_r_, box2_color_g_, box2_color_b_, box2_color_a_;
    ros::Publisher roi2_pub_, marker2_pub_;
    ros::Publisher all_cloud_pub_;

    ros::Publisher obstacle_pub;

    // 雷达标识（仅用于日志）
    int lid_direction_;
    std::string lid_topic_;
    
    int regional_points_threshold;

    //用于计算距离的参考轴（0:X轴平面, 1:Y轴平面, 2:Z轴平面）
    int distance_axis_;

    ///当前雷达坐标系的名称
    std::string cur_frame;
};

// ==================== main ====================
int main(int argc, char** argv)
{
    ros::init(argc, argv, "mid360_roi_extractor");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    Mid70RoiExtractor node(nh, pnh);
    ros::spin();

    return 0;
}