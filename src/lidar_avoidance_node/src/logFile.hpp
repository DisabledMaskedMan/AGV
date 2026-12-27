#ifndef __LOG_FILE__
#define __LOG_FILE__

#include <iostream>
#include <omp.h>
#include <mutex>
#include <math.h>
#include <ostream>
#include <thread>
#include <fstream>
#include <chrono>
#include <iomanip>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

class logFile {
public:
    logFile() {
        typenum = 0;
        imu_status = 10;
        lidar_front_left = 11;
        lidar_front_right = 21;
        lidar_back_left = 31;
        lidar_back_right = 41;
        mid360_front = 81;
        mid360_back = 71;
        current_lidar_id = 0;
        p_nh = nullptr;
    }

    ~logFile() {
        pose_file.close();
    }

private:
    std::fstream pose_file;
    std::string root_dir;
    static logFile* instance;

    rclcpp::TimerBase::SharedPtr log_timer;
    rclcpp::Node* p_nh;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr imu_lidar_status_pub;
    int imu_status, lidar_status;
    int lidar_front_left, lidar_front_right, lidar_back_left, lidar_back_right, mid360_front, mid360_back;
    int current_lidar_id;
    int typenum;

private:
    void witeTimeInFile() {
        auto now = std::chrono::system_clock::now();
        time_t t = std::chrono::system_clock::to_time_t(now);
        tm* local = std::localtime(&t);

        int hour = local->tm_hour;
        int minute = local->tm_min;
        int second = local->tm_sec;

        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()) % 1000;
        pose_file << hour << ":" << minute << ":" << second << "." << ms.count() << std::endl;
    }

public:
    void setPointCloudDataRootDir(std::string root_dir2) {
        root_dir = root_dir2;
        std::string path;
        if (typenum == 0) {
            path = std::string(root_dir + "/map/log/mappinglogfile.txt");
        } else if (typenum == 1) {
            path = std::string(root_dir + "/map/log/locatemappinglogfile.txt");
        } else if (typenum == 2) {
            path = std::string(root_dir + "/map/log/mappinglogfileAvoidance" + std::to_string(current_lidar_id) + ".txt");
        }

        pose_file.open(path, std::ios::out | std::ios::app);
        if (!pose_file.is_open()) {
            std::cerr << "无法打开文件：" << path << std::endl;
            return;
        }
    }

    static logFile* getInstance(std::string root_dir2 = "", rclcpp::Node* ph = nullptr, int typenum2 = 0, int lid_direction_ = 0) {
        if (!instance) {
            instance = new logFile();
            instance->typenum = typenum2;
            instance->setCurrentLidarId_avoidance(lid_direction_);
            instance->setRoseNodeHandle_avoidance(ph);
            instance->setPointCloudDataRootDir(root_dir2);
        }
        return instance;
    }

    void setInstance_avoidance(std::string root_dir2 = "", rclcpp::Node* ph = nullptr, int typenum2 = 0) {
        this->typenum = typenum2;
        this->setRoseNodeHandle_avoidance(ph);
        this->setPointCloudDataRootDir(root_dir2);
    }

    void writeInfoInFile(std::string info) {
        witeTimeInFile();
        pose_file << info << std::endl;
    }

    void setCurrentLidarId_avoidance(int value) {
        current_lidar_id = value;
    }

    void setLidarStatus_avoidance(int value) {
        int lidar_id = value;
        if (lidar_id == 11) {
            lidar_front_left = value;
        } else if (lidar_id == 21) {
            lidar_front_right = value;
        } else if (lidar_id == 31) {
            lidar_back_left = value;
        } else if (lidar_id == 41) {
            lidar_back_right = value;
        } else if (lidar_id == 81) {
            mid360_front = value;
        } else if (lidar_id == 71) {
            mid360_back = value;
        }
    }

    void lidarStatusPublist_avoidance() {
        if (current_lidar_id == 8) {
            std_msgs::msg::Int32 int_msg360;
            int_msg360.data = mid360_front;
            imu_lidar_status_pub->publish(int_msg360);
        } else if (current_lidar_id == 7) {
            std_msgs::msg::Int32 int_msg360;
            int_msg360.data = mid360_back;
            imu_lidar_status_pub->publish(int_msg360);
        } else if (current_lidar_id == 1) {
            std_msgs::msg::Int32 int_msg1;
            int_msg1.data = lidar_front_left;
            imu_lidar_status_pub->publish(int_msg1);
        } else if (current_lidar_id == 2) {
            std_msgs::msg::Int32 int_msg2;
            int_msg2.data = lidar_front_right;
            imu_lidar_status_pub->publish(int_msg2);
        } else if (current_lidar_id == 3) {
            std_msgs::msg::Int32 int_msg3;
            int_msg3.data = lidar_back_left;
            imu_lidar_status_pub->publish(int_msg3);
        } else if (current_lidar_id == 4) {
            std_msgs::msg::Int32 int_msg4;
            int_msg4.data = lidar_back_right;
            imu_lidar_status_pub->publish(int_msg4);
        }
    }

    void timerCallback_avoidance() {
        lidarStatusPublist_avoidance();
        mid360_front = 80;
        mid360_back = 70;
        lidar_front_left = 10;
        lidar_front_right = 20;
        lidar_back_left = 30;
        lidar_back_right = 40;
    }

    void setRoseNodeHandle_avoidance(rclcpp::Node* ph) {
        p_nh = ph;
        if (p_nh == nullptr) {
            return;
        }
        std::cout << "timerCallback_avoidance:" << std::endl;
        imu_lidar_status_pub = p_nh->create_publisher<std_msgs::msg::Int32>("/mapping_and_locate_state", 20);
        log_timer = p_nh->create_wall_timer(std::chrono::seconds(1), std::bind(&logFile::timerCallback_avoidance, this));
    }
};

logFile* logFile::instance = nullptr;

#endif