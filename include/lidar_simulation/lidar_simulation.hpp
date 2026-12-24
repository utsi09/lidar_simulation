#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "lidar_math.hpp"
#include <cstring>
#include <functional>
#include <chrono>
#include <random>
#include "lidar_config.hpp"
#include <limits>
#include <algorithm>
#include <cmath>
#include "lidar_pose.hpp"
#include "tf_buffer.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"




using namespace std::chrono_literals;

class LidarPublisher : public rclcpp::Node{
    public:
        LidarPublisher() : Node("lidar_publisher"){ 
            config.point_size = this->declare_parameter<int>("lidar.point_size", 60000);
            config.hz = this->declare_parameter<double>("lidar.frequency", 20.0);
            config.channel = this->declare_parameter<int>("lidar.channel", 128);
            config.min_range = this->declare_parameter<double>("lidar.min_range", 0.05);
            config.max_range = this->declare_parameter<double>("lidar.max_range", 50.0);
            config.horizontal_angle = this->declare_parameter<int>("lidar.horizontal_angle", 360);
            config.vertical_angle = this->declare_parameter<int>("lidar.vertical_angle", 105);
            config.wall_size = this->declare_parameter<int>("map.wall_size", 100);
            config.map_size = this->declare_parameter<int>("map.map_size", 30);
            init_msg();
            lidar_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/simulation/lidar/points", 10
            );
            timer_ = this->create_wall_timer(
                std::chrono::duration<double>(1.0 / config.hz), 
                std::bind(&LidarPublisher::lidar_callback,this)
            );
            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        }

    private:
        void init_msg(){
            msg.header.frame_id = "simulation_lidar";
            msg.height = 1;
            msg.width = config.point_size;
            msg.fields.resize(4); // xyzi
            msg.fields[0].name = "x";
            msg.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
            msg.fields[0].count = 1;
            msg.fields[0].offset = 0;

            msg.fields[1].name = "y";
            msg.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
            msg.fields[1].count = 1;
            msg.fields[1].offset = 4;

            msg.fields[2].name = "z";
            msg.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
            msg.fields[2].count = 1;
            msg.fields[2].offset = 8;

            msg.fields[3].name = "intensity";
            msg.fields[3].datatype = sensor_msgs::msg::PointField::FLOAT32;
            msg.fields[3].count = 1;
            msg.fields[3].offset = 12;

            msg.point_step = 16;
            msg.row_step = msg.point_step * msg.width;
            msg.data.resize(msg.row_step * msg.height);
            msg.is_bigendian = false;
            msg.is_dense = true;
        }

        void lidar_callback(){
            LidarPose lidar_pose;
            try{
                auto tf_ = tf_buffer_->lookupTransform(
                "base_link",
                "simulation_lidar",
                tf2::TimePointZero
                );
                lidar_pose.x = tf_.transform.translation.x;
                lidar_pose.y = tf_.transform.translation.y;
                lidar_pose.z = tf_.transform.translation.z;
            }catch(const tf2::TransformExeption& ex){
                RCLCPP_WARN(this->get_logger(), "%s", ex.what());
                return;
            }
            
            msg.header.stamp = this->now();
            msg.is_dense = true;
            for(int i=0; i < config.point_size; i++){ //포인트 만들기
                int offset = i * msg.point_step; //바이트 위치 오프셋
                PointXYZ pt = get_realistic_raycast(i, config, lidar_pose);
                if(std::isnan(pt.intensity)){
                    msg.is_dense = false; //유효하지않은 좌표 포함 가능
                }
                memcpy(&msg.data[offset], &pt.x, 4);
                memcpy(&msg.data[offset + 4], &pt.y, 4);
                memcpy(&msg.data[offset + 8], &pt.z, 4);
                memcpy(&msg.data[offset + 12], &pt.intensity, 4);
            }
            lidar_pub_->publish(msg);
        }
        sensor_msgs::msg::PointCloud2 msg;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
        LidarConfig config;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};
