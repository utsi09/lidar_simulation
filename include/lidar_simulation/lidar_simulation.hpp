#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "lidar_math.hpp"
#include <cstring>
#include <functional>
#include <chrono>
#include <random>


using namespace std::chrono_literals;
#define POINT_SIZE 4000

class LidarPublisher : public rclcpp::Node{
    public:
        LidarPublisher() : Node("lidar_publisher"){
            init_msg();
            lidar_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/simulation/lidar/points", 10
            );
            timer_ = this->create_wall_timer(50ms, std::bind(&LidarPublisher::lidar_callback,this));
        }

    private:
        void init_msg(){
            msg.header.frame_id = "simulation_lidar";
            msg.height = 1;
            msg.width = POINT_SIZE;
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
            msg.header.stamp = this->now();
            for(int i=0; i<POINT_SIZE; i++){ //포인트 만들기
                float inten = static_cast<float>(i);
                vector<float> pt = get_realistic_raycast(i);
                float x = pt[0];
                float y = pt[1];
                float z = pt[2];
                int offset = i * msg.point_step;
                memcpy(&msg.data[offset], &x, 4);
                memcpy(&msg.data[offset + 4], &y, 4);
                memcpy(&msg.data[offset + 8], &z, 4);
                memcpy(&msg.data[offset + 12], &inten, 4);
            }
            lidar_pub_->publish(msg);
        }
        sensor_msgs::msg::PointCloud2 msg;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
};
