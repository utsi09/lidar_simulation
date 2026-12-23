#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "lidar_math.hpp"
#include <cstring>
#include <functional>
#include <chrono>
#include <random>


using namespace std::chrono_literals;

class LidarPublisher : public rclcpp::Node{
    public:
        LidarPublisher() : Node("lidar_publisher"){ 
            point_size = this->declare_parameter<int>("point_size", 60000);
            hz = this->declare_parameter<float>("frequency", 20);
            channel = this->declare_parameter<int>("channel", 20);
            min_range = this->declare_parameter<float>("min_range", 20);
            max_range = this->declare_parameter<float>("max_range", 20);
            Horizontal_angle = this->declare_parameters<int>("Horizontal_angle", 500);
            Vertical_angle = this->declare_parameters<int>("Vertical_angle", 500);
            wall_size = this->declare_parameters<int>("wall_size", 100);
            map_size = this->declare_parameters<int>("map_size", 100);
            init_msg();
            lidar_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/simulation/lidar/points", 10
            );
            timer_ = this->create_wall_timer(
                std::chrono::duration<double>(1.0 / hz), 
                std::bind(&LidarPublisher::lidar_callback,this)
            );
            build_map();
        }

    private:
        void init_msg(){
            msg.header.frame_id = "simulation_lidar";
            msg.height = 1;
            msg.width = point_size;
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
                int offset = i * msg.point_step; //바이트 위치 오프셋
                vector<float>& pt = get_realistic_raycast(i);
                float inten = static_cast<float>(min(i, 100));
                memcpy(&msg.data[offset], &pt[0], 4);
                memcpy(&msg.data[offset + 4], &pt[1], 4);
                memcpy(&msg.data[offset + 8], &pt[2], 4);
                memcpy(&msg.data[offset + 12], &inten, 4);
            }
            lidar_pub_->publish(msg);
        }
        sensor_msgs::msg::PointCloud2 msg;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
        //lidar
        int channel;
        int point_size;
        float hz;
        float min_range;
        float max_range;
        int horizontal_angle;
        int vertical_angle;
        //map
        int map_size;
        int wall_size;
        int map_round; // 맵 가장자리
};
