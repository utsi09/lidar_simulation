#pragma once
#include <vector>
#include <cmath>
#include <numbers>
#include "lidar_config.hpp"
#include <vector>

struct PointXYZ{
    double x;
    double y;
    double z;
};


struct Box{
    std::vector<int> min_box;
    std::vector<int> max_box;
};
std::vector<Box> boxes;

inline void make_obstacles(){
    Box ob1;
    ob1.min_box={10,10,0}; //직사각형 형태
    ob1.max_box={15,13,3};
    boxes.push_back(ob1);
    return;
}

inline std::vector<float> get_realistic_raycast(int idx, const LidarConfig& config){
    int horizontal_num = (config.point_size + config.channel - 1) / config.channel; // 60000 / 128 = 수평 선 개수
    float horizontal_angle_offset = 
    static_cast<float>(config.horizontal_angle) / horizontal_num; //수평 각도 오프셋 0.7675

    float vertical_angle_offset = 
    static_cast<float>(config.vertical_angle) / (config.channel - 1); //수직 각도 오프셋 0.82677

    // idx로 각도 구하기
    float phi = idx / config.channel * horizontal_angle_offset; // 수평 회전 인덱스 * 각도
    phi = phi * std::numbers::pi / 180.0; //radian 

    float theta = (config.vertical_angle / 2.0) - (idx % config.channel * vertical_angle_offset);
    theta = theta * std::numbers::pi / 180.0; //radian

    float x_dir = cos(phi) * cos(theta);
    float y_dir = cos(phi) * sin(theta);
    float z_dir = sin(phi); 


    float real_x = config.map_size * cos(phi);
    float real_y = config.map_size * sin(phi);
    float real_z = config.map_size * tan(theta);

    float pt_distance = config.map_size / cos(theta);
    
    if(pt_distance < config.min_range || pt_distance > config.max_range) return {}; //감지거리 초과
    if(real_z > config.wall_size) return {}; //벽 높이

    real_z = std::max(real_z , 0.0f); //바닥

    float intensity = (pt_distance - config.min_range) /
                    (config.max_range - config.min_range) * 100;

    return {real_x, real_y, real_z, intensity};
}
