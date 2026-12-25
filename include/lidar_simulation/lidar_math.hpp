#pragma once
#include <vector>
#include <cmath>
#include <numbers>
#include "lidar_config.hpp"
#include <vector>
#include <limits>

#include "lidar_pose.hpp"
#include "obstacle_info.hpp"

struct PointXYZ{
    float x;
    float y;
    float z;
    float intensity;
};


struct Box{
    std::vector<int> min_box;
    std::vector<int> max_box;
};
std::vector<Box> boxes;


inline PointXYZ get_realistic_raycast(int idx, const LidarConfig& config, const LidarPose& lidar_pos){
    PointXYZ pt;
    circle_obstacle ob1;
    circle_obstacle ob2;
    ob2.x = -3;
    ob2.y = -5;
    ob2.z = 2;
    ob2.r = 2;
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

    float x_dir = cos(theta) * cos(phi);
    float y_dir = cos(theta) * sin(phi);
    float z_dir = sin(theta); 

    float inf = std::numeric_limits<float>::infinity();
    float nan = std::numeric_limits<float>::quiet_NaN();

    float t_sphere = inf;
    float t_sphere2 = inf;
    float t_wall = inf;
    float t_ground = inf;

    float R = config.map_size;

    //구체
    {   
        
        float ox = lidar_pos.x - ob1.x;
        float oy = lidar_pos.y - ob1.y;
        float oz = lidar_pos.z - ob1.z;

        float a = x_dir*x_dir + y_dir*y_dir + z_dir*z_dir;
        float b = 2.0f * (ox*x_dir + oy*y_dir + oz*z_dir);
        float c = ox*ox + oy*oy + oz*oz - ob1.r*ob1.r;

        float d = b*b - 4*a*c;

        if(d >= 0.0f){
            float sqrt_d = std::sqrt(d);

            float t1 = (-b - sqrt_d) / (2*a);
            float t2 = (-b + sqrt_d) / (2*a);

            float t = (t1 >= 0.0f) ? t1 : t2;

            if(t >= 0.0f){
                t_sphere = t;
            }
        }
    }

    {   
        
        float ox = lidar_pos.x - ob2.x;
        float oy = lidar_pos.y - ob2.y;
        float oz = lidar_pos.z - ob2.z;

        float a = x_dir*x_dir + y_dir*y_dir + z_dir*z_dir;
        float b = 2.0f * (ox*x_dir + oy*y_dir + oz*z_dir);
        float c = ox*ox + oy*oy + oz*oz - ob2.r*ob2.r;

        float d = b*b - 4*a*c;

        if(d >= 0.0f){
            float sqrt_d = std::sqrt(d);

            float t1 = (-b - sqrt_d) / (2*a);
            float t2 = (-b + sqrt_d) / (2*a);

            float t = (t1 >= 0.0f) ? t1 : t2;

            if(t >= 0.0f){
                t_sphere = t;
            }
        }
    }

    //벽
    {
        float a = x_dir*x_dir + y_dir*y_dir;

        float b = 2.0f * (lidar_pos.x*x_dir +
                        lidar_pos.y*y_dir);

        float c = lidar_pos.x*lidar_pos.x +
                lidar_pos.y*lidar_pos.y - R*R;

        float d = b*b - 4*a*c;

        if(a > 1e-8f && d >= 0.0f){
            float t = (-b + std::sqrt(d)) / (2*a);

            float z = lidar_pos.z + t*z_dir;

            if(t >= 0.0f && z >= 0.0f &&
            z <= config.wall_size){
                t_wall = t;
            }
        }
    }

    //바닥 
    {
        if(z_dir < 0.0f){
            float t = -lidar_pos.z / z_dir;

            float x = lidar_pos.x + t*x_dir;
            float y = lidar_pos.y + t*y_dir;

            if(t >= 0.0f && x*x + y*y <= R*R){
                t_ground = t;
            }
        }
    }

    //가장 가까운 충돌점
    float t = std::min({t_sphere, t_sphere2, t_wall, t_ground});

    if(t < config.min_range || t > config.max_range){
        return {nan, nan, nan, nan};
    }
    pt.x = t * x_dir;
    pt.y = t * y_dir;
    pt.z = t * z_dir;

    pt.intensity = 100.0f -
        (t - config.min_range) /
        (config.max_range - config.min_range) * 100.0f;

    return pt;
}
