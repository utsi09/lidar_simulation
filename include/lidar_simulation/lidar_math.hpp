#pragma once
#include <vector>
#include <cmath>
#include <numbers>

struct PointXYZ{
    double x;
    double y;
    double z;
};


//임시로 원형에 아무것도 없는 맵
void build_map(){
    map_round = 2 * std::numbers::pi * map_size;
    return;
}

std::vector<float> get_realistic_raycast(int idx){
    float real_x, real_y, real_z;
    float now_angle = idx % 360;
    

    return {real_x, real_y, real_z};
}
