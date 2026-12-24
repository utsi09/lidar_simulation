#pragma once

struct LidarConfig{
        //lidar
        int channel;
        int point_size;
        double hz;
        double min_range;
        double max_range;
        int horizontal_angle;
        int vertical_angle;
        //map
        int map_size;
        int wall_size;
};
