#include "lidar_simulation/lidar_simulation.hpp"




int main(int argc, char* argv[]){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LidarPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}