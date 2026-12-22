#include "lidar_simulation.hpp"

using namespace std::chrono_literals;

class LidarPublisher : public rclcpp::Node{
    public:
        LidarPublisher() : Node("lidar_publisher"){
            lidar_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/simulation/lidar/points", 10
            );
            timer_ = this->create_wall_timer(50ms, std::bind(&LidarPublisher::lidar_callback,this));
        }

        void lidar_callback(){
            auto msg = sensor_msgs::msg::PointCloud2();
            for(int i=0; i<POINT_SIZE; i++){ //포인트 만들기
                msg.header.stamp = this->now();
                msg.frame_id = "simulation_lidar";
                msg.height = 1;
                msg.width = POINT_SIZE;
                msg.fields.resize(4); // xyzi
                msg.fields[0].name = "x";
                msg.fields[0].offset = i;
                msg.fields[0].datatype = PointField::FLOAT32;
                msg.fields[0].count = 4;
                
            }
            

        }
    private:
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
};


int main(int argc, char* argv[]){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LidarPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}