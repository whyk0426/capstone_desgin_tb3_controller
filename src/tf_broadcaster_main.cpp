#include "rclcpp/rclcpp.hpp"
#include "tf_broadcaster.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TFOffsetBroadcaster>());
    rclcpp::shutdown();
    return 0;
}