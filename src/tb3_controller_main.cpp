#include "rclcpp/rclcpp.hpp"
#include "tb3_controller.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TB3Controller>());
    rclcpp::shutdown();
    return 0;
}