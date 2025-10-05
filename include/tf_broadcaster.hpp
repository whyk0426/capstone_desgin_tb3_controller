#ifndef TF_BROADCASTER_HPP
#define TF_BROADCASTER_HPP

#include "rclcpp/rclcpp.hpp"
#include "capstone_design_interfaces/msg/offset_info.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include <cmath>
#include <iostream>
#include "controller_struct.hpp"

class TFOffsetBroadcaster : public rclcpp::Node
{
public:
    TFOffsetBroadcaster();

private:
    void offset_callback(const capstone_design_interfaces::msg::OffsetInfo::SharedPtr msg);
    void publish_tf();
    void broadcast_tf(const rclcpp::Time &time, double x, double y, double theta, const std::string &parent, const std::string &child);

    Offset offset0;
    Offset offset1;

    rclcpp::Subscription<capstone_design_interfaces::msg::OffsetInfo>::SharedPtr offset_sub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
};

#endif
