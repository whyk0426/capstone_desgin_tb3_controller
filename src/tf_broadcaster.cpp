#include "tf_broadcaster.hpp"

TFOffsetBroadcaster::TFOffsetBroadcaster() : Node("tf_broadcaster")
{
    offset_sub_ = this->create_subscription<capstone_design_interfaces::msg::OffsetInfo>("/offset", 10, std::bind(&TFOffsetBroadcaster::offset_callback, this, std::placeholders::_1));
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&TFOffsetBroadcaster::publish_tf, this));
}

void TFOffsetBroadcaster::offset_callback(const capstone_design_interfaces::msg::OffsetInfo::SharedPtr msg)
{
    if (msg->offsets.size() == 2)
    {
        offset0.x = -msg->offsets[0].offset.x;
        offset0.y = -msg->offsets[0].offset.y;
        offset0.theta = -msg->offsets[0].offset.theta;
        offset1.x = -msg->offsets[1].offset.x;
        offset1.y = -msg->offsets[1].offset.y;
        offset1.theta = -msg->offsets[1].offset.theta;
    }
}

void TFOffsetBroadcaster::publish_tf()
{
    rclcpp::Time now = this->get_clock()->now();
    // Lima_map
    broadcast_tf(now, offset0.x, offset0.y, offset0.theta, "map", "Lima_map");
    // Alpha_map
    broadcast_tf(now, offset1.x, offset1.y, offset1.theta, "map", "Alpha_map");

    // 예시: 값 콘솔 출력
    std::cout << "[TFOffsetBroadcaster] Lima_map tf: " << offset0.x << ", " << offset0.y << ", " << offset0.theta << std::endl;
    std::cout << "[TFOffsetBroadcaster] Alpha_map tf: " << offset1.x << ", " << offset1.y << ", " << offset1.theta << std::endl;
}

void TFOffsetBroadcaster::broadcast_tf(const rclcpp::Time &time, double x, double y, double theta,
                                       const std::string &parent, const std::string &child)
{
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = time;
    t.header.frame_id = parent;
    t.child_frame_id = child;
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.translation.z = 0.0;

    // Euler to quaternion (yaw만)
    double cy = cos(theta * 0.5);
    double sy = sin(theta * 0.5);
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = sy;
    t.transform.rotation.w = cy;

    tf_broadcaster_->sendTransform(t);
}
