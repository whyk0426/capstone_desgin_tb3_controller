#ifndef TB3_CONTROLLER_HPP
#define TB3_CONTROLLER_HPP

#include "rclcpp/rclcpp.hpp"
#include "controller_struct.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"
#include "capstone_design_interfaces/msg/offset_info.hpp"
#include "capstone_design_interfaces/msg/info.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "global_path_planning.hpp"
#include "local_path_planning.hpp"
#include <cmath>
#include <sensor_msgs/msg/laser_scan.hpp>

typedef std::string String;
typedef rclcpp::TimerBase::SharedPtr Timer;
typedef std::unique_ptr<tf2_ros::Buffer> Buffer;
typedef std::shared_ptr<tf2_ros::TransformListener> Listener;
typedef rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr MapSub;
typedef rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr ScanSub;
typedef rclcpp::Subscription<capstone_design_interfaces::msg::OffsetInfo>::SharedPtr OffSub;
typedef rclcpp::Subscription<capstone_design_interfaces::msg::Info>::SharedPtr FrontierSub;
typedef rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr CmdPub;
typedef rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr MarkerPub;
typedef std::vector<Goal> Frontiers;
typedef std::vector<State> Obs;
typedef geometry_msgs::msg::Twist CmdVel;

class TB3Controller : public rclcpp::Node
{
public:
    TB3Controller();

private:
    void tf_timer_callback();
    void cmd_timer_callback();

    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void offset_callback(const capstone_design_interfaces::msg::OffsetInfo::SharedPtr msg);
    void information_callback(const capstone_design_interfaces::msg::Info::SharedPtr msg);
    void waypoint_marker_callback();
    void dwa_marker_callback(const Velocity &vel);

    Goal goal_selector();
    bool goal_checker(const Goal goal);
    double distance_calculator(const State &state, const Goal &goal);

    bool tf_flag = false, map_flag = false, offset_flag = false, frontier_flag = false, comeback_flag = false;

    const int obstacle_radius = 10;
    const double obstacle_check_radius = 1.5;

    State state;
    State other_state;
    Offset offset;
    Frontiers frontiers;
    Velocity vel;
    Goal goal;

    GlobalPathPlanning a_star;
    LocalPathPlanning dwa;

    String robot_name;
    Timer tf_timer, cmd_timer;
    Buffer tf_buffer;
    Listener tf_listener;
    MapSub map_subscriber;
    ScanSub scan_subscriber;
    OffSub offset_subscriber;
    FrontierSub information_subscriber;
    CmdPub cmd_publisher;
    MarkerPub marker_publisher;
};

#endif