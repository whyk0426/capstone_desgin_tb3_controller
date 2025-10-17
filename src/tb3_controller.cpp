#include "tb3_controller.hpp"

#pragma GCC push_options
#pragma GCC optimize("O0")

using namespace std::chrono_literals;
using std::placeholders::_1;

TB3Controller::TB3Controller() : Node("tb3_controller")
{

    this->declare_parameter("robot_name", "robot_name");
    robot_name = this->get_parameter("robot_name").as_string();

    tf_timer = this->create_wall_timer(10ms, std::bind(&TB3Controller::tf_timer_callback, this));
    cmd_timer = this->create_wall_timer(50ms, std::bind(&TB3Controller::cmd_timer_callback, this));

    tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

    map_subscriber = this->create_subscription<nav_msgs::msg::OccupancyGrid>("map", 10, std::bind(&TB3Controller::map_callback, this, _1));
    scan_subscriber = this->create_subscription<sensor_msgs::msg::LaserScan>("scan", 10, std::bind(&TB3Controller::scan_callback, this, _1));
    offset_subscriber = this->create_subscription<capstone_design_interfaces::msg::OffsetInfo>("/offset", 10, std::bind(&TB3Controller::offset_callback, this, _1));
    information_subscriber = this->create_subscription<capstone_design_interfaces::msg::Info>("/information", 10, std::bind(&TB3Controller::information_callback, this, _1));

    cmd_publisher = this->create_publisher<CmdVel>("cmd_vel", 10);
    marker_publisher = this->create_publisher<visualization_msgs::msg::Marker>("marker", 10);
}

void TB3Controller::tf_timer_callback()
{
    geometry_msgs::msg::TransformStamped t;

    try
    {
        t = tf_buffer->lookupTransform(robot_name + "_map", robot_name + "_base_link", tf2::TimePointZero);
        // t = tf_buffer->lookupTransform(robot_name + "_odom", robot_name + "_base_link", tf2::TimePointZero);
    }
    catch (const tf2::TransformException &ex)
    {
        RCLCPP_INFO(this->get_logger(), "Could not transform %s", ex.what());
        tf_flag = false;
        return;
    }
    double z = t.transform.rotation.z;
    double w = t.transform.rotation.w;

    state.x = t.transform.translation.x;
    state.y = t.transform.translation.y;
    state.theta = 2 * atan2(z, w);

    tf_flag = true;
}

void TB3Controller::cmd_timer_callback()
{
    static rclcpp::Time start_time;
    static bool started = false;
    if (!started)
    {
        start_time = this->now();
        started = true;
    }

    if (!tf_flag || !map_flag || !offset_flag || !frontier_flag)
        return;

    a_star.state = state;
    dwa.state = state;

    CmdVel cmd_vel;

    double test_dist = distance_calculator(state, goal);
    if (test_dist < 0.1)
    {
        if (comeback_flag)
        {
            rclcpp::Duration total_exploration_time = this->now() - start_time;
            RCLCPP_INFO(this->get_logger(), "time %.2fs", total_exploration_time.seconds());
            comeback_flag = false;
        }
        a_star.goal = goal_selector();
        a_star.update_waypoint();
        waypoint_marker_callback();
        goal = a_star.waypoint[0];
        RCLCPP_INFO(this->get_logger(), "selected goal (%.2f, %.2f)", goal.x, goal.y);
    }

    vel = dwa.optimal_velocity(vel, goal);
    dwa_marker_callback(vel);

    cmd_vel.linear.x = vel.linear;
    cmd_vel.angular.z = vel.angular;

    cmd_publisher->publish(cmd_vel);
}

Goal TB3Controller::goal_selector()
{
    double min_cost = std::numeric_limits<double>::max();

    Goal goal;
    Goal candidate;

    if (frontiers.empty())
    {
        comeback_flag = true;
        return goal;
    }

    for (size_t i = 0; i < frontiers.size(); i++)
    {
        Goal frontier = frontiers[i];

        if (!goal_checker(frontier))
        {
            std::cout << "goal is on obstacles (" << frontier.x << ", " << frontier.y << ")" << std::endl;
            continue;
        }

        double distance = std::sqrt((frontier.x - state.x) * (frontier.x - state.x) + (frontier.y - state.y) * (frontier.y - state.y));
        double other_distance = std::sqrt((frontier.x - other_state.x) * (frontier.x - other_state.x) + (frontier.y - other_state.y) * (frontier.y - other_state.y));
        double cost = distance - other_distance;
        if (cost < min_cost)
        {
            goal = frontier;
            min_cost = cost;
        }
    }
    return goal;
}

// Goal TB3Controller::goal_selector()
// {
//     double min_dist = std::numeric_limits<double>::max();
//     double candidate_min_dist = std::numeric_limits<double>::max();

//     Goal goal;
//     Goal candidate;

//     if (frontiers.empty())
//     {
//         comeback_flag = true;
//         return goal;
//     }

//     for (size_t i = 0; i < frontiers.size(); i++)
//     {
//         Goal frontier = frontiers[i];

//         if (!goal_checker(frontier))
//         {
//             std::cout << "goal is on obstacles (" << frontier.x << ", " << frontier.y << ")" << std::endl;
//             continue;
//         }

//         double distance = std::sqrt((frontier.x - state.x) * (frontier.x - state.x) + (frontier.y - state.y) * (frontier.y - state.y));

//         if (distance < candidate_min_dist)
//         {
//             if (distance < min_dist)
//             {
//                 candidate = goal;
//                 candidate_min_dist = min_dist;
//                 goal = frontier;
//                 min_dist = distance;
//             }
//             else
//             {
//                 candidate = frontier;
//                 candidate_min_dist = distance;
//             }
//         }
//     }
//     double other_distance = std::sqrt((goal.x - other_state.x) * (goal.x - other_state.x) + (goal.y - other_state.y) * (goal.y - other_state.y));
//     if (other_distance < min_dist)
//         goal = candidate;

//     return goal;
// }

bool TB3Controller::goal_checker(const Goal goal)
{
    Map &map = a_star.map;

    int x = static_cast<int>((goal.x - map.info.origin.position.x) / map.info.resolution);
    int y = static_cast<int>((goal.y - map.info.origin.position.y) / map.info.resolution);

    if (x < 0 || y < 0 || x > map.info.width || y > map.info.height)
        return true;

    for (int dy = -obstacle_radius; dy < obstacle_radius; dy++)
    {
        for (int dx = -obstacle_radius; dx < obstacle_radius; dx++)
        {
            int nx = x + dx;
            int ny = y + dy;

            if (nx < 0 || ny < 0 || nx >= map.info.width || ny >= map.info.height || (dx * dx + dy * dy > obstacle_radius * obstacle_radius))
                continue;

            if (map.data[ny * map.info.width + nx] > 50)
                return false;
        }
    }
    return true;
}

void TB3Controller::scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    Obs obstacles;

    double angle = msg->angle_min;

    double cos_theta = std::cos(state.theta);
    double sin_theta = std::sin(state.theta);
    for (size_t i = 0; i < msg->ranges.size(); i++)
    {
        double r = msg->ranges[i];

        if (!std::isfinite(r) || r < msg->range_min || r > obstacle_check_radius)
        {
            angle += msg->angle_increment;
            continue;
        }

        double obs_x = r * std::cos(angle);
        double obs_y = r * std::sin(angle);

        State obstacle;
        obstacle.x = state.x + cos_theta * obs_x - sin_theta * obs_y;
        obstacle.y = state.y + sin_theta * obs_x + cos_theta * obs_y;

        obstacles.push_back(obstacle);

        angle += msg->angle_increment;
    }
    dwa.obstacles = obstacles;
}

double TB3Controller::distance_calculator(const State &state, const Goal &goal)
{
    double dx = state.x - goal.x;
    double dy = state.y - goal.y;
    return std::sqrt(dx * dx + dy * dy);
}

void TB3Controller::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    a_star.map = *msg;
    dwa.map = *msg;

    map_flag = true;
}

void TB3Controller::offset_callback(const capstone_design_interfaces::msg::OffsetInfo::SharedPtr msg)
{
    if (robot_name == "Lima")
    {
        offset.x = msg->offsets[0].offset.x;
        offset.y = msg->offsets[0].offset.y;
        offset.theta = msg->offsets[0].offset.theta;
    }
    else if (robot_name == "Alpha")
    {
        offset.x = msg->offsets[1].offset.x;
        offset.y = msg->offsets[1].offset.y;
        offset.theta = msg->offsets[1].offset.theta;
    }
    offset_flag = true;
}

void TB3Controller::information_callback(const capstone_design_interfaces::msg::Info::SharedPtr msg)
{
    if (!tf_flag)
        return;

    if (robot_name == "Lima")
    {
        double x = msg->robots[1].position.x;
        double y = msg->robots[1].position.y;
        other_state.x = x * cos(offset.theta) - y * sin(offset.theta) + offset.x;
        other_state.y = x * sin(offset.theta) + y * cos(offset.theta) + offset.y;
    }
    else if (robot_name == "Alpha")
    {
        double x = msg->robots[0].position.x;
        double y = msg->robots[0].position.y;
        other_state.x = x * cos(offset.theta) - y * sin(offset.theta) + offset.x;
        other_state.y = x * sin(offset.theta) + y * cos(offset.theta) + offset.y;
    }

    frontiers.clear();

    for (size_t i = 0; i < msg->frontiers.size(); i++)
    {
        double x = msg->frontiers[i].position.x;
        double y = msg->frontiers[i].position.y;

        Goal frontier;
        frontier.x = x * cos(offset.theta) - y * sin(offset.theta) + offset.x;
        frontier.y = x * sin(offset.theta) + y * cos(offset.theta) + offset.y;

        frontiers.push_back(frontier);
    }
    frontier_flag = true;
}

void TB3Controller::waypoint_marker_callback()
{
    visualization_msgs::msg::Marker marker;

    marker.header.frame_id = "map";
    marker.header.stamp = this->get_clock()->now();
    marker.ns = robot_name + "_goal";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.scale.z = 0.01;

    visualization_msgs::msg::Marker line_marker;
    line_marker.header.frame_id = "map";
    line_marker.header.stamp = this->get_clock()->now();
    line_marker.ns = robot_name + "_goal";
    line_marker.id = 1;
    line_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line_marker.action = visualization_msgs::msg::Marker::ADD;
    line_marker.pose.orientation.w = 1.0;
    line_marker.scale.x = 0.003;

    std_msgs::msg::ColorRGBA waypoint_color;
    waypoint_color.r = 1.0;
    waypoint_color.g = 1.0;
    waypoint_color.b = 0.0;
    waypoint_color.a = 1.0;

    std_msgs::msg::ColorRGBA state_color;
    state_color.r = 0.0;
    state_color.g = 1.0;
    state_color.b = 0.0;
    state_color.a = 1.0;

    std_msgs::msg::ColorRGBA goal_color;
    goal_color.r = 1.0;
    goal_color.g = 0.0;
    goal_color.b = 0.0;
    goal_color.a = 1.0;

    std_msgs::msg::ColorRGBA line_color;
    line_color.r = 1.0;
    line_color.g = 1.0;
    line_color.b = 0.0;
    line_color.a = 1.0;
    line_marker.color = line_color;

    geometry_msgs::msg::Point pt;
    pt.x = state.x * cos(offset.theta) + state.y * sin(offset.theta) - offset.x;
    pt.y = state.x * sin(offset.theta) + state.y * cos(offset.theta) - offset.y;
    pt.z = 0.2;
    marker.points.push_back(pt);
    marker.colors.push_back(state_color);
    line_marker.points.push_back(pt);

    size_t n = a_star.waypoint.size();
    for (size_t i = 0; i < n; i++)
    {
        geometry_msgs::msg::Point pt;
        pt.x = a_star.waypoint[i].x * cos(offset.theta) + a_star.waypoint[i].y * sin(offset.theta) - offset.x;
        pt.y = a_star.waypoint[i].x * sin(offset.theta) + a_star.waypoint[i].y * cos(offset.theta) - offset.y;
        pt.z = 0.2;
        marker.points.push_back(pt);

        if (i == n - 1)
            marker.colors.push_back(goal_color);
        else
            marker.colors.push_back(waypoint_color);
        line_marker.points.push_back(pt);
    }
    marker_publisher->publish(marker);
    marker_publisher->publish(line_marker);
}

void TB3Controller::dwa_marker_callback(const Velocity &vel)
{
    visualization_msgs::msg::Marker curve;

    curve.header.frame_id = "map";
    curve.header.stamp = this->get_clock()->now();
    curve.ns = robot_name + "_dwa";
    curve.id = 2;
    curve.type = visualization_msgs::msg::Marker::LINE_STRIP;
    curve.action = visualization_msgs::msg::Marker::ADD;
    curve.pose.orientation.w = 1.0;
    curve.scale.x = 0.1;
    if (robot_name == "Lima")
    {
        curve.color.r = 1.0;
        curve.color.g = 0.0;
        curve.color.b = 0.0;
    }
    else
    {
        curve.color.r = 0.0;
        curve.color.g = 0.0;
        curve.color.b = 1.0;
    }

    curve.color.a = 1.0;

    double x = state.x;
    double y = state.y;
    double th = state.theta;

    const double c = std::cos(offset.theta);
    const double s = std::sin(offset.theta);

    // 시작점 (현재 로봇 위치)
    {
        geometry_msgs::msg::Point p;
        p.x = x * c + y * s - offset.x;
        p.y = x * s + y * c - offset.y;
        p.z = 0.15;
        curve.points.push_back(p);
    }

    const double T = 1.0;
    const double h = 0.1;
    const int steps = std::max(1, static_cast<int>(std::ceil(T / std::max(h, 1e-6))));

    // 궤적 적분
    for (int i = 0; i < steps; ++i)
    {
        if (std::abs(vel.angular) < 1e-3)
        {
            x += vel.linear * std::cos(th) * h;
            y += vel.linear * std::sin(th) * h;
        }
        else
        {
            const double wdt = vel.angular * h;
            x += (vel.linear / vel.angular) * (std::sin(th + wdt) - std::sin(th));
            y += (vel.linear / vel.angular) * (-std::cos(th + wdt) + std::cos(th));
            th += wdt;
        }

        geometry_msgs::msg::Point p;
        p.x = x * c + y * s - offset.x;
        p.y = x * s + y * c - offset.y;
        p.z = 0.15;
        curve.points.push_back(p);
    }

    marker_publisher->publish(curve);
}

#pragma GCC pop_options