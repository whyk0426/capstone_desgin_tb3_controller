#ifndef LOCAL_PATH_PLANNING_HPP
#define LOCAL_PATH_PLANNING_HPP

#include "rclcpp/rclcpp.hpp"
#include "controller_struct.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <cmath>

typedef nav_msgs::msg::OccupancyGrid Map;
typedef std::vector<State> Obs;

class LocalPathPlanning
{
public:
    LocalPathPlanning();

    Velocity optimal_velocity(const Velocity vel, const Goal goal_position);

    State state;
    Goal goal;
    Map map;
    Obs obstacles;

private:
    double cost_calculator(const Velocity vel);
    double cost_goal(const State position);
    double cost_obs(const State position);
    double cost_vel(const Velocity vel);

    const double goal_weight = 3.0;
    const double obs_weight = 0.15;
    const double vel_weight = 0.1;

    const double max_linear_speed = 0.22;
    const double max_angular_speed = 1.0;
    const double max_linear_acc = 0.4;
    const double max_angular_acc = 2.0;

    const double predict_time = 1.0;
    const double dt = 0.1;
    const double v_res = 0.01;
    const double w_res = 0.01;

    const double EPSILON = 1e-3;
    const double obstacle_check_radius = 1.0;
};

#endif