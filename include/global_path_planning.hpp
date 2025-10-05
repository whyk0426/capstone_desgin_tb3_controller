#ifndef GLOBAL_PATH_PLANNING_HPP
#define GLOBAL_PATH_PLANNING_HPP

#include "rclcpp/rclcpp.hpp"
#include "controller_struct.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <queue>
#include <unordered_set>
#include <cmath>

typedef nav_msgs::msg::OccupancyGrid Map;
typedef std::vector<Goal> WayPoint;
typedef std::vector<GridState> Path;
typedef std::priority_queue<std::shared_ptr<Node>, std::vector<std::shared_ptr<Node>>, Compare> PriorityQueue;
typedef std::unordered_set<GridState, GridStateHash> List;

class GlobalPathPlanning
{
public:
    GlobalPathPlanning();

    void update_waypoint();

    State state;
    Goal goal;
    Map map;
    WayPoint waypoint;

private:
    Path a_star_algorithm(Map &input_map);
    void setting_on_grid(Map &input_map);
    void inflate_obstacle(Map &input_map);
    double heuristic_cost(const GridState &grid_state);
    bool is_in_bounds(const GridState &state, const int width, const int height);

    GridState grid_robot;
    GridState grid_goal;

    const int obstacle_radius = 10;
};

#endif