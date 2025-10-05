#include "global_path_planning.hpp"

#pragma GCC push_options
#pragma GCC optimize("O0")

GlobalPathPlanning::GlobalPathPlanning() {}

void GlobalPathPlanning::update_waypoint()
{
    waypoint.clear();

    Map input_map = map;
    Path path = a_star_algorithm(input_map);

    if (path.empty())
    {
        RCLCPP_WARN(rclcpp::get_logger("A*"), "Global path not found");
        return;
    }
    if (path.size() > 30)
    {
        for (int i = 20; i + 1 < path.size(); i += 20)
        {
            Goal point;
            point.x = path[i].x * input_map.info.resolution + input_map.info.origin.position.x;
            point.y = path[i].y * input_map.info.resolution + input_map.info.origin.position.y;
            waypoint.emplace_back(point);
        }
    }
    Goal last_point;
    last_point.x = path.back().x * input_map.info.resolution + input_map.info.origin.position.x;
    last_point.y = path.back().y * input_map.info.resolution + input_map.info.origin.position.y;
    waypoint.emplace_back(last_point);
    return;
}

Path GlobalPathPlanning::a_star_algorithm(Map &input_map)
{
    setting_on_grid(input_map);

    PriorityQueue open_list;
    List closed_list;
    Path path;

    // --------------------------------------------시작노드 유효성 검사--------------------------------------------
    const int width = input_map.info.width;
    const int height = input_map.info.height;

    bool is_start_checked = is_in_bounds(grid_robot, width, height);
    if (is_start_checked)
    {
        int sindex = grid_robot.y * width + grid_robot.x;
        if (input_map.data[sindex] > 50 || input_map.data[sindex] == -1)
            is_start_checked = false;
    }
    if (!is_start_checked)
    {
        double min_dist = std::numeric_limits<double>::max();

        GridState best = grid_robot;

        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
                int index = y * width + x;
                if (input_map.data[index] > 50 || input_map.data[index] == -1)
                    continue;

                double dist = (grid_robot.x - x) * (grid_robot.x - x) + (grid_robot.y - y) * (grid_robot.y - y);
                if (dist < min_dist)
                {
                    min_dist = dist;
                    best.x = x;
                    best.y = y;
                }
            }
        }
        grid_robot.x = best.x;
        grid_robot.y = best.y;
    }
    // --------------------------------------------------------------------------------------------------------

    std::shared_ptr<Node> start_node = std::make_shared<Node>(grid_robot, 0.0, heuristic_cost(grid_robot), nullptr);

    open_list.push(start_node);

    while (!open_list.empty())
    {
        std::shared_ptr<Node> current_node = open_list.top();
        open_list.pop();

        if (closed_list.find(current_node->grid_state) != closed_list.end())
            continue;

        if (current_node->grid_state == grid_goal)
        {
            while (current_node->parent_node)
            {
                path.push_back(current_node->grid_state);
                current_node = current_node->parent_node;
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        closed_list.insert(current_node->grid_state);

        for (int dx = -1; dx <= 1; dx++)
        {
            for (int dy = -1; dy <= 1; dy++)
            {
                if (dx == 0 && dy == 0)
                    continue;

                GridState neighbor = {current_node->grid_state.x + dx, current_node->grid_state.y + dy};

                if (neighbor.x < 0 || neighbor.y < 0 || neighbor.x >= input_map.info.width || neighbor.y >= input_map.info.height)
                    continue;

                int nindex = neighbor.y * input_map.info.width + neighbor.x;
                if (input_map.data[nindex] > 50 || input_map.data[nindex] == -1)
                    continue;
                if (closed_list.find(neighbor) != closed_list.end())
                    continue;

                double move_cost = (dx != 0 && dy != 0) ? std::sqrt(2) : 1.0;

                std::shared_ptr<Node> neighbor_node = std::make_shared<Node>(neighbor, current_node->g_cost + move_cost, heuristic_cost(neighbor), current_node);
                open_list.push(neighbor_node);
            }
        }
    }
    return path;
}

void GlobalPathPlanning::setting_on_grid(Map &input_map)
{
    inflate_obstacle(input_map);

    const int width = input_map.info.width;
    const int height = input_map.info.height;
    const double resolution = input_map.info.resolution;
    const double origin_x = input_map.info.origin.position.x;
    const double origin_y = input_map.info.origin.position.y;

    grid_robot.x = static_cast<int>(std::floor((state.x - origin_x) / resolution));
    grid_robot.y = static_cast<int>(std::floor((state.y - origin_y) / resolution));

    grid_goal.x = static_cast<int>(std::floor((goal.x - origin_x) / resolution));
    grid_goal.y = static_cast<int>(std::floor((goal.y - origin_y) / resolution));

    bool is_goal_checked = is_in_bounds(grid_goal, width, height);

    // --------------------------------------------목표지점 유효성 검사-------------------------------------------------
    if (is_goal_checked)
    {
        int nindex = grid_goal.y * width + grid_goal.x;
        if (input_map.data[nindex] > 50 || input_map.data[nindex] == -1)
            is_goal_checked = false;
    }

    if (!is_goal_checked)
    {
        double min_dist = std::numeric_limits<double>::max();

        GridState best = grid_goal;

        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
                int index = y * width + x;
                if (input_map.data[index] > 50 || input_map.data[index] == -1)
                    continue;

                double dist = (grid_goal.x - x) * (grid_goal.x - x) + (grid_goal.y - y) * (grid_goal.y - y);
                if (dist < min_dist)
                {
                    min_dist = dist;
                    best.x = x;
                    best.y = y;
                }
            }
        }
        grid_goal.x = best.x;
        grid_goal.y = best.y;
    }
    // -------------------------------------------------------------------------------------------------------------
}

void GlobalPathPlanning::inflate_obstacle(Map &input_map)
{
    if (input_map.data.empty())
        return;

    const int width = input_map.info.width;
    const int height = input_map.info.height;

    const std::vector<int8_t> original_data = input_map.data;

    for (int y = 0; y < height; y++)
    {
        for (int x = 0; x < width; x++)
        {
            int index = y * width + x;

            if (original_data[index] > 50)
            {
                for (int dy = -obstacle_radius; dy <= obstacle_radius; dy++)
                {
                    for (int dx = -obstacle_radius; dx <= obstacle_radius; dx++)
                    {
                        if (dx * dx + dy * dy > obstacle_radius * obstacle_radius)
                            continue;

                        int nx = x + dx;
                        int ny = y + dy;
                        if (nx >= 0 && ny >= 0 && nx < width && ny < height)
                        {
                            int nindex = ny * width + nx;

                            if (original_data[nindex] == -1)
                                continue;
                            input_map.data[nindex] = 99;
                        }
                    }
                }
            }
        }
    }
}

bool GlobalPathPlanning::is_in_bounds(const GridState &state, const int width, const int height)
{
    return (state.x >= 0 && state.y >= 0 && state.x < width && state.y < height);
}

double GlobalPathPlanning::heuristic_cost(const GridState &grid_state)
{
    int dx = grid_state.x - grid_goal.x;
    int dy = grid_state.y - grid_goal.y;
    return std::sqrt(dx * dx + dy * dy);
}

#pragma GCC pop_options