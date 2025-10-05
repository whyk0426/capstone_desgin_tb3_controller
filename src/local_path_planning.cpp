#include "local_path_planning.hpp"

#pragma GCC push_options
#pragma GCC optimize("O0")

LocalPathPlanning::LocalPathPlanning() {}

Velocity LocalPathPlanning::optimal_velocity(const Velocity vel, const Goal goal_position)
{
    goal = goal_position;

    Velocity opt_vel;

    double v_min = (vel.linear - max_linear_acc * dt > 0.0) ? vel.linear - max_linear_acc * dt : 0.0;
    double v_max = (vel.linear + max_linear_acc * dt < max_linear_speed) ? vel.linear + max_linear_acc * dt : max_linear_speed;
    double w_min = (vel.angular - max_angular_acc * dt > -max_angular_speed) ? vel.angular - max_angular_acc * dt : -max_angular_speed;
    double w_max = (vel.angular + max_angular_acc * dt < max_angular_speed) ? vel.angular + max_angular_acc * dt : max_angular_speed;

    double min_cost = std::numeric_limits<double>::max();
    for (double w = w_min; w <= w_max; w += w_res)
    {
        for (double v = v_min; v <= v_max; v += v_res)
        {
            Velocity simul_vel = {v, w};
            double cost = cost_calculator(simul_vel);
            if (cost < min_cost)
            {
                min_cost = cost;
                opt_vel = simul_vel;
            }
        }
    }

    return opt_vel;
}

double LocalPathPlanning::cost_calculator(const Velocity vel)
{
    State simul_state = state;

    double obstacle_cost = 0.0;

    for (double t = 0.0; t < predict_time; t += dt)
    {
        if (std::abs(vel.angular) < EPSILON)
        {
            simul_state.x = simul_state.x + vel.linear * std::cos(simul_state.theta) * dt;
            simul_state.y = simul_state.y + vel.linear * std::sin(simul_state.theta) * dt;
        }
        else
        {
            simul_state.x = simul_state.x + (vel.linear / vel.angular) * (std::sin(simul_state.theta + vel.angular * dt) - std::sin(simul_state.theta));
            simul_state.y = simul_state.y - (vel.linear / vel.angular) * (std::cos(simul_state.theta + vel.angular * dt) - std::cos(simul_state.theta));
        }
        simul_state.theta = simul_state.theta + vel.angular * dt;

        double obs_cost = cost_obs(simul_state);
        if (obs_cost > obstacle_cost)
            obstacle_cost = obs_cost;
    }
    // if (obstacle_cost != 0.0)
    //     std::cout << std::fixed << std::setprecision(2) << "goal: " << cost_goal(simul_state) << "/" << "obs: " << obstacle_cost << std::endl;
    return (goal_weight * cost_goal(simul_state) + obs_weight * obstacle_cost + vel_weight * cost_vel(vel));
}

double LocalPathPlanning::cost_goal(const State position)
{
    double dx = position.x - goal.x;
    double dy = position.y - goal.y;

    return std::sqrt(dx * dx + dy * dy);
}

double LocalPathPlanning::cost_obs(const State position)
{
    double closest_obs_distance = std::numeric_limits<double>::max();

    GridState robot;

    robot.x = static_cast<int>(std::floor((position.x - map.info.origin.position.x) / map.info.resolution));
    robot.y = static_cast<int>(std::floor((position.y - map.info.origin.position.y) / map.info.resolution));

    for (int y = robot.y - obstacle_check_radius; y <= robot.y + obstacle_check_radius; y++)
    {
        for (int x = robot.x - obstacle_check_radius; x <= robot.x + obstacle_check_radius; x++)
        {
            if ((robot.x - x) * (robot.x - x) + (robot.y - y) * (robot.y - y) > obstacle_check_radius * obstacle_check_radius)
                continue;

            size_t index = y * map.info.width + x;
            if (index >= map.data.size())
                continue;
            if (map.data[index] > 50)
            {
                double dx = (map.info.origin.position.x + x * map.info.resolution) - position.x;
                double dy = (map.info.origin.position.y + y * map.info.resolution) - position.y;
                double obs_distance = std::sqrt(dx * dx + dy * dy);

                if (obs_distance < closest_obs_distance)
                    closest_obs_distance = obs_distance;
            }
        }
    }

    return 1.0 / (closest_obs_distance + 1e-6);
}

double LocalPathPlanning::cost_vel(const Velocity vel)
{
    return (max_linear_speed - vel.linear);
}

#pragma GCC pop_options