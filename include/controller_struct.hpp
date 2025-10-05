#ifndef CONTROLLER_STRUCT_HPP
#define CONTROLLER_STRUCT_HPP

struct State
{
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

struct Goal
{
    double x = 0.0;
    double y = 0.0;
};

struct Offset
{
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

// Global Path Planning
struct GridState
{
    int x = 0;
    int y = 0;

    bool operator==(const GridState &other) const
    {
        return x == other.x && y == other.y;
    }
};

struct GridStateHash
{
    std::size_t operator()(const GridState &s) const
    {
        return std::hash<int>()(s.x) ^ (std::hash<int>()(s.y) << 1);
    }
};

struct Node
{
    GridState grid_state;
    double g_cost, h_cost, f_cost;
    std::shared_ptr<Node> parent_node;

    Node(GridState position, double g, double h, std::shared_ptr<Node> p = nullptr)            // p랑 parent_node 모두 같은 node를 가리킴.
        : grid_state(position), g_cost(g), h_cost(h), f_cost(g + h), parent_node(std::move(p)) // 불필요한 복사를 막아줌.
    {
    }
};

struct Compare
{
    bool operator()(const std::shared_ptr<Node> &node1, const std::shared_ptr<Node> &node2)
    {
        return node1->f_cost > node2->f_cost;
    }
};

// Local Path Planning
struct Velocity
{
    double linear = 0.0;
    double angular = 0.0;
};

#endif