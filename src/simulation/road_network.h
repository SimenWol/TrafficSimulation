#pragma once

#include <godot_cpp/variant/vector3.hpp>
#include <vector>

struct Lane
{
    uint32_t id = 0;
    float length = 0.0f;
    float speed_limit = 10.0f; // m/s
    float width = 3.5f;

    bool is_connector = false;
    std::vector<godot::Vector3> points;    // worldspace sampled polyline
    std::vector<float> cum_length;  // cum_length[i] = distance from start to points[i]

    std::vector<uint32_t> successors;
    std::vector<uint32_t> predecessors;

    // Pos and dir at distance s along the lane
    void sample(float s, godot::Vector3& r_pos, godot::Vector3& r_tangent) const;
};

struct RoadNetwork
{
    std::vector<Lane> lanes;

    inline void clear() { lanes.clear(); }
    void link_by_proximity(float tolerance);
};