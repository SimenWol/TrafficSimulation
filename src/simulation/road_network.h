#pragma once

#include <godot_cpp/variant/vector3.hpp>
#include <vector>

enum class TurnType : uint8_t
{
    NONE,
    LEFT,
    STRAIGHT,
    RIGHT,
};

struct Lane
{
    uint32_t id = 0;
    float length = 0.0f;
    float speed_limit = 10.0f; // m/s
    float width = 3.5f;

    bool is_connector = false;
    int32_t intersection = -1; // set on generated connectors
    TurnType turn = TurnType::NONE;
    uint8_t turn_mask = 0b111; // authoring: which turns this lane may start (bit0 L, bit1 S, bit2 R)

    std::vector<godot::Vector3> points;    // worldspace sampled polyline
    std::vector<float> cum_length;  // cum_length[i] = distance from start to points[i]

    std::vector<uint32_t> successors;
    std::vector<uint32_t> predecessors;

    // Pos and dir at distance s along the lane
    void sample(float s, godot::Vector3& r_pos, godot::Vector3& r_tangent) const;
    void rebuild_lengths(); // fills cum_length and length from points
};

struct Intersection
{
    uint32_t id = 0;
    godot::Vector3 center;
    float radius = 0.0f;
    std::vector<uint32_t> incoming, outgoing, connectors;
};

struct IntersectionParams
{
    godot::Vector3 center;
    float radius;
    float straight_angle_deg = 25.0f;
    bool allow_u_turns = false;
};

struct RoadNetwork
{
    std::vector<Lane> lanes;
    std::vector<Intersection> intersections;

    inline void clear()
    {
        lanes.clear();
        intersections.clear();
    }
    void link_by_proximity(float tolerance);
    void generate_intersection(const IntersectionParams& p_params, float p_spacing);
};