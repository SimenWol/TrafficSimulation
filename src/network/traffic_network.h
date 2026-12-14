#pragma once

#include <godot_cpp/classes/node3d.hpp>
#include <vector>

#include "simulation/road_network.h"

namespace godot
{

class TrafficLane;

class TrafficNetwork : public Node3D
{
    GDCLASS(TrafficNetwork, Node3D)

    RoadNetwork network;
    float sample_spacing = 1.0f; // metres between baked points
    float link_tolerance = 0.25f;

    void collect_lanes(Node* p_node, std::vector<TrafficLane*>& r_out) const;

protected:
    static void _bind_methods();

public:
    void _ready() override;
    void bake();

    inline const RoadNetwork& get_network() const { return network; }

    inline void set_sample_spacing(float p_value) { sample_spacing = p_value; }
    inline float get_sample_spacing() const { return sample_spacing; }
    inline void set_link_tolerance(float p_value) { link_tolerance = p_value; }
    inline float get_link_tolerance() const { return link_tolerance; }

    void set_bake_now(bool p_value) { if (p_value) { bake(); } }
    inline bool get_bake_now() const { return false; }
};

} // namespace godot