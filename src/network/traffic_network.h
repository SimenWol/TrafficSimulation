#pragma once

#include <godot_cpp/classes/node3d.hpp>
#include <vector>

// TODO: maybe forward declare instead?
#include "simulation/road_network.h"
#include "utility/traffic_debug_draw.h"

namespace godot
{

class TrafficLane;

class TrafficNetwork : public Node3D
{
    GDCLASS(TrafficNetwork, Node3D)

    RoadNetwork network;
    float sample_spacing = 1.0f; // metres between baked points
    float link_tolerance = 0.25f;

    bool debug_draw = true;
    float debug_arrow_spacing = 6.0f;
    
    void rebuild_debug_mesh();

    template<class T>
    void collect_nodes(Node* p_node, std::vector<T*>& r_out) const;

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

    void set_debug_draw(bool p_value);
    inline bool get_debug_draw() const { return debug_draw; }
    inline void set_debug_arrow_spacing(float p_value);
    inline float get_debug_arrow_spacing() const { return debug_arrow_spacing; }
};

} // namespace godot