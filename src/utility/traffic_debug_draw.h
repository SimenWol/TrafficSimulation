#pragma once

#include <godot_cpp/classes/immediate_mesh.hpp>
#include <godot_cpp/variant/color.hpp>

#include "simulation/road_network.h"

namespace godot
{

struct TrafficDebugStyle
{
    Color lane_fill = Color(0.2f, 0.5f, 1.0f, 0.25f);
    Color lane_line = Color(0.4f, 0.7f, 1.0f, 1.0f);
    Color connector_fill = Color(1.0f, 0.55f, 0.1f, 0.3f);
    Color connector_line = Color(1.0f, 0.75f, 0.3f, 1.0f);
    Color dead_end_fill = Color(1.0f, 0.15f, 0.15f, 0.50f);
    Color arrow = Color(1.0f, 1.0f, 1.0f, 0.85f);

    float arrow_spacing = 6.0f; // metres
    float y_offset = 0.05f;     // lift above the ground to avoid z-fighting
};

Ref<ImmediateMesh> build_network_debug_mesh(const RoadNetwork& p_network, const TrafficDebugStyle& p_style);

} // namespace godot