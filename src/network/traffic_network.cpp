#include "traffic_network.h"

#include <cmath>

#include <godot_cpp/classes/curve3d.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/error_macros.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "traffic_lane.h"

namespace godot
{

void TrafficNetwork::_bind_methods()
{
    ClassDB::bind_method(D_METHOD("bake"), &TrafficNetwork::bake);

    ClassDB::bind_method(D_METHOD("set_sample_spacing", "value"), &TrafficNetwork::set_sample_spacing);
    ClassDB::bind_method(D_METHOD("get_sample_spacing"), &TrafficNetwork::get_sample_spacing);

    ClassDB::bind_method(D_METHOD("set_link_tolerance", "value"), &TrafficNetwork::set_link_tolerance);
    ClassDB::bind_method(D_METHOD("get_link_tolerance"), &TrafficNetwork::get_link_tolerance);

    ClassDB::bind_method(D_METHOD("set_bake_now", "value"), &TrafficNetwork::set_bake_now);
    ClassDB::bind_method(D_METHOD("get_bake_now"), &TrafficNetwork::get_bake_now);

    ADD_GROUP("Baking", "");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "sample_spacing", PROPERTY_HINT_RANGE, "0.25,5,0.05,suffix:m"),
            "set_sample_spacing", "get_sample_spacing");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "link_tolerance", PROPERTY_HINT_RANGE, "0.01,2,0.01,suffix:m"),
            "set_link_tolerance", "get_link_tolerance");
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "bake_now", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_EDITOR),
            "set_bake_now", "get_bake_now");
}

void TrafficNetwork::_ready()
{
    if (Engine::get_singleton()->is_editor_hint()) { return; }
    bake();
}

void TrafficNetwork::collect_lanes(Node* p_node, std::vector<TrafficLane*>& r_out) const
{
    for (int i = 0; i < p_node->get_child_count(); i++)
    {
        Node* child = p_node->get_child(i);
        if (TrafficLane* lane = Object::cast_to<TrafficLane>(child))
        {
            r_out.push_back(lane);
        }

        collect_lanes(child, r_out); // lanes can be nested under Road/Intersection groups
    }
}

void TrafficNetwork::bake()
{
    network.clear();

    std::vector<TrafficLane*> lane_nodes;
    collect_lanes(this, lane_nodes);

    for (TrafficLane* node : lane_nodes)
    {
        Ref<Curve3D> curve = node->get_curve();
        if (curve.is_null() || curve->get_point_count() < 2)
        {
            WARN_PRINT(String("Lane '{0}' has no valid curve, skipped.").format(Array::make(node->get_name())));
            continue;
        }

        const float baked_len = curve->get_baked_length();
        if (baked_len < 0.1f) { continue; }

        const Transform3D xf = node->get_global_transform();

        Lane lane;
        lane.id = (uint32_t)network.lanes.size();
        lane.speed_limit = node->get_speed_limit() / 3.6f;
        lane.width = node->get_lane_width();

        const int steps = std::max(1, (int)std::ceil(baked_len / sample_spacing));
        for (int i = 0; i <= steps; i++)
        {
            const float offset = baked_len * (float)i / (float)steps;
            lane.points.push_back(xf.xform(curve->sample_baked(offset)));
        }

        // Cumulative length measured in world space
        lane.cum_length.resize(lane.points.size());
        lane.cum_length[0] = 0.0f;
        for (size_t i = 1; i < lane.points.size(); i++)
        {
            lane.cum_length[i] = lane.cum_length[i - 1] + lane.points[i].distance_to(lane.points[i - 1]);
        }
        lane.length = lane.cum_length.back();
        network.lanes.push_back(std::move(lane));
    }

    network.link_by_proximity(link_tolerance);

    size_t links = 0;
    for (const Lane& l : network.lanes)
    {
        links += l.successors.size();
    }
    UtilityFunctions::print("TrafficNetwork baked: ", (int64_t)network.lanes.size(), " lanes, ", (int64_t)links, " connections.");
}

} // namespace godot