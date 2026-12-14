#include "traffic_network.h"

#include <cmath>

#include <godot_cpp/classes/curve3d.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/error_macros.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include <godot_cpp/classes/base_material3d.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>

#include "traffic_lane.h"
#include "traffic_intersection.h"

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

    ClassDB::bind_method(D_METHOD("set_debug_draw", "value"), &TrafficNetwork::set_debug_draw);
    ClassDB::bind_method(D_METHOD("get_debug_draw"), &TrafficNetwork::get_debug_draw);
    ClassDB::bind_method(D_METHOD("set_debug_arrow_spacing", "value"), &TrafficNetwork::set_debug_arrow_spacing);
    ClassDB::bind_method(D_METHOD("get_debug_arrow_spacing"), &TrafficNetwork::get_debug_arrow_spacing);

    ADD_GROUP("Debug", "debug_");
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "debug_draw"), "set_debug_draw", "get_debug_draw");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "debug_arrow_spacing", PROPERTY_HINT_RANGE, "1,20,0.5,suffix:m"),
            "set_debug_arrow_spacing", "get_debug_arrow_spacing");
}

void TrafficNetwork::_ready()
{
    if (Engine::get_singleton()->is_editor_hint() && !debug_draw) { return; }
    bake();
}

template<class T>
void TrafficNetwork::collect_nodes(Node* p_node, std::vector<T*>& r_out) const
{
    for (int i = 0; i < p_node->get_child_count(); i++)
    {
        Node* child = p_node->get_child(i);
        if (T* t = Object::cast_to<T>(child))
        {
            r_out.push_back(t);
        }

        collect_nodes<T>(child, r_out);
    }
}

void TrafficNetwork::bake()
{
    network.clear();

    std::vector<TrafficLane*> lane_nodes;
    collect_nodes<TrafficLane>(this, lane_nodes);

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
        lane.is_connector = node->get_is_connector();

        const int steps = std::max(1, (int)std::ceil(baked_len / sample_spacing));
        for (int i = 0; i <= steps; i++)
        {
            const float offset = baked_len * (float)i / (float)steps;
            lane.points.push_back(xf.xform(curve->sample_baked(offset)));
        }

        lane.turn_mask = (uint8_t)node->get_turn_mask();
        lane.rebuild_lengths();
        
        network.lanes.push_back(std::move(lane));
    }

    network.link_by_proximity(link_tolerance);

    std::vector<TrafficIntersection*> isect_nodes;
    collect_nodes<TrafficIntersection>(this, isect_nodes);
    for (TrafficIntersection* n : isect_nodes)
    {
        IntersectionParams params;
        params.center = n->get_global_position();
        params.radius = n->get_radius();
        params.straight_angle_deg = n->get_straight_angle_deg();
        params.allow_u_turns = n->get_allow_u_turns();
        network.generate_intersection(params, sample_spacing);
    }

    size_t links = 0;
    for (const Lane& l : network.lanes)
    {
        links += l.successors.size();
    }
    UtilityFunctions::print("TrafficNetwork baked: ", (int64_t)network.lanes.size(), " lanes, ", (int64_t)links, " connections.");
    rebuild_debug_mesh();
}

void TrafficNetwork::set_debug_draw(bool p_value)
{
    debug_draw = p_value;
    if (is_inside_tree()) { rebuild_debug_mesh(); }
}

void TrafficNetwork::set_debug_arrow_spacing(float p_value)
{
    debug_arrow_spacing = p_value;
    if (is_inside_tree()) { rebuild_debug_mesh(); }
}

void TrafficNetwork::rebuild_debug_mesh()
{
    // Look the node up by name instead of keeping a pointer. After a hot reload
    // member variables reset but the vhild is still in the tree. This avoid duplicates.
    MeshInstance3D* inst = Object::cast_to<MeshInstance3D>(get_node_or_null(NodePath("__TrafficDebug")));

    if (!debug_draw)
    {
        if (inst) { inst->set_visible(false); }
        return;
    }

    if (!inst)
    {
        inst = memnew(MeshInstance3D);
        inst->set_name("__TrafficDebug");
        add_child(inst); // no set_owner(): hidden in the scene dock and never saveed
        inst->set_as_top_level(true); // ignore the parent's transform, mesh data is already in world space.
        inst->set_cast_shadows_setting(GeometryInstance3D::SHADOW_CASTING_SETTING_OFF);

        Ref<StandardMaterial3D> mat;
        mat.instantiate();
        mat->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
        mat->set_flag(BaseMaterial3D::FLAG_ALBEDO_FROM_VERTEX_COLOR, true);
        mat->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
        mat->set_cull_mode(BaseMaterial3D::CULL_DISABLED);
        inst->set_material_override(mat);
    }

    TrafficDebugStyle style;
    style.arrow_spacing = debug_arrow_spacing;

    inst->set_visible(true);
    inst->set_mesh(build_network_debug_mesh(network, style));
}

} // namespace godot