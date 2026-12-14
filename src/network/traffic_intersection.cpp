#include "traffic_intersection.h"

#include <godot_cpp/core/class_db.hpp>

namespace godot
{

void TrafficIntersection::_bind_methods()
{
    ClassDB::bind_method(D_METHOD("set_radius", "value"), &TrafficIntersection::set_radius);
    ClassDB::bind_method(D_METHOD("get_radius"), &TrafficIntersection::get_radius);
    ClassDB::bind_method(D_METHOD("set_straight_angle_deg", "value"), &TrafficIntersection::set_straight_angle_deg);
    ClassDB::bind_method(D_METHOD("get_straight_angle_deg"), &TrafficIntersection::get_straight_angle_deg);
    ClassDB::bind_method(D_METHOD("set_allow_u_turns", "value"), &TrafficIntersection::set_allow_u_turns);
    ClassDB::bind_method(D_METHOD("get_allow_u_turns"), &TrafficIntersection::get_allow_u_turns);

    ADD_GROUP("Traffic Intersection", "");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "radius", PROPERTY_HINT_RANGE, "2,60,0.5,suffix:m"), "set_radius", "get_radius");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "straight_angle_deg", PROPERTY_HINT_RANGE, "0,60,1"),
                    "set_straight_angle_deg", "get_straight_angle_deg");
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "allow_u_turns"), "set_allow_u_turns", "get_allow_u_turns");
}

} // namespace godot