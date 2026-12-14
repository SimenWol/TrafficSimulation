#include "traffic_lane.h"

#include <godot_cpp/core/class_db.hpp>

namespace godot
{

void TrafficLane::_bind_methods()
{
    ClassDB::bind_method(D_METHOD("set_speed_limit", "value"), &TrafficLane::set_speed_limit);
    ClassDB::bind_method(D_METHOD("get_speed_limit"), &TrafficLane::get_speed_limit);
    ClassDB::bind_method(D_METHOD("set_lane_width", "value"), &TrafficLane::set_lane_width);
    ClassDB::bind_method(D_METHOD("get_speed_limit"), &TrafficLane::get_speed_limit);
    ClassDB::bind_method(D_METHOD("set_is_connector", "value"), &TrafficLane::set_is_connector);
    ClassDB::bind_method(D_METHOD("get_is_connector"), &TrafficLane::get_is_connector);
    ClassDB::bind_method(D_METHOD("set_turn_mask", "value"), &TrafficLane::set_turn_mask);
    ClassDB::bind_method(D_METHOD("get_turn_mask"), &TrafficLane::get_turn_mask);

    ADD_GROUP("Traffic Lane", "");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "speed_limit", PROPERTY_HINT_RANGE, "5,130,1,suffix:km/h"), "set_speed_limit", "get_speed_limit");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lane_width", PROPERTY_HINT_RANGE, "2,6,0.1,suffix:m"), "set_lane_width", "get_lane_width");
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "is_connector"), "set_is_connector", "get_is_connector");
    ADD_PROPERTY(PropertyInfo(Variant::INT, "turn_mask", PROPERTY_HINT_FLAGS, "Left,Straight,Right"),
        "set_turn_mask", "get_turn_mask");
}

} // namespace godot