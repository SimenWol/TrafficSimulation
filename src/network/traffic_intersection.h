#pragma once

#include <godot_cpp/classes/node3d.hpp>

namespace godot
{

class TrafficIntersection : public Node3D
{
    GDCLASS(TrafficIntersection, Node3D)
    float radius = 12.0f;
    float straight_angle_deg = 25.0f;
    bool allow_u_turns = false;
protected:
    static void _bind_methods();
public:
    inline void set_radius(float p_value) { radius = p_value; }
    inline float get_radius() const { return radius; }

    inline void set_straight_angle_deg(float p_value) { straight_angle_deg = p_value; }
    inline float get_straight_angle_deg() const { return straight_angle_deg; }

    inline void set_allow_u_turns(float p_value) { allow_u_turns = p_value; }
    inline bool get_allow_u_turns() const { return allow_u_turns; }
};

} // namespace godot