#pragma once

#include <godot_cpp/classes/path3d.hpp>

namespace godot
{

class TrafficLane : public Path3D
{
    GDCLASS(TrafficLane, Path3D)

    float speed_limit = 50.0f; // km/h
    float lane_width = 3.5f;

    bool is_connector = false;
    int turn_mask = 7;

protected:
    static void _bind_methods();

public:
    inline void set_speed_limit(float p_value) { speed_limit = p_value; }
    inline float get_speed_limit() const { return speed_limit; }

    inline void set_lane_width(float p_value) { lane_width = p_value; }
    inline float get_lane_width() const { return lane_width; }

    inline void set_is_connector(bool p_value) { is_connector = p_value; }
    inline bool get_is_connector() const { return is_connector; }

    inline void set_turn_mask(int p_value) { turn_mask = p_value; }
    inline int get_turn_mask() const { return turn_mask; }
};

} // namespace godot