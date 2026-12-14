#include "traffic_debug_draw.h"

#include <algorithm>
#include <vector>

#include <godot_cpp/classes/mesh.hpp>

namespace godot
{

inline void vtx(const Ref<ImmediateMesh>& p_mesh, const Color& p_color, const Vector3& p_pos)
{
    p_mesh->surface_set_color(p_color);
    p_mesh->surface_add_vertex(p_pos);
}

inline void tri(const Ref<ImmediateMesh>& p_mesh, const Color& p_color, const Vector3& p_a, const Vector3& p_b, const Vector3& p_c)
{
    vtx(p_mesh, p_color, p_a);
    vtx(p_mesh, p_color, p_b);
    vtx(p_mesh, p_color, p_c);
}

// Unit vector pointing to the right of a direction, in the XZ plane (Y up). Facing -Z, right is +X.
Vector3 right_of(const Vector3& p_forward)
{
    Vector3 f = p_forward;
    f.y = 0.0f;
    if (f.length_squared() < 1e-8f)
    {
        f = Vector3(0, 0, -1);
    }

    return f.normalized().cross(Vector3(0, 1, 0));
}

Ref<ImmediateMesh> godot::build_network_debug_mesh(const RoadNetwork& p_network, const TrafficDebugStyle& p_style)
{
    Ref<ImmediateMesh> mesh;
    mesh.instantiate();

    // surfaces with zero vertices cause errors
    if (p_network.lanes.empty() && p_network.intersections.empty()) { return mesh; }

    const Vector3 up(0, 1, 0);
    const Vector3 lift(0, p_style.y_offset, 0);
    const float arrow_spacing = std::max(p_style.arrow_spacing, 1.0f);

    // Surface 0: lane stripes and arrows
    mesh->surface_begin(Mesh::PRIMITIVE_TRIANGLES);
    for (const Lane &lane : p_network.lanes)
    {
        const size_t n = lane.points.size();
        if (n < 2) { continue; }

        const Color& fill = lane.is_connector ? p_style.connector_fill : p_style.lane_fill;
        const float half = lane.width * 0.5f;

        // left/right edge poitns. Tangent at each point is averaged from its neighbours
        // so adjacent quads share vertices and leave no gaps in curves.
        std::vector<Vector3> left(n), right(n);

        for (size_t i = 0; i < n; i++)
        {
            Vector3 fwd;
            if (i == 0) { fwd = lane.points[1] - lane.points[0]; }
            else if (i == n - 1) { fwd = lane.points[n - 1] - lane.points[n - 2]; }
            else { fwd = lane.points[i + 1] - lane.points[i - 1]; }

            const Vector3 r = right_of(fwd);
            left[i] = lane.points[i] - r * half + lift;
            right[i] = lane.points[i] + r * half + lift;
        }

        // The last segment of a lane without successors is tinted red
        const bool dead_end = lane.successors.empty();
        for (size_t i = 0; i + 1 < n; i++)
        {
            const Color &c = (dead_end && i + 2 == n) ?  p_style.dead_end_fill : fill;
            tri(mesh, c, left[i], right[i], right[i + 1]);
            tri(mesh, c, left[i], right[i + 1], left[i + 1]);
        }

        // Direction arrows
        for (float s = arrow_spacing * 0.5f; s < lane.length; s += arrow_spacing)
        {
            Vector3 pos, tangent;
            lane.sample(s, pos, tangent);

            const Vector3 r = right_of(tangent);
            const Vector3 fwd = up.cross(r); // flattened forward
            const float size = std::min(lane.width * 0.35f, 1.2f);
            const Vector3 p = pos + lift * 2.0f;

            tri(mesh, p_style.arrow,
                    p + fwd * size,
                    p - fwd * size * 0.6f + r * size * 0.6f,
                    p - fwd * size * 0.6f - r * size * 0.6f);
        }
    }
    mesh->surface_end();

    // Surface 1: centerlines + intersection radii
    mesh->surface_begin(Mesh::PRIMITIVE_LINES);
    for (const Lane& lane : p_network.lanes)
    {
        const Color& c = lane.is_connector ? p_style.connector_line : p_style.lane_line;
        for (size_t i = 0; i + 1 < lane.points.size(); i++)
        {
            vtx(mesh, c, lane.points[i] + lift * 1.5f);
            vtx(mesh, c, lane.points[i + 1] + lift * 1.5f);
        }
    }
    
    for (const Intersection& isect : p_network.intersections)
    {
        const int seg = 48;
        for (int i = 0; i < seg; i++)
        {
            const float a0 = Math_TAU * i / seg, a1 = Math_TAU * (i + 1) / seg;
            vtx(mesh, Color(1, 1, 0, 1), isect.center + Vector3(std::cos(a0), 0, std::sin(a0)) * isect.radius + lift);
            vtx(mesh, Color(1, 1, 0, 1), isect.center + Vector3(std::cos(a1), 0, std::sin(a1)) * isect.radius + lift);
        }
    }

    mesh->surface_end();

    return mesh;
}

} // namespace godot