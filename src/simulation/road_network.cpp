#include "road_network.h"

#include <algorithm>
#include <cmath>

void Lane::sample(float s, godot::Vector3& r_pos, godot::Vector3& r_tangent) const
{
    s = std::clamp(s, 0.0f, length);

    // First point whose cumulative length is greater than s
    auto it = std::upper_bound(cum_length.begin(), cum_length.end(), s);
    size_t i = (size_t)std::distance(cum_length.begin(), it);
    i = std::clamp<size_t>(i, 1, points.size() - 1); // segment is (i-1, i)

    const float seg_len = cum_length[i] - cum_length[i - 1];
    const float t = seg_len > 0.0001f ? (s - cum_length[i - 1]) / seg_len : 0.0f;

    r_pos = points[i - 1].lerp(points[i], t);
    r_tangent = (points[i] - points[i - 1]).normalized();
}

void Lane::rebuild_lengths()
{
    cum_length.resize(points.size());
    if (points.empty()) { length = 0.0f; return; }

    cum_length[0] = 0.0f;
    for (size_t i = 1; i < points.size(); i++)
    {
        cum_length[i] = cum_length[i - 1] + points[i].distance_to(points[i - 1]);
    }

    length = cum_length.back();
}

namespace godot
{

bool build_connector(const Lane& p_in, const Lane& p_out, float p_spacing, const IntersectionParams& p_params, Lane& r_lane)
{
    const Vector3 up(0, 1, 0);
    const Vector3 p0 = p_in.points.back();
    const Vector3 p3 = p_out.points.front();
    const float chord = p0.distance_to(p3);
    if (chord < 0.05f) { return false; } // already touching, proximity linking handles it TODO: make sure it uses the proximity linking variable!!

    Vector3 t0 = (p0 - p_in.points[p_in.points.size() - 2]).normalized();
    Vector3 t1 = (p_out.points[1] - p3).normalized();

    Vector3 f0(t0.x, 0, t0.z), f1(t1.x, 0, t1.z);
    if (f0.length_squared() < 1e-6f || f1.length_squared() < 1e-6f) { return false; }
    f0.normalize();
    f1.normalize();

    const float angle_deg = std::acos(std::clamp(f0.dot(f1), -1.0f, 1.0f)) * 57.29578f;
    TurnType turn;
    if (angle_deg > 150.0f)
    {
        if (!p_params.allow_u_turns) { return false; }
        turn = TurnType::LEFT; // treat as a left turn
    }
    else if (angle_deg < p_params.straight_angle_deg)
    {
        turn = TurnType::STRAIGHT;
    }
    else
    {
        // right = f0 x up (same convention as the debug drawing)
        turn = f1.dot(f0.cross(up)) > 0.0f ? TurnType::RIGHT : TurnType::LEFT;
    }

    const uint8_t bit = turn == TurnType::LEFT ? 1 : (turn == TurnType::STRAIGHT ? 2 : 4);
    if ((p_in.turn_mask & bit) == 0) { return false; }

    // Cubic Bezier with handles along the lane tangents - https://easings.net/#easeInOutCubic
    const float k = chord * 0.4f;
    const Vector3 p1 = p0 + t0 * k;
    const Vector3 p2 = p3 - t1 * k;

    const int steps = std::max (4, (int)std::ceil(chord * 1.2f / p_spacing));
    r_lane.points.clear();
    for (int i = 0; i <= steps; i++)
    {
        const float t = (float)i / (float)steps, u = 1.0f - t;
        r_lane.points.push_back(p0 * (u * u * u) + p1 * (3 * u * u * t) + p2 * (3 * u * t * t) + p3 * (t * t * t));
    }

    r_lane.rebuild_lengths();
    r_lane.is_connector = true;
    r_lane.turn = turn;
    r_lane.speed_limit = std::min(p_in.speed_limit, p_out.speed_limit) * 0.5f; // slower through turns
    r_lane.width = std::min(p_in.width, p_out.width);
    return true;
}

} // namespace godot

void RoadNetwork::link_by_proximity(float tolerance)
{
    const float tolSqr = tolerance * tolerance;

    for (Lane &lane : lanes)
    {
        lane.successors.clear();
        lane.predecessors.clear();
    }

    // O(n^2) bake step on a small network
    for (Lane& a : lanes)
    {
        const godot::Vector3 end = a.points.back();
        for (Lane& b : lanes)
        {
            if (a.id == b.id) continue;

            if (end.distance_squared_to(b.points.front()) <= tolSqr)
            {
                a.successors.push_back(b.id);
                b.predecessors.push_back(a.id);
            }
        }
    }
}

void RoadNetwork::generate_intersection(const IntersectionParams& p_params, float p_spacing)
{
    Intersection isect;
    isect.id = (uint32_t)intersections.size();
    isect.center = p_params.center;
    isect.radius = p_params.radius;

    const float r2 = p_params.radius * p_params.radius;
    for (const Lane& l : lanes)
    {
        if (l.is_connector || l.points.size() < 2) { continue; }
        if (l.points.back().distance_squared_to(p_params.center) <= r2)
        {
            isect.incoming.push_back(l.id);
        }
        if (l.points.front().distance_squared_to(p_params.center) <= r2)
        {
            isect.outgoing.push_back(l.id);
        }
    }

    for (uint32_t in_id : isect.incoming)
    {
        for (uint32_t out_id : isect.outgoing)
        {
            if (in_id == out_id) { continue; }

            Lane c;
            if (!godot::build_connector(lanes[in_id], lanes[out_id], p_spacing, p_params, c)) { continue; }

            c.id = (uint32_t)lanes.size();
            c.intersection = (int32_t)isect.id;
            c.predecessors.push_back(in_id);
            c.successors.push_back(out_id);
            lanes[in_id].successors.push_back(c.id);
            lanes[out_id].predecessors.push_back(c.id);
            isect.connectors.push_back(c.id);
            lanes.push_back(std::move(c));
        }
    }

    intersections.push_back(std::move(isect));
}