#include "road_network.h"

#include <algorithm>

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