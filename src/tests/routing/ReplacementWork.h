#pragma once

#include "Mesh.h"

namespace routing_engines
{
inline void addReplacementWork(Mesh &mesh, fpga::Coord origin, int arrival, fpga::Coord sink, int lanes = 8)
{
    using namespace fpga;
    constexpr int lane_dst = 80, bypass_dst = 75;
    constexpr Coord outside{4, 5}, return_tile{5, 6};
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(origin, {11, 5}, arrival, lane_dst + lane, lane);
        for (int x = 11; x > 6; --x)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.jump({x, 5}, {x - 1, 5}, lane_dst + previous, lane_dst + lane, lane);
        // Reaching an earlier Tile through a different lane depends on which lane is already occupied.
        mesh.jump({7, 5}, {11, 5}, lane_dst + lane, lane_dst + lane, lane);
        mesh.jump({6, 5}, outside, lane_dst + lane);
    }
    mesh.jump(outside, return_tile, anchor_node);
    mesh.jump(return_tile, sink, anchor_node, bypass_dst);
    mesh.arc(sink, CB_NODE_DST, bypass_dst, CB_NODE_LOCAL, input_local);
}
// Exercise the replacement work limit with distinct paths whose only exit exceeds the overshoot limit.
// Called by checkPlacedReplacementBudget(), case510(), both case511() checks, case512() and case850().
// Each lane needs separate physical JUMPs and distinct arrival nodes at every intermediate Crossbar.
} // namespace routing_engines
