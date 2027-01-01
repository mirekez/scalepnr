#pragma once

#include "TraceRouteForward.h"
#include "JumpDistance.h"

namespace pnr
{
struct TraceRouteForward::ForwardPruning
{
    JumpDistance distance;
    int final_src;

    // Bound the remaining JUMPs and check connectivity to a unique final SRC within this STEP.
    // Called by TraceRouteForward::visitAllFastForward() before descending into a transit DST.
    // Physical JUMP neighbors are Tile pointers with coordinates outside the Crossbar masks.
    bool canFinish(const fpga::Tile &tile, int dst, size_t remaining, bool first_jump) const
    {
        const size_t last_jump = final_src >= 0 ? 1 : 0;
        if (remaining < last_jump || distance.minDistance(tile.coord) > remaining - last_jump)
            return false;
        if (final_src < 0)
            return true;
        if (remaining == 1)
            return tile.cb_type && tile.cb_type->dst_src.get(dst).nodes.testBit(final_src);
        // Screen decoy first arrivals in the three-JUMP pass. Deeper branches
        // keep their existing work distribution and angle order.
        if (first_jump && remaining == 2 && tile.coord != distance.sink)
        {
            const auto neighbors = fpga::Device::current().routingTileNeighbors(tile);
            if (neighbors)
                return std::ranges::find(neighbors->jumps, distance.sink, &fpga::Tile::coord) !=
                    neighbors->jumps.end();
        }
        return true;
    }

    // A failed depth is valid only for the current fixed target and occupancy.
    absl::flat_hash_map<BackwardResolveKey, size_t, BackwardResolveKeyHash> failed;
    size_t path_dependencies = 0;
};

struct TraceRouteForward::FirstJumpWork
{
    struct Anchor
    {
        size_t expanded = 0;
        size_t landing_left;
    };

    size_t limit;
    TakeoffLandingBudget *landing;
    absl::flat_hash_map<std::tuple<int, const fpga::Tile *, int>, Anchor> spent;
    bool share_arrival_work = false;
    size_t limited_depth = 0;
};

} // namespace pnr
