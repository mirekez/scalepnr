#pragma once

#include "RouteEndpoints.h"

#include <absl/container/flat_hash_map.h>
#include <map>

namespace pnr
{

using RouteNodeMasks = std::array<NodeMask, fpga::CB_NODE_DST + 1>;
struct RouteCoordLess
{
    // Order projected leases by Tile coordinates.
    // Called by RouteMasksByTile while planning a replacement.
    bool operator()(fpga::Coord a, fpga::Coord b) const
    {
        return std::tie(a.x, a.y) < std::tie(b.x, b.y);
    }
};
using RouteMasksByTile = std::map<fpga::Coord, RouteNodeMasks, RouteCoordLess>;

struct ReplacementEndpoint
{
    fpga::Coord tile;
    fpga::CBNodeNameType type;
    int node;

    bool operator==(const ReplacementEndpoint &) const = default;
};

struct ReplacementProofWork
{
    size_t transit_checks = 0;
    size_t jump_targets = 0;
    size_t landing_arcs = 0;
    size_t skipped_bridged_exits = 0;
    size_t reverse_nodes = 0;
    bool disconnected_target = false;
};

using ReplacementTileVisits = absl::flat_hash_map<const fpga::Tile *, unsigned>;

bool countReplacementTileVisits(std::span<const fpga::Wire> route, const fpga::Tile *&previous,
                                ReplacementTileVisits &visits);

// Search from the final retained fragment under the projected leases and the caller's remaining work.
// Called by replacePreemptionVictims(), proveTransitReturn() and MovedSourceTrunks::planReconnections().
bool visitAllFastReplacementPaths(ReplacementEndpoint first, ReplacementEndpoint last,
    const rtl::NetRouteBinding &binding, const RouteMasksByTile &released,
    const RouteMasksByTile &reserved, const RouteOvershoot &overshoot, std::vector<fpga::Wire> &path,
    size_t &work_left, absl::FunctionRef<bool()> cancelled, size_t max_depth,
    ReplacementProofWork *diagnostic_work, ReplacementTileVisits retained_visits,
    std::span<const std::span<const fpga::Wire>> shared_detours = {});

} // namespace pnr
