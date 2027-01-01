#pragma once

#include "FastSearch.h"

namespace pnr
{

struct TreeSearchNode
{
    fpga::Tile *tile = nullptr;
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int value = -1;
};

// One clock distance layer. Several sinks can be reached from different
// roots at this depth, so expansion must finish before the next layer.
struct ClockLayer
{
    const fpga::Device &device;
    std::span<const TreeSearchNode> nodes;
    absl::FunctionRef<SearchStep(const TreeSearchNode &)> reached;
    absl::FunctionRef<bool(const TreeSearchNode &, const TreeSearchNode &)> admit;
};

// Visit local arcs and physical links from one clock tree node.
// Called by visitAllClockTreePaths() and clock tree diagnostics.
bool visitAllClockTreeEdges(const fpga::Device &device, const TreeSearchNode &node,
                         absl::FunctionRef<bool(const TreeSearchNode &)> visit);

// Expand a multi-root clock tree in increasing edge count until its targets are reached.
// Called by extendTree() and routeTaskTreeBatch().
bool visitAllClockTreePaths(const fpga::Device &device, std::span<const TreeSearchNode> roots,
                     absl::FunctionRef<SearchStep(const TreeSearchNode &)> reached,
                     absl::FunctionRef<bool(const TreeSearchNode &, const TreeSearchNode &)> admit);

// Visit the exact sources of dedicated LOCAL links into this node.
// Called by the backward path, depth, deadend and reachability checks and visitBackwardPhysicalSources().
bool visitAllIncomingLocalLinks(const BackwardResolveIndex &index, fpga::Coord at,
                             fpga::CBNodeNameType type, int node,
                             absl::FunctionRef<bool(const LocalSearchNode &)> follow);

// A dedicated link can cross a corridor that excludes ordinary JUMPs.
enum class LandingLinks { jumps, dedicated_local, remote_local };

using VisitComponentNode = absl::FunctionRef<SearchStep(fpga::Tile &, fpga::CBNodeNameType, int, LandingLinks, size_t)>;
using CheckComponentLink = absl::FunctionRef<SearchStep(const LocalSearchNode &, fpga::Coord,
                                                        fpga::CBNodeNameType, LandingLinks &)>;

// The caller owns the visited masks, stopping rule and work allowance.
struct BackwardComponent
{
    BackwardResolveIndex &index;
    LocalSearchNode from;
    LandingLinks links;
    VisitComponentNode enter;
    CheckComponentLink follow;
    size_t jumps, max_jumps;
};

// Traverse a reverse component with a path-local dedicated-link status.
// Called by the placed Landing, free-start and occupied Takeoff checks.
bool visitAllBackwardComponentNodes(BackwardResolveIndex &index, const LocalSearchNode &from,
                             LandingLinks links, VisitComponentNode enter, CheckComponentLink follow,
                             size_t jumps = 0, size_t max_jumps = SIZE_MAX);

// Visit neighboring Tiles without occupancy filtering for the fixed-driver depth bound.
// Called by TraceRouteBackward::visitBackward() when the distance bound needs another layer.
void visitAllForwardTileNeighbors(const fpga::Device &device, const fpga::Tile &tile,
                               absl::FunctionRef<void(const fpga::Tile *)> visit);

} // namespace pnr
