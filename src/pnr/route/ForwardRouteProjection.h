#pragma once

#include "FastSearchReplacement.h"
#include "JumpDistance.h"

namespace pnr
{

// The displaced route sees the requester's claims and the releases proposed at the cut.
// Only the search root owns the projected states and callbacks.
struct ForwardRouteProjection
{
    RouteSearchBudget &budget;
    JumpDistance distance;
    size_t first_depth;
    absl::FunctionRef<fpga::CBState &(fpga::Tile &)> state;
    absl::FunctionRef<bool(fpga::Tile &, int, size_t, bool &, size_t)> allows_arrival;
    absl::FunctionRef<bool(size_t)> accepts_edges;
    absl::FunctionRef<bool(const LocalSearchNode &, LocalSearchDepth)> finish_local;
    absl::FunctionRef<bool()> stopped;
    ReplacementProofWork *work;
};

}
