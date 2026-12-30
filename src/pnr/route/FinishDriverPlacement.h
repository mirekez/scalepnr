#pragma once

#include "RouteDesign.h"
#include "Element.h"

#include <algorithm>

namespace pnr
{
// One pair of placement passes shares only failures that precede any child move.
struct RouteDesign::FinishDriverPlacement
{
    absl::FunctionRef<bool(MovedRouteConnections &)> reconnect;
    struct RejectedOutput
    {
        fpga::Tile *tile;
        std::vector<fpga::ElementPackingChoice> packing;
    };
    std::vector<RejectedOutput> rejected_outputs;
    bool child_pass = false;

    // Match the entire driver cluster at the same Tile after restoring this move's original routes.
    // Called by candidate_positions() in driverMoving() and checkRepeatedOutputFailure() in 8.182.
    // A slot mask cannot distinguish which cluster member occupied each slot.
    bool rejected(fpga::Tile *tile, std::span<const fpga::ElementPackingChoice> packing) const
    {
        return child_pass && std::ranges::any_of(rejected_outputs, [&](const auto &prior)
        {
            return prior.tile == tile && std::ranges::equal(prior.packing, packing,
                [](const auto &a, const auto &b) { return a.inst == b.inst && a.pos == b.pos; });
        });
    }
};
}
