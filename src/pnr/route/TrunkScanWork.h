#pragma once

#include "TraceRouteCommon.h"

namespace pnr::route_detail
{
struct TrunkScanWork
{
    static constexpr std::size_t allowance = 16 * moving_trace_budget;
    std::size_t free = allowance;
    std::size_t occupied = allowance;

    bool allowsOccupiedLanding(bool fixed_driver, bool fixed_placement,
                                 const std::size_t *independent_probe) const
    {
        return occupied != 0 || fixed_driver || fixed_placement || independent_probe != nullptr;
    }
    // A new driver placement needs an occupied retrace. Existing sites and separate probes use their own work.
    // Called by the occupied Landing scan in RouteDesign::driverMoving() and by case894().
};
} // namespace pnr::route_detail
