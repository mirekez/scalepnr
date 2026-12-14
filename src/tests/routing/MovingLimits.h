#pragma once

#include "RouteDesign.h"

namespace routing_engines
{
// Run a numbered Moving regression with the normal fixture limits.
// Called by runRoutingEngineRegression() for the 8.x cases.
void runMovingRegression(void (*run)());

// Start the production-default stage deadline and progress watchdog for a fixture.
// Called by Mesh::finalize() and the captured Moving replays.
void startMovingStageTimers(pnr::RouteDesign &router);

// Give an isolated engine call the connection deadline normally provided by its caller.
// Called by the 8.x fixtures that invoke the trace engines directly.
template <class Search>
auto runIsolatedMovingTrace(pnr::RouteDesign &router, std::string_view name, Search &&search)
{
    pnr::RouteSearchBudget::Connection connection(+[](void *context)
    {
        const auto label = *static_cast<const std::string_view *>(context);
        throw pnr::RouteSearchTimeout("routing failed: connection timeout in " + std::string(label));
    }, &name);
    auto result = search();
    if (router.routeStageSearchCancelled())
        throw pnr::RouteSearchTimeout("routing stage cancelled in " + std::string(name));
    return result;
}

// Exercise a placed Moving trace as its own timed connection.
// Called by the 8.x fixtures that invoke traceMovingConnection() outside task dispatch.
bool tracePlacedMovingFixture(pnr::RouteDesign &router, pnr::RouteDesign::RouteTask &task,
                              bool allow_complete_victim = true,
                              pnr::route_detail::MovingForwardProbe probe = pnr::route_detail::MovingForwardProbe::normal);
}
