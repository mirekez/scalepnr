#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case862()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 16);
    constexpr Coord driver{1, 9}, sink{22, 4};
    constexpr Coord owner_driver{22, 13}, before_cut{22, 7}, after_cut{22, 2}, owner_sink{24, 1};
    constexpr int request_arrival = 90, owner_arrival = 91, owner_departure = 92, joint = 63;
    auto request = connection(mesh, driver, sink);
    auto owner = connection(mesh, owner_driver, owner_sink);
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, {6, 8}, output_local, landing_node, 0, true),
                   mesh.jump({6, 8}, {11, 7}, landing_node),
                   mesh.jump({11, 7}, {16, 6}, landing_node),
                   mesh.jump({16, 6}, sink, landing_node, request_arrival)};
    mesh.ground(expected, sink, request_arrival, input_local, joint);

    Route original{mesh.pin(owner_driver, output_local, true),
                   mesh.jump(owner_driver, before_cut, output_local, landing_node, 0, true),
                   mesh.jump(before_cut, sink, landing_node, owner_arrival),
                   mesh.jump(sink, after_cut, owner_arrival, owner_departure, 0, false, joint),
                   mesh.jump(after_cut, owner_sink, owner_departure)};
    mesh.ground(original, owner_sink, landing_node);
    Route bypass{original.begin(), original.begin() + 2};
    bypass.push_back(mesh.jump(before_cut, {18, 7}, landing_node));
    bypass.push_back(mesh.jump({18, 7}, {18, 4}, landing_node));
    bypass.push_back(mesh.jump({18, 4}, after_cut, landing_node, owner_departure));
    bypass.insert(bypass.end(), original.begin() + 4, original.end());
    mesh.finalize();
    mesh.store(owner, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::moving_trunk);
    const bool connected = traceMovingConnection(router, request, true);
    require(connected && active.finish(connected), "the distant occupied Grounding did not complete");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_occupied_grounding") && event.contains("success=true");
    }), "the occupied Grounding was missed by the bounded placed proof");
    require(work(Engine::moving_trunk) - before <= full_search_states_per_hop / 2,
            "the occupied Grounding exceeded its reserved allowance");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(owner), bypass);
    require(request.from->coord == driver && request.to->coord == sink &&
            router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the placed proof moved an endpoint or left a connection unfinished");
    mesh.audit();
}
// Ground a distant placed Trunk through one occupied JOINT after proving its owner's bypass.
// Called by runRoutingEngineRegression() for 8.62_placed_trunk_checks_occupied_grounding.

} // namespace routing_engines
