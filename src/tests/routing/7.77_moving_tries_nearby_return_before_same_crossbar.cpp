#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case777()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{0, 4}, nearby{2, 4}, sink{8, 5};
    constexpr Coord turn{2, 5}, detour{1, 5};
    constexpr int first_arrival = 80, second_arrival = 81, return_arrival = 82;
    constexpr int sibling_arrival = 83, terminal_arrival = 84;

    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sink, "completed_sibling", {{"I1", false}}, false, "LUT6", 7);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I1", 7}].setBit(secondary_local);
    mesh.net(*request.from, "O", sibling, "I1", "request");
    const auto seed = mesh.task(*request.net, *request.from, sibling, "I1");
    Route trunk{mesh.pin(driver, output_local, true),
                mesh.jump(driver, nearby, output_local, landing_node, 0, true),
                mesh.jump(nearby, sink, landing_node, sibling_arrival)};
    mesh.ground(trunk, sink, sibling_arrival, secondary_local);

    Route expected{trunk[0], trunk[1], mesh.jump(nearby, turn, landing_node, first_arrival),
                   mesh.jump(turn, detour, first_arrival, second_arrival),
                   mesh.jump(detour, turn, second_arrival, return_arrival),
                   mesh.jump(turn, sink, return_arrival, terminal_arrival)};
    mesh.ground(expected, sink, terminal_arrival);

    mesh.finalize();
    mesh.store(seed, trunk);
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    require(traceMovingConnection(router, request, true,
                                  MovingForwardProbe::before_endpoint_relocation),
            "Moving did not Ground the four-JUMP nearby branch");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=retained_crossbar_grounding");
    }), "Moving searched the same-Crossbar return before the free nearby branch");
    // Detect the expensive return that must follow the nearby branch check.
    // Called for each placed Moving Grounding decision in case777().
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(seed), trunk);
    require(router.route_stats.preempt_success == 0,
            "the nearby branch displaced another route");
    mesh.audit();
}
// Prove a short return from a nearby retained DST before a same-Crossbar detour.
// Called by runRoutingEngineRegression() for 7.77_moving_tries_nearby_return_before_same_crossbar.

} // namespace routing_engines
