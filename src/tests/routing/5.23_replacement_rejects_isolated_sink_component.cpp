#include "Mesh.h"

namespace routing_engines
{

static void checkReplacement(bool bypass, bool large_component = false)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{7, 8}, retained{8, 8}, contested{7, 6}, sink{7, 0};
    auto victim = connection(mesh, source, sink);
    auto requester = connection(mesh, {6, 6}, contested);
    const auto incumbent = mesh.line({source, retained, contested, {7, 4}, {7, 2}, sink});
    const auto requested = mesh.line({{6, 6}, contested});

    constexpr int first_arrival = 100, lanes = 12;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(retained, {8, 7}, anchor_node, first_arrival + lane, lane);
        for (int y = 7; y > 1; --y)
        {
            const auto wire = mesh.jump({8, y}, {8, y - 1}, first_arrival, first_arrival + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc({8, y}, CB_NODE_DST, first_arrival + arrival, CB_NODE_SRC, wire.jump);
        }
    }

    Route alternate;
    if (bypass)
    {
        alternate = mesh.line({source, retained, {9, 7}, {9, 6}, {9, 5}, {9, 4},
                               {9, 3}, {9, 2}, {9, 1}},
                              output_local, input_local, 14);
        alternate[1] = incumbent[1];
        alternate.resize(alternate.size() - 2);
        constexpr int alternate_arrival = 71;
        alternate.push_back(mesh.jump({9, 1}, sink, anchor_node, alternate_arrival, 14));
        mesh.ground(alternate, sink, alternate_arrival, input_local, large_component ? 380 : -1);
    }
    if (large_component)
    {
        // Reverse leaves exhaust the check's allowance before it can reject a path.
        for (int joint = 230; joint < 310; ++joint)
            mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }

    mesh.finalize();
    mesh.store(victim, incumbent);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    const std::vector<RouteCutNode> cuts{{contested, CB_NODE_DST, anchor_node}};
    const auto before = work(Engine::preemption_replacement);
    const bool replaced = router.replacePreemptedRoutes(requester, cuts, requested);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(replaced == bypass, "replacement must reach the exact victim input");
    if (bypass)
    {
        mesh.store(requester, requested);
        expectPath(mesh.route(victim), alternate);
        expectPath(mesh.route(requester), requested);
    }
    else
    {
        require(expanded < 50, "explored " + std::to_string(expanded) +
                                   " forward states for a sink isolated by the requester");
        expectPath(mesh.route(victim), incumbent);
    }
    mesh.audit();
}
// Compare a disconnected replacement with one that has an alternate Landing.
// Called by case523() for each projected lease configuration.

void case523()
{
    checkReplacement(false);
    checkReplacement(true);
    checkReplacement(true, true);
}
// Check that replacement avoids disconnected forward transit and preserves a real bypass.
// Called by runRoutingEngineRegression() for 5.23_replacement_rejects_isolated_sink_component.

}
