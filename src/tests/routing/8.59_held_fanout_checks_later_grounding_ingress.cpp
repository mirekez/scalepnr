#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>

namespace routing_engines
{

void case859()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{3, 3}, retained{4, 3}, sibling{5, 3};
    constexpr Coord relay{4, 4}, approach{6, 5}, sink{7, 6};
    constexpr int relay_arrival = 80, bridge = 140, last_approach = 81;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, retained, sibling});

    Route branch{trunk[0], trunk[1],
                 mesh.jump(retained, relay, landing_node, relay_arrival, 1),
                 mesh.jump(relay, approach, bridge, last_approach, 2, true),
                 mesh.jump(approach, sink, last_approach)};
    mesh.arc(relay, CB_NODE_DST, relay_arrival, CB_NODE_LOCAL, bridge);
    mesh.ground(branch, sink, landing_node);
    constexpr Coord dead_relay{5, 5}, dead_end{4, 5};
    constexpr int early_dst = 2, approach_arrival = 90, relay_arrival_base = 110, dead_end_arrival = 130;
    constexpr int lanes = 15;
    const auto bad_terminal = mesh.jump(approach, sink, approach_arrival, early_dst, 1);
    mesh.arc(sink, CB_NODE_DST, early_dst, CB_NODE_LOCAL, input_local);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(approach, CB_NODE_DST, approach_arrival + lane, CB_NODE_SRC, bad_terminal.jump);
        const auto into_approach = mesh.jump(dead_relay, approach, relay_arrival_base,
                                                 approach_arrival + lane, lane);
        const auto into_relay = mesh.jump(dead_end, dead_relay, dead_end_arrival,
                                           relay_arrival_base + lane, lane);
        for (int predecessor = 1; predecessor < lanes; ++predecessor)
        {
            mesh.arc(dead_relay, CB_NODE_DST, relay_arrival_base + predecessor,
                     CB_NODE_SRC, into_approach.jump);
            mesh.arc(dead_end, CB_NODE_DST, dead_end_arrival + predecessor, CB_NODE_SRC, into_relay.jump);
        }
    }
    mesh.finalize();
    mesh.store(stable, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    const auto before = work(Engine::backward_join);
    require(tracePlacedMovingFixture(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the first Grounding ingress hid the later route to the retained branch");
    require(work(Engine::backward_join) - before < full_search_states_per_hop / 2,
            "the nearby pass spent its remaining allowance before joining the branch");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=nearby_retained_grounding") && event.contains("success=true");
    }), "the nearby retained probe missed a free three-JUMP return");
    expectPath(mesh.route(stable), trunk);
    expectPath(mesh.route(request), branch);
    mesh.audit();
}
// Route a held Fanout through the later Grounding entry after a dense dead end.
// Called by runRoutingEngineRegression() for 8.59_held_fanout_checks_later_grounding_ingress.

} // namespace routing_engines
