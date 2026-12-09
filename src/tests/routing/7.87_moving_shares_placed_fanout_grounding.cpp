#include "Mesh.h"

#include <algorithm>
#include <format>

namespace routing_engines
{

void case787()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 20);
    constexpr Coord driver{17, 6}, old_sink{11, 10}, new_sink{16, 9};
    constexpr Coord first_branch{16, 6}, sibling_at{14, 6};
    constexpr Coord branch_approach{13, 7}, driver_approach{12, 9};
    auto request = connection(mesh, driver, old_sink);
    request.fanout = true;
    request.from->outline.fixed = true;
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, first_branch, sibling_at});
    mesh.packable(new_sink);
    Route replacement{trunk[0], trunk[1], mesh.jump(first_branch, new_sink, landing_node)};
    mesh.ground(replacement, new_sink, landing_node);

    for (int lane = 0; lane < 7; ++lane)
    {
        mesh.jump(sibling_at, branch_approach, landing_node, 80 + lane, lane);
        mesh.jump(driver, driver_approach, output_local, 90 + lane, lane + 2, true);
        mesh.jump(branch_approach, {12, 8}, 80 + lane, 97);
        mesh.jump(driver_approach, {10, 9}, 90 + lane, 98);
    }
    mesh.arc({12, 8}, CB_NODE_DST, 97, CB_NODE_LOCAL, 190);
    mesh.arc({10, 9}, CB_NODE_DST, 98, CB_NODE_LOCAL, 190);

    constexpr int unrelated_entry = 66;
    mesh.jump({9, 9}, old_sink, background_output, unrelated_entry, 0, true);
    mesh.arc(old_sink, CB_NODE_DST, unrelated_entry, CB_NODE_JOINT, 220);
    mesh.arc(old_sink, CB_NODE_JOINT, 220, CB_NODE_JOINT, 230);
    for (int joint = 240; joint < 2700; ++joint)
    {
        mesh.arc(old_sink, CB_NODE_JOINT, 230, CB_NODE_JOINT, joint);
        mesh.arc(old_sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_preemption_enabled = false;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::backward_join);
    require(!router.routeFanoutTask(request, 0, MovingForwardProbe::before_endpoint_relocation),
            "the unrelated component reached the placed sink");
    const auto expanded = work(Engine::backward_join) - before;
    require(request.to->coord == old_sink, "the placed probe moved the sink");
    for (const auto *phase : {"phase=retained_tree", "phase=source_exit"})
        require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
        {
            return event.contains("CONNECTION_BEGIN") && event.contains(phase);
        }), std::format("the placed probe skipped {}", phase));
    require(expanded > 0 && expanded <= ROUTE_DIRECTION_SWITCH_DISTANCE * full_search_states_per_hop,
            std::format("the placed Fanout used {} Grounding states", expanded));

    router.route_preemption_enabled = true;
    std::string reason;
    require(router.routeWithSinkMoving(request, nullptr, &reason, false), reason);
    require(request.to->coord == new_sink && router.routeTaskIsComplete(request),
            "Moving destinations did not connect the alternate sink");
    expectPath(mesh.route(request), replacement);
    expectPath(mesh.route(retained), trunk);
    require(router.pending_route_todo.empty(), "the sink move left unfinished connections");
    mesh.audit();
}
// Bound both placed Fanout phases before completing a sink move from the retained tree.
// Called by runRoutingEngineRegression() for 7.87_moving_shares_placed_fanout_grounding.

} // namespace routing_engines
