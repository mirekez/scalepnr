#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkVictimGrounding(bool alternative)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, anchor{2, 4}, sibling_at{2, 3};
    constexpr Coord relay_a{4, 4}, relay_b{6, 4}, sink{8, 4}, owner_source{8, 2};
    constexpr int terminal = 41, owner_dst = 73, contested = 61, bypass_joint = 62;
    auto &driver = mesh.cell(source, "request_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}});
    auto &input = mesh.cell(sink, "request_sink", {{"I0", false}});
    auto &owner_driver = mesh.cell(owner_source, "owner_driver", {{"O", true}});
    auto &owner_input = mesh.cell(sink, "owner_sink", {{"I0", false}}, false, "LUT6", 7);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I0", 7}].setBit(secondary_local);
    driver.outline.fixed = input.outline.fixed = owner_input.outline.fixed = true;

    auto &signal = mesh.net(driver, "O", sibling, "I0", "request");
    mesh.net(driver, "O", input, "I0", "request");
    const auto retained = mesh.task(signal, driver, sibling);
    auto request = mesh.task(signal, driver, input);
    request.fanout = true;
    auto &owner_signal = mesh.net(owner_driver, "O", owner_input, "I0", "owner");
    const auto owner = mesh.task(owner_signal, owner_driver, owner_input);
    const auto original_retained = mesh.line({source, anchor, sibling_at});
    Route requester{original_retained[0], original_retained[1],
        mesh.jump(anchor, relay_a, landing_node), mesh.jump(relay_a, relay_b, landing_node),
        mesh.jump(relay_b, sink, landing_node, terminal)};
    mesh.ground(requester, sink, terminal, input_local, contested);
    Route incumbent{mesh.pin(owner_source, output_local, true),
                    mesh.jump(owner_source, sink, output_local, owner_dst, 0, true)};
    mesh.ground(incumbent, sink, owner_dst, secondary_local, contested);
    mesh.arc(sink, CB_NODE_DST, owner_dst, CB_NODE_JOINT, bypass_joint);
    mesh.arc(sink, CB_NODE_JOINT, bypass_joint, CB_NODE_LOCAL, secondary_local);
    std::optional<Task> blocker;
    Route occupied_bypass;
    if (!alternative)
    {
        constexpr Coord blocker_source{7, 1}, blocker_sink{9, 6};
        constexpr int blocker_dst = 75;
        blocker = connection(mesh, blocker_source, blocker_sink);
        occupied_bypass = {mesh.pin(blocker_source, output_local, true),
            mesh.jump(blocker_source, sink, output_local, blocker_dst, 1, true),
            mesh.jump(sink, blocker_sink, blocker_dst, landing_node, 1, false, bypass_joint)};
        mesh.ground(occupied_bypass, blocker_sink, landing_node);
    }
    mesh.finalize();
    mesh.store(retained, original_retained);
    mesh.store(owner, incumbent);
    if (blocker)
        mesh.store(*blocker, occupied_bypass);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const std::vector<fpga::RouteCutNode> cuts{{sink, CB_NODE_JOINT, contested}};
    const auto before = work(Engine::preemption_replacement);
    require(pnr::provePreemptionReplacements(router, cuts, requester, false) == alternative,
            "the complete requester proof made the wrong decision for the owner input");
    if (!alternative)
        require(work(Engine::preemption_replacement) == before,
                "the complete requester proof traced to a disconnected victim input");
    const bool connected = pnr::route_detail::traceMovingConnection(router, request, true,
        pnr::route_detail::MovingForwardProbe::protected_endpoint);
    require(connected == alternative, "Grounding preview made the wrong decision for the owner input");
    require(active.finish(connected) == connected, "the request and its owner did not finish together");
    expectPath(mesh.route(retained), original_retained);
    expectPath(mesh.route(owner), incumbent);
    if (alternative)
    {
        expectPath(mesh.route(request), requester);
        require(mesh.tile(sink).cb.joint_busy.nodes.testBit(bypass_joint), "the owner did not lease its bypass");
    }
    else
    {
        expectPath(mesh.route(*blocker), occupied_bypass);
        require(work(Engine::preemption_replacement) == before,
                "reverse Grounding tried to replace a disconnected victim input");
    }
    mesh.audit();
}
// Exercise a same-Crossbar occupied Grounding with and without a surviving entry to the victim's input.
// Called by case788().

} // namespace

void case788()
{
    checkVictimGrounding(false);
    checkVictimGrounding(true);
}
// Reject a disconnected victim early and preserve a replacement from its retained DST.
// Called by runRoutingEngineRegression() for 7.88_moving_checks_victim_grounding_before_reverse_trace.

} // namespace routing_engines
