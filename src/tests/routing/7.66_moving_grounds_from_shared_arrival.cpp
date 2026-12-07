#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkSharedArrival(bool protected_owner, bool local_replacement)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, sink{6, 4}, sibling_at{8, 4}, owner_source{5, 2};
    constexpr Coord bypass_first{7, 1}, bypass_second{8, 2};
    constexpr Coord bypass_third{8, 3}, bypass_last{7, 4};
    constexpr int owner_dst = 82, bypass_dst = 83, first_joint = 60, second_joint = 61;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}});
    auto &load = mesh.cell(sink, "new_load", {{"I0", false}});
    auto &other_driver = mesh.cell(owner_source, "other_driver", {{"O", true}});
    auto &other_load = mesh.cell(sink, "other_load", {{"I1", false}}, false, "LUT6", 4);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I1", 4}].setBit(secondary_local);

    auto &net = mesh.net(driver, "O", sibling, "I0", "signal");
    mesh.net(driver, "O", load, "I0", "signal");
    const auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, load);
    branch.fanout = true;
    const auto trunk = mesh.line({source, sink, sibling_at});
    Route expected{trunk[0], trunk[1], mesh.pin(sink, input_local, false)};
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, second_joint);
    mesh.arc(sink, CB_NODE_JOINT, second_joint, CB_NODE_LOCAL, input_local);

    auto &other = mesh.net(other_driver, "O", other_load, "I1", "incumbent");
    other.route_protected = protected_owner;
    const auto incumbent = mesh.task(other, other_driver, other_load, "I1");
    Route original{mesh.pin(owner_source, output_local, true),
        mesh.jump(owner_source, sink, output_local, owner_dst, 2, true)};
    mesh.ground(original, sink, owner_dst, secondary_local, second_joint);
    mesh.arc(sink, CB_NODE_DST, owner_dst, CB_NODE_JOINT, first_joint);
    original[2].joint2 = first_joint;
    Route replacement(original.begin(), original.begin() + 2);
    if (local_replacement)
        mesh.ground(replacement, sink, owner_dst, secondary_local);
    else
    {
        replacement.resize(1);
        replacement.push_back(mesh.jump(owner_source, bypass_first, output_local, bypass_dst, 2, true));
        replacement.push_back(mesh.jump(bypass_first, bypass_second, bypass_dst, bypass_dst, 2));
        replacement.push_back(mesh.jump(bypass_second, bypass_third, bypass_dst, bypass_dst, 2));
        replacement.push_back(mesh.jump(bypass_third, bypass_last, bypass_dst, bypass_dst, 2));
        replacement.push_back(mesh.jump(bypass_last, sink, bypass_dst, bypass_dst, 2));
        mesh.ground(replacement, sink, bypass_dst, secondary_local);
    }
    mesh.finalize();
    mesh.store(seed, trunk);
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest request(router, branch, true);
    const bool completed = pnr::route_detail::traceMovingConnection(router, branch, true,
        pnr::route_detail::MovingForwardProbe::protected_endpoint);
    require(completed == !protected_owner,
            "occupied Grounding misclassified the held arrival or the JOINT owner");
    require(request.finish(completed) == completed, "the JOINT owner needs a complete replacement");
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(incumbent), protected_owner ? original : replacement);
    if (completed)
        expectPath(mesh.route(branch), expected);
    require(allNetOwnersMatch(mesh.tile(sink), CB_NODE_DST, landing_node,
                [&](const NetRouteRef &owner) { return owner.net == &net; }),
            "Grounding disturbed the source-connected DST");
    const int incumbent_arrival = completed && !local_replacement ? bypass_dst : owner_dst;
    require(allNetOwnersMatch(mesh.tile(sink), CB_NODE_DST, incumbent_arrival,
                [&](const NetRouteRef &owner) { return owner.net == &other; }),
            "the incumbent lost its arrival lease");
    for (int joint : {first_joint, second_joint})
        require(allNetOwnersMatch(mesh.tile(sink), CB_NODE_JOINT, joint,
                [&](const NetRouteRef &owner) { return owner.net == (completed ? &net : &other); }),
                "Grounding registered a wrong JOINT owner");
    require(router.route_stats.preempt_success == (protected_owner ? 0 : 1),
            "Grounding must replace only the eligible incumbent");
    mesh.audit();
}
// Branch from a retained arrival through two contested terminal JOINTs.
// Called by case766() for local and five-JUMP replacements and a protected incumbent.

} // namespace

void case766()
{
    checkSharedArrival(false, true);
    checkSharedArrival(false, false);
    checkSharedArrival(true, true);
}
// Check that the retained DST leases survive Grounding preemption.
// Called by runRoutingEngineRegression() for 7.66_moving_grounds_from_shared_arrival.

} // namespace routing_engines
