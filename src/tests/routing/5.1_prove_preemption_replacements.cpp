#include "Mesh.h"
#include "MovingRollback.h"

namespace routing_engines
{
namespace
{

// Check that the victim's complete replacement is present as soon as preemption succeeds.
// Called by case51().
void checkProvedReplacement()
{
    Mesh mesh;
    auto requester = connection(mesh, {3, 3}, {7, 3});
    const auto proposed = mesh.line({{3, 3}, {4, 3}, {7, 3}});
    const auto victim = occupyJump(mesh, proposed[1]);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest scope(mesh.router, requester, true);
    require(pnr::RouteDesign::preemptTakeoff(&mesh.router, proposed[1], requester, true,
                                            nullptr, false, false, proposed),
            "Takeoff rejected a proved replacement");
    expectPath(mesh.route(victim.task), victim.bypass);
    require(fpga::isRouteComplete(mesh.route(victim.task)),
            "the victim's replacement was incomplete when preemption returned");
    mesh.store(requester, proposed);
    require(scope.finish(true), "the requester could not use the proved Takeoff");
    mesh.audit();
}

// Prove a replacement from the closest retained arrival after a straight or winding detour.
// Called by case51().
void checkTakeoffAfterDetour(bool winding)
{
    Mesh mesh;
    constexpr Coord driver{1, 5}, turn{3, 5}, blocked{7, 3}, landing{7, 5}, sink{3, 7};
    auto victim = connection(mesh, driver, sink);
    auto requester = connection(mesh, blocked, landing);
    const auto original = winding
        ? mesh.line({driver, turn, {3, 3}, {5, 3}, {5, 5}, blocked, landing, sink})
        : mesh.line({driver, turn, {3, 3}, {5, 3}, blocked, landing, sink});
    if (winding)
        mesh.jump(blocked, {8, 3}, anchor_node);
    const auto bypass = mesh.line({driver, turn, sink});
    const auto proposed = mesh.line({blocked, landing});
    mesh.finalize();
    mesh.store(victim, original);
    mesh.audit();

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.moving_stage = router.moving_trunks_stage = true;
    pnr::RouteDesign::ActiveRouteRequest scope(router, requester, true);
    require(pnr::RouteDesign::preemptTakeoff(&router, proposed[1], requester, true,
                                            nullptr, false, false, proposed),
            "Takeoff missed the victim's earlier exit toward its sink");
    expectPath(mesh.route(victim), bypass);
    mesh.store(requester, proposed);
    require(scope.finish(true), "the requester failed to claim the occupied JUMP");
    mesh.audit();
}

// Verify rollback after a failed joint proof and placed recovery after a Landing cut.
// Called by case51().
void checkBothVictimsAreRequired()
{
    Mesh mesh;
    auto requester = connection(mesh, {2, 1}, {5, 1});
    auto one = connection(mesh, {1, 3}, {7, 3});
    auto two = connection(mesh, {1, 5}, {7, 5});
    const auto first = mesh.line({{1, 3}, {2, 3}, {3, 3}, {5, 3}, {7, 3}});
    const auto second = mesh.line({{1, 5}, {2, 5}, {3, 5}, {5, 5}, {7, 5}});
    const auto candidate = mesh.line({{2, 1}, {5, 1}});
    const auto arrival = mesh.line({{2, 1}, {7, 5}, {5, 1}});
    Route alternate{mesh.pin({1, 5}, output_local, true),
                    mesh.jump({1, 5}, {7, 5}, output_local, anchor_node + 1, 1, true)};
    mesh.ground(alternate, {7, 5}, anchor_node + 1);
    mesh.store(one, first);
    mesh.store(two, second);
    const auto &hop = first[3];
    mesh.jump(hop.from, hop.to, hop.local, hop.dst, 8);
    mesh.finalize();
    const std::vector<fpga::RouteCutNode> cuts{
        {first[3].from, fpga::CB_NODE_SRC, first[3].jump},
        {second[3].from, fpga::CB_NODE_SRC, second[3].jump}};
    require(!mesh.router.replacePreemptedRoutes(requester, cuts, candidate),
            "a requester was allowed to replace only one of its two victims");
    expectPath(mesh.route(one), first);
    expectPath(mesh.route(two), second);
    require(mesh.router.route_stats.preempt_success == 0 && mesh.router.pending_route_todo.empty(),
            "a failed proof published routing changes or queued work");
    mesh.audit();

    // The retained prefix cannot reach the alternate arrival, but the original driver can.
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest request(router, requester, true);
    pnr::MovingRollback movement(&request.cuts);
    require(router.replacePreemptedRoutes(requester, {{{7, 5}, fpga::CB_NODE_DST, anchor_node}}, arrival),
            "displaced sink skipped its free route at the existing placement");
    expectPath(mesh.route(two), alternate);
    mesh.store(requester, arrival);
    require(request.finish(true), "the requester failed to use the vacated arrival");
    mesh.audit();
}

// Prove a DST-only cut at a typed JUMP can leave through another SRC of the preceding Crossbar.
// Called by case51().
void checkTypedArrivalReplacement()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{1, 5}, turn{3, 5}, landing{5, 5}, sink{7, 5};
    auto victim = connection(mesh, driver, sink);
    auto requester = connection(mesh, {5, 3}, {5, 7});
    const auto proposed = mesh.line({{5, 3}, landing, {5, 7}});
    const auto occupied = mesh.jump(turn, landing, anchor_node);

    Wire through;
    through.type = Wire::WIRE_ROUTE_EDGE;
    through.from = through.to = turn;
    through.from_node_type = CB_NODE_DST;
    through.from_node = anchor_node;
    through.to_node_type = CB_NODE_SRC;
    through.to_node = occupied.jump;
    Wire arrival;
    arrival.type = Wire::WIRE_ROUTE_EDGE;
    arrival.from = turn;
    arrival.to = landing;
    arrival.from_node_type = CB_NODE_SRC;
    arrival.from_node = occupied.jump;
    arrival.to_node_type = CB_NODE_DST;
    arrival.to_node = anchor_node;

    Route prefix{mesh.pin(driver, output_local, true),
                 mesh.jump(driver, turn, output_local, anchor_node, 0, true)};
    Route original = prefix;
    original.insert(original.end(), {through, arrival, mesh.jump(landing, sink, anchor_node)});
    mesh.ground(original, sink, anchor_node);
    Route bypass = prefix;
    bypass.push_back(mesh.jump(turn, sink, anchor_node, anchor_node + 1));
    mesh.ground(bypass, sink, anchor_node + 1);
    mesh.finalize();
    mesh.store(victim, original);
    mesh.audit();

    require(mesh.router.replacePreemptedRoutes(requester, {{landing, CB_NODE_DST, anchor_node}}, proposed),
            "a DST-only cut left the victim on the SRC of the displaced JUMP");
    expectPath(mesh.route(victim), bypass);
    mesh.store(requester, proposed);
    mesh.audit();
}

} // namespace

// Run the success and rejection checks for proving all replacement routes.
// Called by the numbered routing regression runner.
void case51()
{
    checkProvedReplacement();
    checkTakeoffAfterDetour(false);
    checkTakeoffAfterDetour(true);
    checkBothVictimsAreRequired();
    checkTypedArrivalReplacement();
}
} // namespace routing_engines
