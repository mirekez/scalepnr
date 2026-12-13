#include "FastSearch.h"
#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>

namespace routing_engines
{
namespace
{

Wire addLocalGroundingDetour(Mesh &mesh, Coord driver, Coord entry, Coord sink, int detour)
{
    using namespace fpga;
    constexpr int relay = 150;
    const auto takeoff = mesh.jump(driver, entry, output_local, landing_node, 0, true);
    mesh.arc(entry, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);
    mesh.arc(sink, CB_NODE_LOCAL, relay, CB_NODE_LOCAL, input_local);

    const int outer = sink.x - detour;
    const auto link = [&](Coord from, Coord to)
    {
        auto &departure = mesh.tile(from);
        auto &landing = mesh.tile(to);
        CBType::ResolvedLocal hop{};
        hop.delta = to - from;
        hop.target_cb_type_id = landing.cb_type->type_id;
        hop.target_nodes.setBit(relay);
        departure.cb_type->local_by_local[relay].push_back(hop);
    };
    // Add one resolved numeric LOCAL link along the fixture's terminal chain.
    // Called for the three sides of that chain in addLocalGroundingDetour().
    for (int x = entry.x; x > outer; --x)
        link({x, entry.y}, {x - 1, entry.y});
    for (int y = entry.y; y < sink.y; ++y)
        link({outer, y}, {outer, y + 1});
    for (int x = outer; x < sink.x; ++x)
        link({x, sink.y}, {x + 1, sink.y});
    return takeoff;
}
// Add one Takeoff and a typed Grounding chain with a controlled lateral detour.
// Called by checkLocalGroundingOvershoot() and checkPlacedTrunkGroundingChoice().

void checkLocalGroundingOvershoot(int detour, int allowance, bool expected)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{8, 2}, source_hint{7, 2}, entry{8, 4}, sink{8, 8};
    const auto task = connection(mesh, driver, sink);
    const auto takeoff = addLocalGroundingDetour(mesh, driver, entry, sink, detour);
    mesh.finalize();

    auto index = mesh.router.backwardResolveIndex(sink, 10);
    NodeMask inputs;
    inputs.setBit(input_local);
    const auto probe = [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == driver && src == takeoff.jump;
    };
    // Accept the only Takeoff after Grounding offers its exact incoming DST.
    // Passed to traceBackwardToTakeoff() in checkLocalGroundingOvershoot().
    bool wider_landing_seen = false;
    const auto result = runIsolatedMovingTrace(mesh.router, task.net_name, [&]
    {
        const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
        return pnr::traceBackwardToTakeoff(
            mesh.tile(sink), inputs, source_hint, index, probe, stop, nullptr, nullptr, 2000, {},
            Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, nullptr, driver,
            {.tiles = allowance, .wider_landing_seen = &wider_landing_seen,
             .bound_local_grounding = true});
    });
    require(result.success == expected,
            std::format("typed Grounding with detour {} and allowance {} returned {}",
                        detour, allowance, result.success));
    require(wider_landing_seen == (detour == pnr::held_route_overshoot_tiles && !expected),
            "the trace reported the wrong wider Grounding alternative");
    if (expected)
    {
        expectPath(result.fragments, {takeoff, mesh.pin(sink, input_local, false)});
        const auto local_hops = std::ranges::count_if(result.fragments, [](const Wire &wire)
        {
            return wire.type == Wire::WIRE_ROUTE_EDGE && wire.from != wire.to &&
                wire.from_node_type == CB_NODE_LOCAL && wire.to_node_type == CB_NODE_LOCAL;
        });
        // Count the resolved LOCAL chain separately from the fixture's physical JUMP.
        // Called by checkLocalGroundingOvershoot() to verify the accepted route.
        require(local_hops == 2 * detour + sink.y - entry.y,
                "the trace lost a resolved LOCAL link");
    }

    mesh.audit();
}
// Trace a single legal Takeoff and a typed Grounding chain with a controlled lateral detour.
// Called by case840() at the ordinary and widened corridor boundaries.

void checkPlacedTrunkGroundingChoice(bool has_shorter_route)
{
    Mesh mesh;
    constexpr Coord driver{8, 2}, entry{8, 4}, sink{8, 8};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto detour = addLocalGroundingDetour(mesh, driver, entry, sink, 8);
    Route shorter;
    if (has_shorter_route)
        shorter = mesh.line({driver, {8, 3}, {1, 5}, {1, 7}, sink}, output_local, input_local, 1);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = false;
    std::string reason;
    const bool completed = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr,
                                                         nullptr, nullptr, /*fixed_endpoints=*/true);
    require(completed, std::format("placed trunk with alternative={} failed: {}", has_shorter_route, reason));
    if (has_shorter_route)
        expectPath(mesh.route(task), shorter);
    else
        expectPath(mesh.route(task), {detour, mesh.pin(sink, input_local, false)});
    require(task.from->coord == driver && task.to->coord == sink && router.pending_route_todo.empty(),
            "the Grounding choice moved an endpoint or deferred the trunk");
    mesh.audit();
}
// Prefer the shorter proved route at the placed driver and accept the detour when it is the only route.
// Called by case840() with and without a second physical route through the seven-Tile corridor.

void checkPlacedGroundingSkipsRemoteLocalFanIn()
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord driver{8, 2}, entry{8, 4}, sink{8, 8}, nearby{8, 6}, remote{0, 8};
    constexpr int remote_local = 150, nearby_local = 151, nearby_dst = 80, remote_joint = 90;
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    addLocalGroundingDetour(mesh, driver, entry, sink, 8);
    mesh.arc(sink, CB_NODE_LOCAL, remote_local, CB_NODE_JOINT, remote_joint);
    mesh.arc(sink, CB_NODE_JOINT, remote_joint, CB_NODE_LOCAL, input_local);
    for (int joint = 100; joint < 2500; ++joint)
        mesh.arc(remote, CB_NODE_JOINT, joint, CB_NODE_LOCAL, remote_local);

    const auto takeoff = mesh.jump(driver, nearby, output_local, nearby_dst, 1, true);
    mesh.arc(nearby, CB_NODE_DST, nearby_dst, CB_NODE_LOCAL, nearby_local);
    CBType::ResolvedLocal link{};
    link.delta = sink - nearby;
    link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
    link.target_nodes.setBit(nearby_local);
    mesh.tile(nearby).cb_type->local_by_local[nearby_local].push_back(link);
    mesh.arc(sink, CB_NODE_LOCAL, nearby_local, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::backward_join);
    std::string reason;
    require(router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr,
                                        nullptr, nullptr, /*fixed_endpoints=*/true), reason);
    expectPath(mesh.route(task), {takeoff, mesh.pin(sink, input_local, false)});
    const auto spent = work(Engine::backward_join) - before;
    require(spent < 200, "placed Grounding spent " + std::to_string(spent) + " states on remote LOCAL fan-in");
    mesh.audit();
}
// Reach an in-bounds typed Grounding without enumerating remote LOCAL predecessors first.
// Called by case840() to check the fixed driver's first bounded searches.
// The loop adds distinct predecessor nodes behind the remote LOCAL link.

} // namespace

void case840()
{
    checkLocalGroundingOvershoot(5, pnr::route_overshoot_tiles, true);
    checkLocalGroundingOvershoot(7, pnr::route_overshoot_tiles, false);
    checkLocalGroundingOvershoot(7, pnr::held_route_overshoot_tiles, true);
    checkLocalGroundingOvershoot(8, pnr::held_route_overshoot_tiles, false);
    checkPlacedTrunkGroundingChoice(true);
    checkPlacedTrunkGroundingChoice(false);
    checkPlacedGroundingSkipsRemoteLocalFanIn();
}
// Check LOCAL bounds in the shorter placed proof and preserve an eligible detour when needed.
// Called by runRoutingEngineRegression() for 8.40_moving_trunks_bounds_local_grounding.

} // namespace routing_engines
