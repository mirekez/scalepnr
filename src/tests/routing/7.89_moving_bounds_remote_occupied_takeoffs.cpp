#include "Mesh.h"

#include <format>

namespace routing_engines
{
namespace
{

void checkRemoteOccupiedTakeoffWork(bool reconnecting_moved_output)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(32, 16);
    constexpr Coord driver{4, 6}, sibling_at{4, 8};
    constexpr Coord old_sink{25, 6}, new_sink{4, 3};
    constexpr int first_lane = 80, exit_count = 10, detour_lane = 100, detour_lanes = 4;
    constexpr int detour_end = 18;
    auto request = connection(mesh, driver, old_sink);
    request.fanout = true;
    request.from->outline.fixed = true;
    mesh.packable(new_sink);

    auto &sibling = mesh.cell(sibling_at, "existing_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, sibling_at});
    const auto expected = mesh.line({driver, new_sink});
    std::vector<std::pair<Task, Route>> incumbents;
    for (int lane = 0; lane < exit_count; ++lane)
    {
        const int row = lane + 2;
        const Coord owner_driver{1, row}, first_arrival{5, row}, owner_sink{7, row};
        const int owner_entry = 70 + lane, arrival = first_lane + lane;
        auto &owner = mesh.cell(owner_driver, "driver_" + std::to_string(lane), {{"O", true}});
        auto &load = mesh.cell(owner_sink, "load_" + std::to_string(lane), {{"I0", false}});
        auto &signal = mesh.net(owner, "O", load, "I0", "incumbent_" + std::to_string(lane));
        auto task = mesh.task(signal, owner, load);
        mesh.jump(driver, first_arrival, output_local, arrival, lane, true);
        Route original{mesh.pin(owner_driver, output_local, true),
                       mesh.jump(owner_driver, driver, output_local, owner_entry, 7, true),
                       mesh.jump(driver, first_arrival, owner_entry, arrival, lane),
                       mesh.jump(first_arrival, owner_sink, arrival, landing_node, 7)};
        mesh.ground(original, owner_sink, landing_node);
        mesh.store(task, original);
        incumbents.emplace_back(std::move(task), std::move(original));
        for (int continuation = 0; continuation < detour_lanes; ++continuation)
            mesh.jump(first_arrival, {6, row}, arrival, detour_lane + continuation, continuation);
        // End before the direction switch so these attempts spend Forward work on their suffixes.
        for (int x = 6; x < detour_end; ++x)
            for (int input = detour_lane; input < detour_lane + detour_lanes; ++input)
                for (int continuation = 0; continuation < detour_lanes; ++continuation)
                    mesh.jump({x, row}, {x + 1, row}, input, detour_lane + continuation, continuation);
    }
    // Keep the sink component check inconclusive without connecting it to any detour.
    for (int relay = 0; relay < 4; ++relay)
    {
        const Coord remote{25 + relay % 2, 7 + relay / 2};
        const auto incoming = mesh.jump(remote, old_sink, 187, 94 + relay, 6, true);
        mesh.arc(old_sink, CB_NODE_DST, incoming.dst, CB_NODE_LOCAL, input_local);
        for (int joint = 240; joint < 800; ++joint)
            mesh.arc(remote, CB_NODE_JOINT, joint, CB_NODE_SRC, incoming.jump);
    }
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    if (reconnecting_moved_output)
        router.moving_input_cells.insert(request.from);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const auto before = work(Engine::moving_destination);
    require(!traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "an occupied exit reached the disconnected placed sink");
    const auto expanded = work(Engine::moving_destination) - before;
    if (reconnecting_moved_output)
        require(expanded >= initial_moving_placement_states && expanded <= initial_moving_placement_states + 100,
                std::format("moved output consumed {} Forward states in occupied Takeoff", expanded));
    else
        require(expanded > initial_moving_placement_states + 100,
                std::format("ordinary placed Fanout lost its occupied work after {} Forward states", expanded));

    std::string reason;
    require(active.finish(router.routeWithSinkMoving(request, nullptr, &reason, false)), reason);
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    for (const auto &[task, original] : incumbents)
        expectPath(mesh.route(task), original);
    mesh.audit();
}
// Compare remote occupied Takeoff work with and without an enclosing move and verify sink relocation.
// Called by case789() for both kinds of Fanout.

} // namespace

void case789()
{
    checkRemoteOccupiedTakeoffWork(true);
    checkRemoteOccupiedTakeoffWork(false);
}
// Bound occupied Takeoff work for a moved driver and preserve the ordinary placed Fanout allowance.
// Called by runRoutingEngineRegression() for 7.89_moving_bounds_remote_occupied_takeoffs.

} // namespace routing_engines
