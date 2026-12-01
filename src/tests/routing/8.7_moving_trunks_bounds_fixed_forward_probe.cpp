#include "Mesh.h"

#include <array>

namespace routing_engines
{

enum class FallbackEntry
{
    moving_trunks,
    recursive_input,
    released_trunk,
    protected_input
};

// Exercise the same unreachable forward corridor before backward Takeoff.
// Called by case87() for standalone, recursive, released and protected connections.
// Each successive Crossbar needs two distinct arrivals and departures to exercise branching.
static void checkBackwardFallback(FallbackEntry entry)
{
    using namespace fpga;
    Mesh mesh;
    constexpr std::array<Coord, 18> corridor{{
        {0, 1}, {1, 1}, {2, 1}, {3, 1}, {4, 1}, {5, 1}, {6, 1}, {7, 1}, {8, 1},
        {8, 2}, {7, 2}, {6, 2}, {5, 2}, {4, 2}, {3, 2}, {2, 2}, {1, 2}, {0, 2}}};
    const Coord alternate{7, 8}, sink{8, 8};
    auto &driver = mesh.cell(corridor.front(), "driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    load.outline.fixed = true;
    auto &net = mesh.net(driver, "O", load, "I0", "data");
    auto task = mesh.task(net, driver, load);
    mesh.packable(alternate);
    const auto expected = mesh.line({alternate, sink});
    constexpr int other_landing = 33;
    mesh.jump(corridor[0], corridor[1], output_local, landing_node, 0, true);
    mesh.jump(corridor[0], corridor[1], output_local, other_landing, 1, true);
    for (size_t i = 1; i + 1 < corridor.size(); ++i)
        for (int arrival : {landing_node, other_landing})
        {
            mesh.jump(corridor[i], corridor[i + 1], arrival, landing_node, 0);
            mesh.jump(corridor[i], corridor[i + 1], arrival, other_landing, 1);
        }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = entry == FallbackEntry::moving_trunks;
    if (entry == FallbackEntry::released_trunk)
    {
        const Coord cut_tile{4, 4};
        const auto original = mesh.line({corridor.front(), cut_tile, sink});
        const size_t binding = mesh.store(task, original);
        mesh.cut(task, binding, cut_tile, original[2].jump);
        mesh.tile(cut_tile).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
        mesh.tile(corridor.front()).cb_type->local_src[output_local].nodes.clearBit(original[1].jump);
        mesh.finalize();
        load.pnr_completed = true;
        require(!router.repairCutRoute(task, binding, true) && router.movingTrunkWasReleased(task),
                "failed Repair did not leave a released Generic binding at the frozen sink");
        require(router.repair_restart_todo.size() == 1,
                "Repair did not queue the released Generic binding");
    }
    std::string reason;
    const auto before = work(Engine::moving_destination);
    const auto fixed_before = work(Engine::trace_forward);
    if (entry == FallbackEntry::protected_input)
    {
        router.moving_input_cells.insert(&driver);
        std::vector inputs{task};
        require(!router.moveInputSources(inputs, &reason) && !router.routeStageSearchCancelled(),
                "the disconnected protected input did not return to its parent");
        const auto expanded = work(Engine::moving_destination) - before;
        require(expanded > 0 && expanded <= 32768,
                "the protected input expanded " + std::to_string(expanded) + " Moving states");
        require(driver.coord == corridor.front() && load.coord == sink,
                "the bounded probe changed a protected placement");
        mesh.audit();
        return;
    }
    if (entry == FallbackEntry::recursive_input)
    {
        std::vector inputs{task};
        const bool routed = router.moveInputSources(inputs, &reason);
        require(routed, reason);
        require(!router.moving_trunks_stage,
                "recursive Moving Trunks leaked into Moving destinations");
    }
    else if (entry == FallbackEntry::moving_trunks)
    {
        require(!pnr::route_detail::traceMovingConnection(router, task),
                "the disconnected corridor unexpectedly reached Grounding");
        const bool routed = router.moveUnfinishedTrunk(task, nullptr, &reason);
        require(routed, reason);
    }
    else
    {
        std::vector<Task> source_retries;
        const auto restart = router.routeRepairRestarts("Moving destinations", 80, true, nullptr, source_retries);
        require(!restart.failed && restart.completed == 1,
                "the released trunk could not restart through backward Takeoff");
        require(router.moving_stage && !router.moving_trunks_stage,
                "the restart changed the surrounding Moving destinations stage");
    }
    const auto expanded = work(Engine::moving_destination) - before;
    if (entry == FallbackEntry::moving_trunks)
        require(expanded > 0 && expanded <= 32768,
                "the standalone probe expanded " + std::to_string(expanded) + " states");
    else
    {
        require(work(Engine::trace_forward) > fixed_before,
                "the placed driver probe did not run");
        require(expanded == 0,
                "a second probe repeated the driver-only search for " +
                    std::to_string(expanded) + " Moving states");
    }

    require(driver.coord == alternate && load.coord == sink,
            "backward tracing did not find the alternate Takeoff");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify that the disconnected placed probe leaves its backward Takeoff fallback available.
// Called by case87() for the three dispatch paths.

static void checkSharedPlacedAllowance()
{
    Mesh mesh;
    constexpr Coord source{0, 0}, fork{1, 0}, old_sink{0, 1}, sink{9, 9};
    constexpr int other_landing = 33;
    constexpr std::array<Coord, 18> retained{{
        fork, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {2, 2}, {2, 3}, {1, 3}, {1, 4},
        {2, 4}, {2, 5}, {1, 5}, {1, 6}, {2, 6}, {2, 7}, {1, 7}, {1, 8}, {2, 8}}};
    constexpr std::array<Coord, 17> new_takeoff{{
        {3, 0}, {4, 0}, {4, 1}, {3, 1}, {3, 2}, {4, 2}, {4, 3}, {3, 3}, {3, 4},
        {4, 4}, {4, 5}, {3, 5}, {3, 6}, {4, 6}, {4, 7}, {3, 7}, {3, 8}}};
    auto donor = connection(mesh, source, old_sink);
    const auto donor_path = mesh.line({source, fork, old_sink});
    auto &load = mesh.cell(sink, "unrouted_load", {{"I0", false}});
    mesh.net(*donor.from, "O", load, "I0", "request");
    auto task = mesh.task(*donor.net, *donor.from, load);
    task.fanout = true;

    const auto grow = [&](std::span<const Coord> corridor)
    {
        for (size_t i = 1; i < corridor.size(); ++i)
            for (int arrival : {landing_node, other_landing})
            {
                mesh.jump(corridor[i - 1], corridor[i], arrival, landing_node, 0);
                mesh.jump(corridor[i - 1], corridor[i], arrival, other_landing, 1);
            }
    };
    // Load two separate, converging decoys so each handoff can spend substantial work.
    // Called for the retained branch and the mapped driver LOCAL.
    // Each pair of arrivals needs its own arcs to both departures.
    grow(retained);
    grow(new_takeoff);
    mesh.jump(source, new_takeoff.front(), output_local, landing_node, 0, true);
    mesh.line({{8, 9}, sink});
    mesh.finalize();
    mesh.store(donor, donor_path);

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    require(!pnr::route_detail::traceMovingConnection(
                mesh.router, task, false, pnr::route_detail::MovingForwardProbe::before_endpoint_relocation),
            "a disconnected placed probe reached Grounding");
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded > 16000 && expanded <= 32768,
            "retained and driver probes expanded " + std::to_string(expanded) + " states in one placed attempt");
    expectPath(mesh.route(donor), donor_path);
    mesh.audit();
}
// Charge the retained branches and mapped driver LOCAL to one placed forward allowance.
// Called by case87().

void case87()
{
    checkBackwardFallback(FallbackEntry::moving_trunks);
    checkBackwardFallback(FallbackEntry::recursive_input);
    checkBackwardFallback(FallbackEntry::released_trunk);
    checkBackwardFallback(FallbackEntry::protected_input);
    checkSharedPlacedAllowance();
}
// Check placed forward bounds across recursive and deferred Moving entry points.
// Called by runRoutingEngineRegression() for 8.7_moving_trunks_bounds_fixed_forward_probe.

} // namespace routing_engines
