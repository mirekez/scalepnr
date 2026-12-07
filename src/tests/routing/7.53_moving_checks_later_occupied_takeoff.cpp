#include "Mesh.h"

namespace routing_engines
{
namespace
{

Transit occupyTakeoff(Mesh &mesh, const Wire &takeoff, Coord upstream, Coord load,
                      int owner_entry, std::string_view name)
{
    auto &driver = mesh.cell(upstream, std::string(name) + "_driver", {{"O", true}});
    auto &sink = mesh.cell(load, std::string(name) + "_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sink, "I0", name);
    auto task = mesh.task(net, driver, sink);
    constexpr int input_dst = 153;
    Route original{mesh.pin(upstream, output_local, true),
                   mesh.jump(upstream, takeoff.from, output_local, owner_entry, 7, true),
                   mesh.jump(takeoff.from, takeoff.to, owner_entry, takeoff.dst,
                             takeoff.jump & 15),
                   mesh.jump(takeoff.to, load, takeoff.dst, input_dst, 7)};
    mesh.ground(original, load, input_dst);
    Route bypass{original[0], original[1],
                 mesh.jump(takeoff.from, load, owner_entry, input_dst, 8)};
    mesh.ground(bypass, load, input_dst);
    const size_t binding = mesh.store(task, original);
    return {std::move(task), std::move(original), std::move(bypass), binding};
}
// Install the occupied physical Takeoff and a replacement from its owner's retained DST.
// Called by case753() for both competing first landings.

void checkPlacementAfterOccupiedTakeoff()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 1}, old_sink{9, 2}, first{1, 1}, later{0, 2}, selected{0, 4};
    constexpr int decoy = 90, good = 55, lanes = 6;
    auto task = connection(mesh, source, old_sink);
    task.from->outline.fixed = true;
    mesh.packable(selected);
    const auto dead_takeoff = mesh.jump(source, first, output_local, decoy, 0, true);
    const auto useful_takeoff = mesh.jump(source, later, output_local, good, 0, true);
    const auto dead_owner = occupyTakeoff(mesh, dead_takeoff, {0, 0}, {2, 0}, 70, "placement_dead");
    const auto useful_owner = occupyTakeoff(mesh, useful_takeoff, {1, 0}, {0, 3}, 71, "placement_live");

    for (int x = first.x; x < 9; ++x)
        for (int entry = 0; entry < lanes; ++entry)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump({x, 1}, {x + 1, 1}, decoy + entry, decoy + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.arc({9, 1}, CB_NODE_DST, decoy + lane, CB_NODE_LOCAL, 181 + lane);

    Route expected{mesh.pin(source, output_local, true), useful_takeoff,
                   mesh.jump(later, selected, good, good)};
    mesh.ground(expected, selected, good);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool moved = router.moveUnfinishedCell(task, nullptr, &task, &reason);
    require(moved, reason);
    require(task.to->coord == selected && router.routeTaskIsComplete(task),
            "the later occupied landing did not reach the packable sink");
    require(work(Engine::moving_destination) - before <
                3 * pnr::route_detail::full_search_states_per_hop,
            "sink placement repeated expensive occupied landing work");
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the accepted cut did not finish the incumbent's replacement in the same call");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(dead_owner.task), dead_owner.original);
    expectPath(mesh.route(useful_owner.task), useful_owner.bypass);
    mesh.audit();
}
// Move the sink past a later occupied Takeoff after one landing's bounded proof fails.
// Called by case753() before the fixed-endpoint proof.
// Six physical lanes per Tile create more suffix states than one landing can spend.

} // namespace

void case753()
{
    checkPlacementAfterOccupiedTakeoff();
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord source{0, 1}, sink{9, 8}, first{1, 1}, later{0, 2};
    constexpr int decoy = 90, good = 55;
    auto task = connection(mesh, source, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto dead_takeoff = mesh.jump(source, first, output_local, decoy, 0, true);
    const auto useful_takeoff = mesh.jump(source, later, output_local, good, 0, true);
    const auto dead_owner = occupyTakeoff(mesh, dead_takeoff, {0, 0}, {2, 0}, 70, "dead_owner");
    const auto useful_owner = occupyTakeoff(mesh, useful_takeoff, {1, 0}, {0, 3}, 71, "useful_owner");

    for (int x = first.x; x < sink.x; ++x)
        for (int entry = 0; entry < 4; ++entry)
            for (int lane = 0; lane < 4; ++lane)
                mesh.jump({x, 1}, {x + 1, 1}, decoy + entry, decoy + lane, lane);
    for (int lane = 0; lane < 4; ++lane)
        mesh.arc({sink.x, 1}, CB_NODE_DST, decoy + lane, CB_NODE_LOCAL, 181 + lane);

    Route expected{mesh.pin(source, output_local, true), useful_takeoff};
    for (int x = later.x; x < 5; ++x)
    {
        for (int lane = 0; lane < 3; ++lane)
        {
            mesh.jump({x, 2}, {x + 1, 2}, good, decoy + lane, lane);
            for (int entry = 0; entry < 3; ++entry)
                mesh.jump({x, 2}, {x + 1, 2}, decoy + entry, decoy + lane, lane);
        }
        expected.push_back(mesh.jump({x, 2}, {x + 1, 2}, good, good, 3));
    }
    for (int lane = 0; lane < 3; ++lane)
        mesh.arc({5, 2}, CB_NODE_DST, decoy + lane, CB_NODE_LOCAL, 181 + lane);
    expected.push_back(mesh.jump({5, 2}, {5, 3}, good, good));
    expected.push_back(mesh.jump({5, 3}, {9, 7}, good, good));
    expected.push_back(mesh.jump({9, 7}, sink, good, good));
    mesh.ground(expected, sink, good);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    const bool complete = traceMovingConnection(router, task, true,
                                               MovingForwardProbe::before_endpoint_relocation);
    require(request.finish(complete), "an expensive occupied landing prevented the later Takeoff proof");
    require(work(Engine::moving_destination) - before <= 2 * full_search_states_per_hop,
            "one occupied landing used the shared suffix allowance");
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the cut did not finish the useful owner's replacement in the same call");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(dead_owner.task), dead_owner.original);
    expectPath(mesh.route(useful_owner.task), useful_owner.bypass);
    mesh.audit();
}
// Prove a path from a later occupied Takeoff before publishing its owner's bypass.
// Called by runRoutingEngineRegression() for 7.53_moving_checks_later_occupied_takeoff.

} // namespace routing_engines
