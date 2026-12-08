#include "Mesh.h"

#include <array>
#include <optional>

namespace routing_engines
{

static void addExpensiveLanding(Mesh &mesh, int from, bool from_local)
{
    using namespace fpga;
    constexpr Coord departure{4, 3};
    constexpr int decoy_a = 90, decoy_b = 91;
    constexpr std::array corridor{
        Coord{5, 3}, Coord{6, 3}, Coord{7, 3}, Coord{8, 3}, Coord{9, 3},
        Coord{10, 3}, Coord{11, 3}, Coord{12, 3}, Coord{13, 3}, Coord{14, 3},
        Coord{15, 3}, Coord{16, 3}, Coord{17, 3}, Coord{18, 3}, Coord{19, 3},
        Coord{20, 3}, Coord{21, 3}, Coord{22, 3}, Coord{23, 3}, Coord{24, 3},
    };
    mesh.jump(departure, corridor.front(), from, decoy_a, 0, from_local);
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int entry : {decoy_a, decoy_b})
        {
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_a);
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_b, 1);
        }
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_b, CB_NODE_LOCAL, 182);
}
// Build a dead first landing with two continuations in each Crossbar.
// Called by checkDriverTakeoffs() and checkRetainedTakeoffs().
// Each lane needs its own resolved JUMP and landing DST in the fixture.

static void checkDriverTakeoffs(bool nested, bool multiple_outputs = false, bool held_sink = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 12);
    constexpr Coord source{4, 3}, sink{24, 9};
    constexpr int second_output = 18;
    auto task = connection(mesh, source, sink);
    if (multiple_outputs)
    {
        auto &tile = mesh.tile(source);
        auto &pins = const_cast<TileType &>(*tile.tile_type).pin_map;
        pins.output_nodes[tile.getNodeNum("LUT6", "O", task.from->pos)].setBit(second_output);
    }
    const Route expected = mesh.line({source, {4, 4}, {10, 5}, {16, 6}, {22, 7}, sink},
                                    multiple_outputs ? second_output : output_local);
    addExpensiveLanding(mesh, output_local, true);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = !held_sink;
    router.route_progress_stage = held_sink ? MOVING_DESTINATIONS_STAGE_INDEX : MOVING_TRUNKS_STAGE_INDEX;
    Task enclosing_task = task;
    enclosing_task.net_name = "enclosing_move";
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing_move;
    if (nested)
        enclosing_move.emplace(router, enclosing_task, true);
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    const auto before = work(Engine::moving_destination);
    const auto probe = held_sink ? MovingForwardProbe::protected_endpoint : MovingForwardProbe::normal;
    const bool complete = traceMovingConnection(router, task, true, probe);
    require(request.finish(complete),
            "one first landing consumed the entire placed Takeoff allowance");
    require(work(Engine::moving_destination) - before <=
                full_search_states_per_hop + 30,
            "Moving Trunks spent more than one landing's allowance before the usable Takeoff");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Require a later Takeoff to get search work in the selected Moving Trunks context.
// Called by case816() for scheduled and nested trunks with one or more mapped output LOCALs.

static void checkRetainedTakeoffs(bool held_sink)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 12);
    constexpr Coord driver{4, 1}, branch{4, 3}, sink{24, 9};
    auto task = connection(mesh, driver, sink);
    task.fanout = !held_sink;
    const auto trunk = mesh.line({driver, branch});
    Route expected{trunk[0], trunk[1], mesh.jump(branch, {4, 4}, landing_node),
        mesh.jump({4, 4}, {10, 5}, landing_node), mesh.jump({10, 5}, {16, 6}, landing_node),
        mesh.jump({16, 6}, {22, 7}, landing_node), mesh.jump({22, 7}, sink, landing_node)};
    mesh.ground(expected, sink, landing_node);
    addExpensiveLanding(mesh, landing_node, false);
    mesh.finalize();
    std::optional<Task> sibling_task;
    if (held_sink)
    {
        const auto binding = mesh.store(task, expected);
        require(fpga::truncateNetRoute(*task.net, binding, 2), "the fixture needs a source-connected prefix");
    }
    else
    {
        auto &sibling = mesh.cell(branch, "sibling", {{"I0", false}});
        mesh.net(*task.from, "O", sibling, "I0", "request");
        sibling_task = mesh.task(*task.net, *task.from, sibling);
        mesh.store(*sibling_task, trunk);
    }

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = held_sink ? MOVING_DESTINATIONS_STAGE_INDEX : MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    const auto before = work(Engine::moving_destination);
    const bool complete = traceMovingConnection(router, task, true,
        held_sink ? MovingForwardProbe::protected_endpoint : MovingForwardProbe::before_endpoint_relocation);
    require(request.finish(complete), "the first retained landing hid a later free exit");
    require(work(Engine::moving_destination) - before <= full_search_states_per_hop + 30,
            "a retained landing during Moving exceeded the Takeoff work limit");
    if (sibling_task)
        expectPath(mesh.route(*sibling_task), trunk);
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Finish a displaced Fanout or a held trunk from a retained arrival during Moving.
// Called by case816() to verify that a later exit from the same retained DST gets work.

void case816()
{
    checkDriverTakeoffs(false);
    checkDriverTakeoffs(true);
    checkDriverTakeoffs(true, true);
    checkDriverTakeoffs(true, false, true);
    checkRetainedTakeoffs(false);
    checkRetainedTakeoffs(true);
}
// Exercise the same Takeoff limit on driver outputs and retained branches.
// Called by runRoutingEngineRegression() for 8.16_moving_trunks_try_takeoff_after_expensive_landing.

} // namespace routing_engines
