#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>

namespace routing_engines
{

// Leave Landing work for a later first JUMP and finish its typed route at the placed endpoints.
// Called by case836() for the two variants of the first anchor.
static void checkLaterTakeoff(bool direct_corridor)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(32, 16);
    constexpr Coord source{22, 6}, sink{12, 8};
    constexpr Coord first_anchor{26, 10}, turn{16, 10}, approach{12, 10};
    constexpr int relay_local = 196;
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, first_anchor, turn, approach, sink});
    mesh.tile(first_anchor).cb_type->dst_src[anchor_node].nodes.clearBit(expected[2].jump);
    mesh.arc(first_anchor, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, relay_local);
    mesh.arc(first_anchor, CB_NODE_LOCAL, relay_local, CB_NODE_SRC, expected[2].jump);
    if (direct_corridor)
    {
        constexpr int corridor_lane = 100;
        for (int lane = 0; lane < 4; ++lane)
            mesh.jump(first_anchor, {25, 10}, anchor_node, corridor_lane + lane, lane);
        for (int x = 25; x > 18; --x)
            for (int from = 0; from < 4; ++from)
                for (int to = 0; to < 4; ++to)
                    mesh.jump({x, 10}, {x - 1, 10}, corridor_lane + from, corridor_lane + to, to);
        for (int lane = 0; lane < 4; ++lane)
            mesh.arc({18, 10}, CB_NODE_DST, corridor_lane + lane, CB_NODE_LOCAL, 187);
    }

    constexpr Coord false_anchor{17, 7}, false_exit{15, 7};
    for (int lane = 0; lane < 7; ++lane)
    {
        const auto decoy = mesh.jump(source, false_anchor, output_local, 80 + lane, lane, true);
        mesh.jump(false_anchor, false_exit, decoy.dst, 97);
    }
    mesh.arc(false_exit, CB_NODE_DST, 97, CB_NODE_LOCAL, 190);

    constexpr Coord unrelated_source{15, 8};
    constexpr int unrelated_ingress = 190;
    mesh.jump(unrelated_source, sink, output_local, unrelated_ingress, 0, true);
    mesh.arc(sink, CB_NODE_DST, unrelated_ingress, CB_NODE_JOINT, 220);
    mesh.arc(sink, CB_NODE_JOINT, 220, CB_NODE_JOINT, 230);
    for (int joint = 240; joint < 1000; ++joint)
    {
        mesh.arc(sink, CB_NODE_JOINT, 230, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    const auto before = work(Engine::backward_join);
    const auto before_forward = work(Engine::moving_destination);
    require(tracePlacedMovingFixture(router, task), "earlier Takeoffs spent all of the later Takeoff's Landing work");
    const auto expanded = work(Engine::backward_join) - before;
    require(expanded <= 5 * full_search_states_per_hop,
            "the placed driver exceeded its shared Landing allowance");
    require(work(Engine::moving_destination) - before_forward <= fixed_trace_budget,
            "a direct corridor consumed the placed driver's short Forward probe");
    const auto &route = mesh.route(task);
    expectPath(route, expected);
    // Locate the typed relay belonging to the exact completed path.
    // Called by any_of() for each fragment in checkLaterTakeoff().
    require(std::ranges::any_of(route, [&](const Wire &fragment)
    {
        return fragment.from == first_anchor &&
               fragment.to_node_type == CB_NODE_LOCAL && fragment.to_node == relay_local;
    }), "the later Takeoff did not use the required LOCAL relay");
    require(task.from->coord == source && task.to->coord == sink,
            "the placed Forward probe changed the endpoints");
    mesh.audit();
}

// Check that remote Takeoffs cannot reserve work from the only branch to reach Landing.
// Called by case836() after the nearby Takeoff cases.
// Each lane needs its own physical JUMP and arrival arc in the mesh.
static void checkDistantTakeoffs()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(34, 16);
    constexpr Coord source{31, 6}, sink{12, 8}, approach{16, 10};
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, {26, 10}, {20, 10}, approach, {16, 9}, {15, 9}, {14, 9}, sink});
    const auto takeoff = expected[1].jump;
    mesh.tile(source).cb_type->local_src[output_local].nodes.clearBit(takeoff);
    mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_LOCAL, 196);
    mesh.arc(source, CB_NODE_LOCAL, 196, CB_NODE_SRC, takeoff);
    // Many first JUMPs end at unrelated LOCALs. Only the relay above
    // reaches Landing, three JUMPs from the mapped driver.
    for (int x = 27; x <= 30; ++x)
        for (int y = 0; y < 12; ++y)
            for (int lane = 0; lane < 14; ++lane)
            {
                const Coord dead{x, y};
                const auto exit = mesh.jump(source, dead, output_local, 80 + lane, lane, true);
                mesh.arc(dead, CB_NODE_DST, exit.dst, CB_NODE_LOCAL, 190);
            }

    mesh.finalize();
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    require(tracePlacedMovingFixture(router, task), "remote Takeoffs left too little work to finish Landing");
    require(task.from->coord == source && task.to->coord == sink,
            "the distant Forward probe changed the endpoints");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

// Check Landing work for competing nearby Takeoffs and a single distant approach.
// Called by runRoutingEngineRegression() for 8.36_moving_trunks_reserve_landing_for_later_takeoffs.
void case836()
{
    checkLaterTakeoff(false);
    checkLaterTakeoff(true);
    checkDistantTakeoffs();
}

} // namespace routing_engines
