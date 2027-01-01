#include "Mesh.h"
#include "Net.h"
#include "RouteTileVisit.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

// Check that lease rollback preserves the net and count of the active recursive call.
// Called by case22TileVisits() before the forward route and Fanout checks.
static void checkNestedVisitRestoration()
{
    using pnr::RouteTileVisit;
    fpga::Tile tile{};
    rtl::Net parent{}, child{};
    auto &cb = tile.cb;
    cb.src_busy.nodes.setBit(9);
    const auto initial = cb;
    {
        RouteTileVisit::Attempt outer(&parent);
        RouteTileVisit first(&tile), second(&tile), third(&tile);
        require(third.accepted && !RouteTileVisit::available(&tile),
                "the parent must reach its Tile visit limit");
        const auto saved = cb;
        {
            RouteTileVisit::Attempt inner(&child);
            RouteTileVisit nested(&tile);
            cb.src_busy.nodes.clearBit(9);
            cb.joint_dst_deadend.nodes.setBit(11);
            cb.restoreLeases(saved);
            require(nested.accepted && RouteTileVisit::visits(tile) == 1,
                    "restoring parent leases changed the child's active visit");
            require(cb.src_busy.nodes.testBit(9) && cb.joint_dst_deadend.nodes.testBit(11),
                    "restoring parent leases lost occupancy or a learned deadend");
        }
        require(RouteTileVisit::visits(tile) == 3, "the child lost its parent's visits");
        cb.restoreLeases(initial);
        RouteTileVisit fourth(&tile);
        require(!fourth.accepted, "restoring older leases allowed a fourth parent visit");
    }
    require(cb.route_visits == 0, "the parent left an active visit after returning");
}

// Use the donor's earlier hub visit when choosing the suffix of the new Fanout.
// Called by case22TileVisits() after tracing a complete route from its driver.
static void checkFanoutCountsRetainedVisits()
{
    using namespace fpga;
    Mesh mesh;
    const Coord hub{1, 1}, anchor{2, 2}, loop_relay{3, 3};
    const Coord exit{4, 1}, approach{8, 5}, sink{9, 8};
    constexpr int second_arrival = 33, third_arrival = 34, fourth_arrival = 35;
    auto task = connection(mesh, hub, sink);
    auto &load = mesh.cell({1, 2}, "trunk_sink", {{"I0", false}});
    auto &net = mesh.net(*task.from, "O", load, "I0", "request");
    auto trunk = mesh.task(net, *task.from, load);
    const auto donor = mesh.line({hub, anchor, {1, 2}});

    Route expected{donor[0], donor[1], mesh.jump(anchor, hub, anchor_node, second_arrival),
                   mesh.jump(hub, {2, 1}, second_arrival),
                   mesh.jump({2, 1}, hub, anchor_node, third_arrival),
                   mesh.jump(hub, exit, third_arrival),
                   mesh.jump(exit, approach, anchor_node),
                   mesh.jump(approach, sink, anchor_node)};
    mesh.jump(hub, loop_relay, third_arrival);
    mesh.jump(loop_relay, hub, anchor_node, fourth_arrival);
    mesh.jump(hub, approach, fourth_arrival, fourth_arrival);
    mesh.jump(approach, sink, fourth_arrival);
    Route unused_terminal;
    mesh.ground(unused_terminal, sink, fourth_arrival);
    mesh.ground(expected, sink, anchor_node);
    mesh.finalize();
    mesh.store(trunk, donor);

    mesh.router.complete_routes_only = true;
    mesh.router.fanout_stage = task.fanout = true;
    require(mesh.router.routeFanoutTask(task), "Fanout lost the legal third visit to the hub");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(trunk), donor);
    require(mesh.tile(hub).cb.route_visits == 0, "Fanout leaked the retained hub visit");
    mesh.audit();
}

// Check the visit limit across nested nets, a forward route and a Fanout from a retained DST.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_tile_visits.
void case22TileVisits()
{
    using namespace fpga;
    checkNestedVisitRestoration();
    Mesh mesh;
    const Coord hub{1, 1}, first_relay{2, 2}, loop_relay{3, 3};
    const Coord exit{4, 1}, approach{8, 5}, sink{9, 8};
    constexpr int second_arrival = 33, third_arrival = 34;
    constexpr int fourth_arrival = 35;
    auto task = connection(mesh, hub, sink);

    Route expected{mesh.pin(hub, output_local, true),
                   mesh.jump(hub, first_relay, output_local, anchor_node, 0, true),
                   mesh.jump(first_relay, hub, anchor_node, second_arrival),
                   mesh.jump(hub, {2, 1}, second_arrival),
                   mesh.jump({2, 1}, hub, anchor_node, third_arrival)};
    mesh.jump(hub, loop_relay, third_arrival);
    mesh.jump(loop_relay, hub, anchor_node, fourth_arrival);
    mesh.jump(hub, approach, fourth_arrival, fourth_arrival);
    mesh.jump(approach, sink, fourth_arrival);

    expected.push_back(mesh.jump(hub, exit, third_arrival));
    expected.push_back(mesh.jump(exit, approach, anchor_node));
    expected.push_back(mesh.jump(approach, sink, anchor_node));
    Route terminal;
    mesh.ground(terminal, sink, anchor_node);
    expected.insert(expected.end(), terminal.begin(), terminal.end());
    mesh.finalize();

    pnr::RouteEndpoints docking;
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord != sink || dst != anchor_node)
            return false;
        input = terminal;
        return true;
    };

    pnr::TraceRouteForward trace;
    trace.docking = &docking;
    require(trace.visitForward(&mesh.tile(hub), CB_NODE_LOCAL, output_local, sink, 0),
            "trace lost the sibling continuation after refusing the fourth Tile entrance");
    require(trace.tile_visit_rejects == 1, "trace entered the hub a fourth time");
    expectPath(trace.fragments, expected);
    require(mesh.tile(hub).cb.route_visits == 0, "trace leaked the hub's visit count");

    mesh.router.complete_routes_only = true;
    require(mesh.router.routeNetTask(task), "routeNetTask lost the valid third entrance");
    expectPath(mesh.route(task), expected);
    mesh.audit();

    checkFanoutCountsRetainedVisits();
}

} // namespace routing_engines
