#include "Mesh.h"

#include <array>

namespace routing_engines
{

// Restore the driver DST or open the earlier LOCAL when another driver owns that DST.
// Used by case62OpenLanding() for the free and occupied forms of the same cut.
static void checkOpenLanding(bool occupy_landing)
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, island{7, 3}, sink{8, 2}, relay{5, 1};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, island, sink});
    const auto binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);

    Route expected{original[0], original[1],
                   mesh.jump(cut, relay, landing_node, 47, 1),
                   mesh.jump(relay, island, 47, original[2].dst, 2)};
    expected.insert(expected.end(), original.begin() + 3, original.end());
    require(mesh.route(task)[1].landing_unrouted && !mesh.tile(cut).cb.dst_busy.nodes.testBit(landing_node),
            "the cut did not free its incoming physical landing");
    if (occupy_landing)
    {
        auto &from = mesh.cell({0, 1}, "neighbor_driver", {{"O", true}});
        auto &to = mesh.cell({2, 2}, "neighbor_sink", {{"I0", false}});
        auto &net = mesh.net(from, "O", to, "I0", "neighbor");
        const auto neighbor = mesh.task(net, from, to);
        const auto transit = mesh.line({{0, 1}, cut, {2, 2}}, output_local, input_local, 8);
        mesh.store(neighbor, transit);
        mesh.finalize();
        require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 192, 30),
                "Repair reused another driver's landing");
        const auto &route = mesh.route(task);
        const auto gap = std::ranges::find(route, Wire::WIRE_GAP, &Wire::type);
        require(gap != route.end() && gap->from_node_type == CB_NODE_LOCAL &&
                    gap->to_node_type == CB_NODE_SRC,
                "the failed Repair kept the blocked DST boundary");
        expectPath(mesh.route(neighbor), transit);
    }

    else
    {
        mesh.finalize();
        require(mesh.router.repairTaskGaps(task, binding, 192), "Repair skipped the free cut landing");
        expectPath(mesh.route(task), expected);
        require(mesh.tile(cut).cb.dst_busy.nodes.testBit(landing_node),
                "the new transit has no owned entry");
    }

    mesh.audit();
}

static void checkSmallFreeComponent(bool has_leased_exit, bool reaches_island,
                                    std::initializer_list<fpga::Coord> extra_arrivals = {},
                                    bool sibling_owns_opening = false)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, cut{1, 1}, finish{5, 3}, sink{6, 3}, relay{3, 2};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, cut, finish, sink});
    const auto binding = mesh.store(task, original);
    if (sibling_owns_opening)
    {
        auto &load = mesh.cell(cut, "sibling_sink", {{"I0", false}});
        auto &signal = mesh.net(*task.from, "O", load, "I0", "request");
        auto sibling = mesh.task(signal, *task.from, load);
        sibling.fanout = true;
        mesh.arc(cut, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
        mesh.finalize();
        mesh.router.fanout_stage = true;
        require(mesh.router.routeFanoutTask(sibling), "could not ground the sibling at the opening DST");
    }
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    const Coord first_landing = has_leased_exit ? Coord{2, 2} : Coord{2, 1};
    const auto first_jump = mesh.jump(cut, first_landing, landing_node, 47, 1);
    if (has_leased_exit)
    {
        const int background_exit = jumpIndexForDelta((first_landing.x ^ 1) - first_landing.x, 0, 15);
        mesh.arc(first_landing, CB_NODE_DST, 47, CB_NODE_SRC, background_exit);
    }
    mesh.jump({4, 3}, finish, 80);
    Route expected{original[0], original[1], first_jump};
    if (!has_leased_exit || reaches_island)
        expected.push_back(mesh.jump(first_landing, relay, 47, 48, 2));
    if (reaches_island)
    {
        Coord last = relay;
        int arrival = 48;
        for (Coord next : extra_arrivals)
        {
            expected.push_back(mesh.jump(last, next, arrival, arrival + 1, 3));
            last = next;
            ++arrival;
        }
        expected.push_back(mesh.jump(last, finish, arrival));
        expected.insert(expected.end(), original.begin() + 3, original.end());
    }
    mesh.finalize();

    auto index = mesh.router.backwardDockingIndex(finish, 10);
    pnr::Docking::prepareBackwardTrace(index);
    const RepairIncomingSources incoming = [&](Coord tile, CBNodeNameType kind, int node,
                                               const RepairIncomingSourceVisitor &visit)
    {
        pnr::visitBackwardPhysicalSources(index, tile, kind, node, visit);
    };
    const auto before = work(Engine::repair_full);
    const Route retained = mesh.route(task);
    const bool repaired = RouteRepair(*task.net, binding, {}, 192, 30, {}, {}, incoming)
        .run(&index.shared_cache->trace);
    require(repaired == reaches_island, "the component did not preserve the expected GAP reachability");
    if (!reaches_island)
        require(work(Engine::repair_full) - before <= 3,
                std::format("the closed component required {} nearby expansions",
                            work(Engine::repair_full) - before));
    if (repaired)
        expectPath(mesh.route(task), expected);
    else
        expectTrimmedGap(mesh.route(task), retained);
    mesh.audit();
}
// Check small free components before spending reverse GAP work at a retained arrival.
// Called by case62OpenLanding() for free or same-source entries, leased exits and island paths.
// Each additional Tile has its own physical jump and DST in the expected path.

static void checkMovingGapBridgeUsesSharedOpening()
{
    using namespace fpga;
    Mesh mesh{12, 9};
    const Coord source{3, 3}, cut{3, 4}, branch{1, 4}, relay{8, 4}, island{10, 4}, sink{10, 5};
    const auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, cut, island, sink});
    const auto binding = mesh.store(task, original);

    auto &load = mesh.cell(branch, "retained_sibling", {{"I0", false}});
    auto &signal = mesh.net(*task.from, "O", load, "I0", "request");
    auto sibling = mesh.task(signal, *task.from, load);
    sibling.fanout = true;
    constexpr int branch_dst = 41, relay_dst = 42;
    const auto shared = mesh.jump(cut, branch, landing_node, branch_dst, 1);
    Route sibling_route{original[0], original[1], shared};
    mesh.ground(sibling_route, branch, branch_dst);
    mesh.finalize();
    mesh.router.fanout_stage = true;
    require(mesh.router.routeFanoutTask(sibling), "could not route the sibling with the shared opening");
    expectPath(mesh.route(sibling), sibling_route);

    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    const auto escape = mesh.jump(branch, relay, branch_dst, relay_dst, 2);
    const auto last = mesh.jump(relay, island, relay_dst, landing_node, 2);
    mesh.arc(island, CB_NODE_DST, 49, CB_NODE_SRC, original[3].jump);

    const std::array<Coord, 5> distractors{{{4, 4}, {5, 4}, {5, 5}, {6, 5}, {6, 6}}};
    mesh.jump(cut, distractors.front(), landing_node, 56, 3);
    for (std::size_t layer = 1; layer < distractors.size(); ++layer)
        for (int arrival = 56; arrival < 64; ++arrival)
            for (int lane = 0; lane < 8; ++lane)
                mesh.jump(distractors[layer - 1], distractors[layer], arrival, 56 + lane, lane);
    mesh.finalize();

    const RepairIncomingSources incoming = [&](Coord tile, CBNodeNameType kind, int node,
                                               const RepairIncomingSourceVisitor &visit)
    {
        if (kind != CB_NODE_DST)
            return;
        for (const auto &wire : {last, escape, shared})
            if (wire.to == tile && wire.dst == node)
                visit(wire.from, CB_NODE_SRC, wire.jump);
    };
    // Report the fixture's incoming JUMPs along the only approach to the island.
    // Called by the reverse Repair search.
    // Each fixture arrival has a separate numeric departure.
    require(RouteRepair(*task.net, binding, {}, 128, 30, {}, {}, incoming).run(nullptr, true),
            "the bounded bridge missed the free path through a same-source opening");
    Route expected{original[0], original[1], shared, escape, last};
    expected.insert(expected.end(), original.begin() + 3, original.end());
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(sibling), sibling_route);
    mesh.audit();
}
// Reach a distant sink SRC by leaving the retained driver DST through an existing branch.
// Called by case62OpenLanding() to replay the Map Reduce Moving Fanouts failure.

static void checkOneHopDeadEnd()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, fork{2, 4}, cut{3, 4}, dead_end{4, 3};
    const Coord relay{2, 5}, finish{5, 4}, sink{6, 4};
    auto task = connection(mesh, source, sink);
    const Route original = mesh.line({source, fork, cut, finish, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[3].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    mesh.jump(cut, dead_end, landing_node, 47, 1);
    const auto blocked_exit = mesh.jump(dead_end, {5, 3}, 47, landing_node, 3);
    const auto transit = occupyJump(mesh, blocked_exit);

    Route expected{original[0], original[1], mesh.jump(fork, relay, landing_node, 48, 1),
                   mesh.jump(relay, finish, 48, landing_node, 2)};
    expected.insert(expected.end(), original.begin() + 4, original.end());
    mesh.finalize();

    require(RouteRepair(*task.net, binding, {}, 192, 30, {}, {}, {})
                .run(nullptr, /*use_moving_fanout_recovery=*/true),
            "Moving Fanouts kept a stalled driver boundary after reaching a dead end");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(transit.task), transit.original);
    mesh.audit();
}
// Recover through the previous driver DST when a foreign owner blocks the next Tile.
// Called by case62OpenLanding() for the one-hop dead end in Moving Fanouts.

void case62OpenLanding()
{
    checkOpenLanding(false);
    checkOpenLanding(true);
    checkSmallFreeComponent(true, false);
    checkSmallFreeComponent(true, true);
    checkSmallFreeComponent(false, false);
    checkSmallFreeComponent(false, true);
    checkSmallFreeComponent(false, false, {}, true);
    checkSmallFreeComponent(false, true, {}, true);
    checkSmallFreeComponent(false, true, {{4, 2}, {4, 1}, {5, 1}, {5, 2}, {6, 2}, {6, 1}});
    checkMovingGapBridgeUsesSharedOpening();
    checkOneHopDeadEnd();
}
// Exercise a released landing with foreign ownership, free detours and a same-source opening.
// Called by runRoutingEngineRegression() for 6.2_repair_open_landing.

} // namespace routing_engines
