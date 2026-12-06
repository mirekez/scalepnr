#include "Mesh.h"
#include "RouteSearchBudget.h"

#include <chrono>
#include <thread>

namespace routing_engines
{

// Reconnect the cut DST to the retained terminal through a free or foreign-owned bridge.
// Called by case54RetainedTerminal() for both ownership controls.
// Each distractor lane has its own physical SRC mapping and landing DST.
static void checkRetainedTerminal(bool blocked)
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, sink{8, 4};
    const fpga::Coord first{0, 6}, relay{4, 6};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);

    const std::array<fpga::Coord, 9> corridor{{{2, 4}, {3, 4}, {4, 4}, {5, 4}, {6, 4},
                                               {7, 4}, {8, 4}, {9, 4}, {9, 3}}};
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(cut, corridor.front(), landing_node, 64 + lane, lane);
        for (size_t i = 1; i < corridor.size(); ++i)
            mesh.jump(corridor[i - 1], corridor[i], 64 + lane, 64 + lane, lane);
    }

    Route wanted{original[0], original[1], mesh.jump(cut, first, landing_node, 37),
                 mesh.jump(first, relay, 37, 38, 1, false, 12),
                 mesh.jump(relay, sink, 38, landing_node, 2)};
    wanted.insert(wanted.end(), original.end() - 2, original.end());
    std::optional<Transit> transit;
    if (blocked)
        transit = occupyJump(mesh, wanted[3]);
    mesh.finalize();
    const auto expanded = work(Engine::repair_fast);
    const Route cut_route = mesh.route(task);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 192, 30) == !blocked,
            "Repair did not respect the free and occupied terminal approaches");
    if (transit)
    {
        require(fpga::hasRouteGaps(mesh.route(task)), "occupied terminal approach removed the GAP");
        expectTrimmedGap(mesh.route(task), cut_route);
        expectPath(mesh.route(transit->task), transit->original);
    }
    else
    {
        require(work(Engine::repair_fast) > expanded, "the far GAP did not use angle-guided Repair");
        expectPath(mesh.route(task), wanted);
    }

    mesh.audit();
}

static void checkDetourWithinRepairWindow(bool long_detour)
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{6, 5}, relay{6, 4}, short_detour{1, 4}, sink{9, 4};
    constexpr int return_dst = 39;
    constexpr int relay_local = 41;
    auto task = connection(mesh, driver, sink);
    const Route original = mesh.line({driver, relay, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, relay, original[2].jump);
    mesh.tile(relay).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);

    const Wire outward = mesh.jump(relay, short_detour, landing_node, landing_node, 1);
    mesh.tile(relay).cb_type->dst_src[landing_node].nodes.clearBit(outward.jump);
    mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay_local);
    mesh.arc(relay, CB_NODE_LOCAL, relay_local, CB_NODE_SRC, outward.jump);
    const Wire back = mesh.jump(short_detour, relay, landing_node, return_dst, 2);
    const Wire last = mesh.jump(relay, sink, return_dst, landing_node, 3);
    if (long_detour)
    {
        constexpr int other_ingress = 40;
        mesh.jump(relay, {0, 5}, landing_node, landing_node, 2);
        mesh.jump({0, 5}, {1, 6}, landing_node);
        mesh.jump({1, 6}, {2, 6}, landing_node);
        mesh.jump({2, 6}, {4, 5}, landing_node);
        mesh.jump({4, 5}, sink, landing_node, other_ingress, 1);
        Route terminal;
        mesh.ground(terminal, sink, other_ingress);
    }
    mesh.finalize();

    const bool repaired = long_detour
        ? mesh.router.repairTaskGaps(task, binding)
        : fpga::repairNetRouteGaps(*task.net, binding);
    require(repaired, "GAP Repair missed the LOCAL relay within the endpoint window");
    Route wanted{original[0], original[1], outward, back, last};
    wanted.insert(wanted.end(), original.end() - 2, original.end());
    expectPath(mesh.route(task), wanted);
    mesh.audit();
}
// Repair through a LOCAL relay eight Tiles from the sink, even when a competing direct exit reaches nine Tiles.
// Called by case54RetainedTerminal() with and without the competing detour.

// Repair a cut whose retained prefix already used all three visits to the sink Tile.
// Called by case54RetainedTerminal() for the Moving Fanouts recovery path.
static void checkSaturatedSinkVisit()
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{1, 4}, sink{2, 4}, relay{3, 4}, detour{2, 3}, cut{3, 3};
    const Coord third_relay{3, 5};
    constexpr int old_dst = 45, second_dst = 46, replacement_dst = 47, third_dst = 48;
    auto task = connection(mesh, driver, sink);
    const Wire takeoff = mesh.jump(driver, sink, output_local, landing_node, 1, true);
    const Wire leave = mesh.jump(sink, relay, landing_node);
    const Wire second_visit = mesh.jump(relay, sink, landing_node, second_dst, 1);
    const Wire leave_again = mesh.jump(sink, third_relay, second_dst);
    const Wire third_visit = mesh.jump(third_relay, sink, landing_node, third_dst, 1);
    const Wire last_jump = mesh.jump(cut, sink, landing_node, old_dst, 1);
    Route original{mesh.pin(driver, output_local, true), takeoff, leave, second_visit, leave_again, third_visit,
                   mesh.jump(sink, detour, third_dst), mesh.jump(detour, cut, landing_node), last_jump};
    mesh.ground(original, sink, old_dst);
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, last_jump.jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(last_jump.jump);

    Route wanted{original.front(), takeoff, leave, second_visit, leave_again,
                 mesh.jump(third_relay, sink, landing_node, replacement_dst, 2)};
    mesh.ground(wanted, sink, replacement_dst);
    mesh.finalize();

    require(RouteRepair(*task.net, binding, {}, DEFAULT_ROUTE_REPAIR_STATES, 30, {}, {}, {})
                .run(nullptr, /*use_moving_fanout_recovery=*/true),
            "Moving Fanouts did not reopen a visit to the retained sink Tile");
    expectPath(mesh.route(task), wanted);
    mesh.audit();
}
// Reopen the last retained entrance to leave capacity for the sink pin.
// Called by case54RetainedTerminal().

static void checkSharedLandingWithLongGrounding()
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{2, 4}, cut{4, 4}, relay{1, 5}, second_relay{1, 6}, sink{8, 4};
    constexpr int shared_dst = 41;
    constexpr std::array joints{50, 51, 52, 53};
    auto task = connection(mesh, driver, sink);
    auto &sibling_sink = mesh.cell(sink, "sibling", {{"I0", false}}, false, "LUT6", 7);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I0", 7}].setBit(secondary_local);
    mesh.net(*task.from, "O", sibling_sink, "I0", "request");
    auto sibling = mesh.task(*task.net, *task.from, sibling_sink);

    const Route original = mesh.line({driver, cut, sink});
    const auto into_relay = mesh.jump(cut, relay, landing_node, landing_node, 1);
    const auto follow_sibling = mesh.jump(relay, second_relay, landing_node);
    const auto into_sink = mesh.jump(second_relay, sink, landing_node, shared_dst, 1);
    Route donor{original[0], original[1], into_relay, follow_sibling, into_sink};
    donor[0].shared = donor[1].shared = true;
    donor[2].pos = pnr::route_detail::ROUTE_POS_FORK;
    donor[2].owns_dst = false;
    mesh.ground(donor, sink, shared_dst, secondary_local);
    mesh.arc(sink, CB_NODE_DST, shared_dst, CB_NODE_JOINT, joints[0]);
    mesh.arc(sink, CB_NODE_JOINT, joints[0], CB_NODE_JOINT, joints[1]);
    mesh.arc(sink, CB_NODE_JOINT, joints[1], CB_NODE_JOINT, joints[2]);
    mesh.arc(sink, CB_NODE_JOINT, joints[2], CB_NODE_JOINT, joints[3]);
    mesh.arc(sink, CB_NODE_JOINT, joints[3], CB_NODE_LOCAL, input_local);
    mesh.jump(relay, {3, 5}, landing_node);
    for (int x = 3; x < 9; ++x)
        mesh.jump({x, 5}, {x + 1, 5}, landing_node);

    const size_t binding = mesh.store(task, original);
    Route donor_tail(donor.begin() + 2, donor.end());
    pnr::route_detail::fillTilePinEndpoint(donor_tail.back(), sibling_sink,
                                          sibling.to_port, TILE_PIN_INPUT);
    require(pnr::commitPreparedRoute(donor_tail), "could not connect the sibling branch");
    const size_t donor_offset = sibling_sink.wires.size();
    auto &donor_route = sibling_sink.wires.emplace_back(donor.begin(), donor.begin() + 2);
    donor_route.insert(donor_route.end(), donor_tail.begin(), donor_tail.end());
    const size_t donor_binding = attachNetRoute(*sibling.net, sibling_sink, donor_offset,
                                                sibling.from, sibling.to, sibling.from_port,
                                                sibling.to_port, sibling.net_name);
    registerNetRouteTiles(*sibling.net, donor_route, donor_binding);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    mesh.finalize();

    require(RouteRepair(*task.net, binding, {}, 8, 30, {}, {}, {})
                .run(nullptr, /*use_moving_fanout_recovery=*/true),
            "GAP Repair missed the four-JOINT Grounding from a shared landing");
    const Route wanted{original[0], original[1], into_relay, follow_sibling, into_sink,
                       original.back()};
    expectPath(mesh.route(task), wanted);
    expectPath(mesh.route(sibling), donor);
    const auto &repaired = mesh.route(task);
    require(repaired.size() >= 6, "the repaired route omitted its terminal fragments");
    const auto grounding = repaired.end() - 6;
    require(grounding->type == Wire::WIRE_ROUTE_EDGE &&
            grounding->from_node_type == CB_NODE_DST && grounding->from_node == shared_dst,
            "Grounding began at a different DST");
    for (size_t i = 0; i < joints.size(); ++i)
        require(grounding[i].type == Wire::WIRE_ROUTE_EDGE &&
                grounding[i].to_node_type == CB_NODE_JOINT && grounding[i].to_node == joints[i],
                "the repaired route lost a Grounding JOINT");
    require(grounding[4].to_node_type == CB_NODE_LOCAL && grounding[4].to_node == input_local,
            "the repaired Grounding did not reach the retained input LOCAL");
    mesh.audit();
    require(discardNetBranch(*sibling.net, donor_binding), "could not release the donor branch");
    expectPath(mesh.route(task), wanted);
    mesh.audit();
}
// Repair a retained input through four free JOINTs from a same-source route's landing.
// Called by case54RetainedTerminal().

static void checkTimedOutGapDoesNotReopenBoundary(bool expire)
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{1, 4}, fork{2, 4}, cut{3, 4}, sink{7, 4};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, fork, cut, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[3].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    mesh.jump(cut, {3, 5}, landing_node);
    Route bypass{original[0], original[1], mesh.jump(fork, {5, 4}, landing_node),
                 mesh.jump({5, 4}, sink, landing_node)};
    bypass.insert(bypass.end(), original.end() - 2, original.end());
    mesh.finalize();

    const auto expanded_before = work(Engine::repair_full);
    bool delayed = false;
    const auto cancel = [&]
    {
        if (expire && !delayed && work(Engine::repair_full) > expanded_before)
        {
            delayed = true;
            using Clock = std::chrono::steady_clock;
            const auto after_deadline = Clock::now() + std::chrono::milliseconds(1100);
            while (Clock::now() < after_deadline)
                std::this_thread::yield();
        }
        return false;
    };
    // Delay the first forward expansion so the search root's timer expires.
    // Called by RouteRepair and its search engines.
    // Poll the clock while yielding the CPU to exercise an elapsed-time deadline.
    bool repaired = false, threw_timeout = false;
    try
    {
        repaired = RouteRepair(*task.net, binding, cancel, DEFAULT_ROUTE_REPAIR_STATES,
                               30, {}, {}, {}).run(nullptr, true);
    }
    catch (const pnr::RouteSearchTimeout &)
    {
        threw_timeout = true;
    }
    require(delayed == expire && threw_timeout == expire && repaired != expire,
            "GAP Repair failed to throw at the deadline or could not reopen a free boundary");
    if (expire)
    {
        require(hasRouteGaps(mesh.route(task)), "timed-out Repair consumed the retained GAP");
        require(!mesh.tile(fork).cb.src_busy.nodes.testBit(bypass[2].jump),
                "timed-out Repair leased the bypass from an earlier boundary");
    }
    else
        expectPath(mesh.route(task), bypass);
    mesh.audit();
}
// Check that only a completed search can reopen an earlier GAP boundary.
// Called by case54RetainedTerminal() for a completed search and an expired root.

void case54RetainedTerminal()
{
    checkRetainedTerminal(false);
    checkRetainedTerminal(true);
    checkDetourWithinRepairWindow(false);
    checkDetourWithinRepairWindow(true);
    checkSaturatedSinkVisit();
    checkSharedLandingWithLongGrounding();
    checkTimedOutGapDoesNotReopenBoundary(false);
    checkTimedOutGapDoesNotReopenBoundary(true);
}
// Exercise free, occupied and shared exact GAP approaches to retained Grounding.
// Called by runRoutingEngineRegression() for 5.4_repair_retained_terminal.

} // namespace routing_engines
