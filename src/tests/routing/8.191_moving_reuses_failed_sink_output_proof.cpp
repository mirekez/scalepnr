#include "Mesh.h"
#include "RouteFork.h"
#include "MovingLimits.h"
#include "on_return.h"

#include <algorithm>
#include <utility>

namespace routing_engines
{
static void checkSinkOutputRestart(bool one_trial, bool via_driver = false, bool crossing = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 10);
    constexpr Coord source{1, 3}, rejected{3, 3}, selected{5, 5}, old{8, 3};
    constexpr Coord fork{8, 5}, left{7, 6}, right{9, 6}, input{9, 2}, alternate{5, 7};
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &upstream = mesh.cell(input, "upstream", {{"O", true}}, true);
    auto &a = mesh.cell(left, "first", {{"I0", false}});
    auto &b = mesh.cell(right, "second", {{"I0", false}});
    driver.outline.fixed = a.outline.fixed = b.outline.fixed = true;
    mesh.packable(rejected);
    mesh.packable(selected);
    mesh.packable(alternate);

    auto trigger = mesh.task(mesh.net(driver, "O", sink, "I0", "trigger"), driver, sink);
    auto feed = mesh.task(mesh.net(upstream, "O", sink, "I1", "feed"), upstream, sink, "I1");
    auto &net = mesh.net(sink, "O", a, "I0", "shared");
    mesh.net(sink, "O", b, "I0", "shared");
    const auto first = mesh.task(net, sink, a);
    const auto second = mesh.task(net, sink, b);

    const auto old_feed = mesh.line({input, old}, output_local, secondary_local);
    mesh.line({source, rejected});
    const auto expected = mesh.line({source, rejected, selected});
    mesh.jump(rejected, {4, 3}, output_local, 44, 0, true);
    for (Coord site : {rejected, selected})
    {
        mesh.jump(alternate, site, output_local, 45, 0, true);
        mesh.arc(site, CB_NODE_DST, 45, CB_NODE_LOCAL, secondary_local);
    }
    const auto original = mesh.line({old, fork, left});
    mesh.jump(selected, fork, output_local, anchor_node, 0, true);
    Route tail{mesh.jump(fork, right, anchor_node)};
    tail.back().pos = ROUTE_POS_FORK;
    tail.back().owns_dst = false;
    mesh.ground(tail, right, anchor_node);
    constexpr Coord upstream_start{3, 1}, downstream{3, 7};
    auto &other = mesh.cell(upstream_start, "transit_driver", {{"O", true}});
    auto &load = mesh.cell(downstream, "transit_load", {{"I0", false}});
    auto transit = mesh.task(mesh.net(other, "O", load, "I0", "transit"), other, load);
    Route path{mesh.pin(upstream_start, output_local, true),
               mesh.jump(upstream_start, rejected, output_local, 12, 0, true),
               mesh.jump(rejected, downstream, 12)};
    mesh.ground(path, downstream, anchor_node);
    mesh.arc(rejected, CB_NODE_DST, 12, CB_NODE_LOCAL, secondary_local);
    Route occupied;
    if (crossing)
    {
        occupied = {mesh.pin(upstream_start, output_local, true),
                    mesh.jump(upstream_start, selected, output_local, 45, 0, true),
                    mesh.jump(selected, rejected, 45, 12),
                    mesh.jump(rejected, downstream, 12)};
        mesh.ground(occupied, downstream, anchor_node);
    }
    mesh.finalize();
    if (one_trial)
        mesh.store(transit, crossing ? occupied : path);

    mesh.store(feed, old_feed);
    mesh.store(first, original);
    require(pnr::commitPreparedRoute(tail), "cannot commit private branch");
    fillTilePinEndpoint(tail.back(), b, "I0", TILE_PIN_INPUT);
    tail.insert(tail.begin(), routeFork(fork, CB_NODE_DST, anchor_node));
    b.wires.push_back(tail);
    const size_t id = attachNetRoute(net, b, 0, &sink, &b, "O", "I0", second.net_name);
    registerNetRouteTiles(net, b.wires[0], id);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = router.route_preemption_enabled = one_trial;
    auto &limit = pnr::route_detail::moving_depth_limit;
    const auto previous = limit;
    if (one_trial)
        limit = 1;
    const on_return restore([&] { limit = previous; });
    // Restore the production trial allowance when the fixture exits.
    // Called on return from checkSinkOutputRestart().
    std::string reason;
    const bool connected = via_driver
        ? router.routeWithDriverMoving(trigger, nullptr, &reason)
        : router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected, reason);
    require(sink.coord == selected && upstream.coord == alternate,
            "the alternate sink placement must allow its input driver to move");

    const auto count_rejects = [&](std::string_view detail)
    {
        return std::ranges::count_if(router.failure_decisions, [&](const auto &decision)
        {
            return decision.contains("MOVING_DESTINATION_REJECT") && decision.contains(detail);
        });
    };
    // Distinguish a first output rejection from a repeated check in the child pass.
    // Called by checkSinkOutputRestart() after the recursive sink move completes.
    // The decision history stores independent event strings.
    require(count_rejects("new sink position could not reach an existing output branch") == 1 &&
            count_rejects("existing output branch already failed at this sink placement") == !one_trial,
            "only a mixed first pass should retry the rejected site and reuse its output proof");
    require(router.routeTaskIsComplete(first) && router.routeTaskIsComplete(second) &&
            router.routeTaskIsComplete(feed) && router.routeTaskIsComplete(trigger),
            "the accepted sink must retain both branches and finish both inputs");
    expectPath(mesh.route(trigger), expected);
    require(!mesh.tile(rejected).isPinNodeLeased(input_local), "the rejected input stayed leased");
    // The selected site can use DST 45 only after rerouting the transit net directly to (3,3).
    if (one_trial)
        expectPath(mesh.route(transit), path);
    for (const auto &[cell, positions] : router.move_tried_placements)
        require(positions.empty(), "the sink restart leaked a tried slot to its caller");
    mesh.audit();
}
// Check output rejection during a sink restart and during the two passes of a fixed driver.
// Called by case8191().

void case8191()
{
    checkSinkOutputRestart(false);
    checkSinkOutputRestart(true);
    checkSinkOutputRestart(true, true);
    checkSinkOutputRestart(true, false, true);
    checkSinkOutputRestart(true, true, true);
}
// Check that a failed output never consumes every trial on both passes.
// Called by runRoutingEngineRegression() for 8.191_moving_reuses_failed_sink_output_proof.
}
