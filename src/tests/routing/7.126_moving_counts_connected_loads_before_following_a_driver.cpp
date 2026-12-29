#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteFork.h"

namespace routing_engines
{
void case7126()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(46, 10);
    constexpr Coord origin{34, 4}, upstream{1, 4}, second{41, 6}, old{41, 4}, near{40, 4};
    constexpr Coord fork{42, 4}, load{43, 4}, branch{42, 5};
    constexpr int third_local = 22;
    auto &driver = mesh.cell(origin, "trigger_driver", {{"O", true}}, true);
    auto &first = mesh.cell(upstream, "upstream", {{"I0", false}, {"I1", false}, {"I2", false}, {"O", true}}, true);
    auto &other = mesh.cell(second, "second", {{"O", true}}, true);
    auto &sink = mesh.cell(old, "sink", {{"I0", false}, {"I1", false}, {"I2", false}, {"O", true}}, true);
    auto &receiver = mesh.cell(load, "receiver", {{"I0", false}}, true);
    auto &child = mesh.cell(branch, "child", {{"I0", false}}, true);
    driver.outline.fixed = other.outline.fixed = first.outline.fixed = true;
    receiver.outline.fixed = child.outline.fixed = true;
    for (auto at : {upstream, old, near})
        mesh.tile(at).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_local);

    // Three routes feed the upstream driver. Four routes already touch the sink.
    std::vector<Task> upstream_inputs;
    for (int i = 0; i < 3; ++i)
    {
        const Coord site{0, i + 3};
        const auto name = "in" + std::to_string(i);
        const auto port = "I" + std::to_string(i);
        auto &source = mesh.cell(site, name, {{"O", true}}, true);
        auto task = mesh.task(mesh.net(source, "O", first, port, name), source, first, port);
        Route path{mesh.pin(site, output_local, true), mesh.jump(site, upstream, output_local, 51 + i, i, true)};
        mesh.ground(path, upstream, 51 + i, input_local + i);
        mesh.store(task, path);
        upstream_inputs.push_back(task);
    }
    auto trigger = mesh.task(mesh.net(driver, "O", sink, "I0", "trigger"), driver, sink);
    auto input = mesh.task(mesh.net(first, "O", sink, "I1", "input"), first, sink, "I1");
    auto sibling = mesh.task(mesh.net(other, "O", sink, "I2", "sibling"), other, sink, "I2");
    auto output = mesh.task(mesh.net(sink, "O", receiver, "I0", "output"), sink, receiver);
    auto fanout = mesh.task(mesh.net(sink, "O", child, "I0", "output"), sink, child);

    mesh.packable(near);
    auto direct = mesh.line({origin, near});
    mesh.store(input, mesh.line({upstream, {7, 4}, {13, 4}, {19, 4}, {25, 4}, {31, 4}, {37, 4}, old},
                                output_local, secondary_local, 1));
    mesh.jump({37, 4}, near, anchor_node, 41, 1);
    mesh.arc(near, CB_NODE_DST, 41, CB_NODE_LOCAL, secondary_local);
    Route side{mesh.pin(second, output_local, true), mesh.jump(second, old, output_local, 42, 2, true)};
    mesh.ground(side, old, 42, third_local);
    mesh.store(sibling, side);
    mesh.jump(second, near, output_local, 42, 2, true);
    mesh.arc(near, CB_NODE_DST, 42, CB_NODE_LOCAL, third_local);

    // Only one branch owns the common arrival at the fork.
    const auto trunk = mesh.line({old, fork, load});
    mesh.store(output, trunk);
    Route leaf{mesh.jump(fork, branch, anchor_node)};
    leaf.front().pos = ROUTE_POS_FORK;
    leaf.front().owns_dst = false;
    mesh.ground(leaf, branch, anchor_node);
    require(pnr::commitPreparedRoute(leaf), "cannot lease second branch");
    fillTilePinEndpoint(leaf.back(), child, "I0", TILE_PIN_INPUT);
    leaf.insert(leaf.begin(), forkAfter(trunk[1]));
    child.wires.push_back(leaf);
    const auto id = attachNetRoute(*fanout.net, child, 0, &sink, &child, "O", "I0", fanout.net_name);
    registerNetRouteTiles(*fanout.net, child.wires.front(), id);
    mesh.jump(near, fork, output_local, anchor_node, 0, true);

    // The west corridor has fifteen legal packings with exits that cannot reach the fork.
    mesh.jump(origin, {28, 4}, output_local, 40, 0, true);
    mesh.jump({28, 4}, {22, 4}, 40, 40);
    Coord previous{22, 4};
    for (int x = 16; x >= 2; --x)
    {
        const Coord site{x, 4};
        mesh.packable(site);
        mesh.tile(site).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_local);
        mesh.jump(previous, site, 40, 40);
        mesh.arc(site, CB_NODE_DST, 40, CB_NODE_LOCAL, input_local);
        mesh.jump({x, 5}, site, output_local, 41, 1, true);
        mesh.arc(site, CB_NODE_DST, 41, CB_NODE_LOCAL, secondary_local);
        mesh.jump({x, 6}, site, output_local, 42, 2, true);
        mesh.arc(site, CB_NODE_DST, 42, CB_NODE_LOCAL, third_local);
        mesh.jump(site, {x, 3}, output_local, 43, 3, true);
        previous = site;
    }
    mesh.finalize();
    mesh.audit();
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected, reason);
    require(sink.coord == near && router.routeTaskIsComplete(trigger), "missed the direct site beside the fork");
    expectPath(mesh.route(trigger), direct);
    require(router.routeTaskIsComplete(input) && router.routeTaskIsComplete(sibling), "lost an existing sink input");
    require(router.routeTaskIsComplete(output) && router.routeTaskIsComplete(fanout), "lost an output branch");
    for (const auto &task : upstream_inputs)
        require(router.routeTaskIsComplete(task), "lost an upstream input");
    mesh.audit();
}
// Preserve a shared output tree when the upstream driver has fewer routed connections than the sink.
// Called by runRoutingEngineRegression() for 7.126_moving_counts_connected_loads_before_following_a_driver.
} // namespace routing_engines
