#include "Mesh.h"
#include "on_return.h"
#include "RouteTaskObserver.h"

#include <utility>

namespace routing_engines
{
static void checkDedicatedInput(bool driven)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, old{8, 4}, first{3, 4}, connected{5, 4};
    constexpr Coord relay{3, 5}, control{5, 7};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &other = mesh.cell(control, "control", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}, {"I1", false}}, true);
    driver.outline.fixed = other.outline.fixed = true;
    mesh.packable(first);
    mesh.packable(connected);
    auto &net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &input = mesh.net(other, "O", sink, "I1", "control");
    auto trigger = mesh.task(net, driver, sink);
    auto sibling = mesh.task(input, other, sink, "I1");
    const auto nearer = mesh.line({source, first});
    const auto expected = mesh.line({source, connected});
    Route other_path{mesh.pin(control, output_local, true),
                     mesh.jump(control, connected, output_local, 65, 1, true)};
    mesh.ground(other_path, connected, 65, secondary_local);

    CBType::ResolvedLocal link{};
    link.delta = first - relay;
    link.target_node_type = CB_NODE_LOCAL;
    link.target_cb_type_id = mesh.tile(first).cb_type->type_id;
    link.target_nodes.setBit(74);
    mesh.tile(relay).cb_type->local_by_local[74].push_back(link);
    mesh.arc(first, CB_NODE_LOCAL, 74, CB_NODE_LOCAL, 78);
    mesh.arc(first, CB_NODE_LOCAL, 78, CB_NODE_LOCAL, secondary_local);
    if (driven)
    {
        mesh.jump(control, relay, output_local, 66, 2, true);
        mesh.arc(relay, CB_NODE_DST, 66, CB_NODE_LOCAL, 74);
    }
    mesh.finalize();
    auto &router = mesh.router;
    router.moving_stage = true;
    bool attempted_first = false;
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        if (entering && task.to == &sink && task.to_port == "I1" && sink.coord == first)
            attempted_first = true;
    };
    // Detect a premature placement even if a later retry succeeds.
    // Called by TaskCongestionDiagnostic for each recursive connection.
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(attempted_first == driven, "Moving must try the nearer I1 only when its link has a source");
    require(complete, reason);
    require(sink.coord == (driven ? first : connected) && router.routeTaskIsComplete(trigger) &&
                router.routeTaskIsComplete(sibling), "Moving failed to connect both inputs at the correct site");
    expectPath(mesh.route(trigger), driven ? nearer : expected);
    if (!driven)
        expectPath(mesh.route(sibling), other_path);
    mesh.audit();
}
// Test whether Moving follows an incoming LOCAL to the actual source of I1.
// Called by case8118() with and without a JUMP feeding the remote end of the link.

void case8118()
{
    checkDedicatedInput(false);
    checkDedicatedInput(true);
}
// Distinguish a floating link from a driven link before committing the sink site.
// Called by runRoutingEngineRegression() for 8.118.
}
