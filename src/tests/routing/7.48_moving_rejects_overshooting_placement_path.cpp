#include "Mesh.h"

namespace routing_engines
{

void case748()
{
    using namespace fpga;
    Mesh mesh(18, 10);
    const Coord source{3, 4}, old_sink{13, 4}, overshoot_sink{9, 4}, legal_sink{7, 6};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(overshoot_sink);
    mesh.packable(legal_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "moving_sink");
    auto task = mesh.task(net, driver, sink);
    mesh.line({source, {10, 4}, {16, 4}, overshoot_sink});
    const auto expected = mesh.line({source, {3, 5}, legal_sink});
    constexpr int alternate = 40;
    constexpr Coord impossible[]{{5, 4}, {5, 3}, {6, 3}, {7, 3}, {8, 3}, {9, 3},
                                 {10, 3}, {11, 3}, {12, 3}, {13, 3}, {14, 3}};
    mesh.jump({16, 4}, impossible[0], landing_node, alternate);
    for (size_t i = 1; i < std::size(impossible); ++i)
        for (int arrival : {alternate, alternate + 1})
        {
            mesh.jump(impossible[i - 1], impossible[i], arrival, alternate);
            mesh.jump(impossible[i - 1], impossible[i], arrival, alternate + 1, 1);
        }
    for (int arrival : {alternate, alternate + 1})
        mesh.arc(impossible[std::size(impossible) - 1], CB_NODE_DST, arrival, CB_NODE_LOCAL, 180);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(complete, reason);
    require(router.routeTaskIsComplete(task) && driver.coord == source && sink.coord == legal_sink,
            "the placement scan selected a path its fixed sink search could not follow");
    require(work(Engine::moving_destination) - before <= 32,
            "the placement scan explored a prefix that excluded every destination");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Match the placed route's overshoot limits and reject impossible prefixes before visiting their descendants.
// Called by runRoutingEngineRegression() for 7.48_moving_rejects_overshooting_placement_path.
// Each detour lane needs an explicit edge on its own Tile to create independent search choices.

} // namespace routing_engines
