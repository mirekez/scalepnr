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
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    const bool complete = router.moveUnfinishedCell(task, nullptr, &task, &reason);
    require(complete, reason);
    require(router.routeTaskIsComplete(task) && driver.coord == source && sink.coord == legal_sink,
            "the placement scan selected a path its fixed sink search could not follow");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep the placement scan and placed route proof consistent about physical overshoot.
// Called by runRoutingEngineRegression() for 7.48_moving_rejects_overshooting_placement_path.

} // namespace routing_engines
