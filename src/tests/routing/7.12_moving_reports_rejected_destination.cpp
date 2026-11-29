#include "Mesh.h"
#include "RouteDump.h"

#include <fstream>
#include <iterator>
#include <stdexcept>

namespace routing_engines
{

// Preserve the last candidate rejection in the failure report from whole-task dispatch.
// Called by runRoutingEngineRegression() for 7.12_moving_reports_rejected_destination.
void case712()
{
    Mesh mesh;
    const Coord source{0, 3}, branch{2, 3}, trunk_sink{2, 6};
    const Coord old{9, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &stable = mesh.cell(trunk_sink, "stable_sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", stable, "I0", "request");
    const auto trunk = mesh.task(net, driver, stable);
    const auto trunk_path = mesh.line({source, branch, trunk_sink});
    mesh.store(trunk, trunk_path);
    auto &sink = mesh.cell(old, "moving_sink", {{"I1", false}}, true);
    mesh.net(driver, "O", sink, "I1", "request");
    auto task = mesh.task(net, driver, sink, "I1");
    task.fanout = true;
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.preserve_routes = true;
    bool failed = false;
    try
    {
        router.routeTaskOrFail(task, "Moving destinations", 80, true, true);
    }
    catch (const std::runtime_error &)
    {
        failed = router.route_stage_failed;
    }
    require(failed, "the occupied candidate did not fail whole-task routing");
    const auto artifacts = pnr::route_detail::failureArtifactDirectory();
    std::ifstream packing(artifacts / "routing_failure_packing.txt");
    const std::string packing_dump{std::istreambuf_iterator<char>(packing), {}};
    const std::string placement_rejection = "cannot place strict member 'moving_sink'";
    require(packing_dump.contains(placement_rejection),
            "the final branch did not exercise the expected packing rejection");
    std::ifstream report(artifacts / "routing_failure.txt");
    const std::string dump{std::istreambuf_iterator<char>(report), {}};
    const std::string decision = "MOVING_DESTINATION_REJECT net=\"" + task.net_name +
        "\" reason=\"no candidate";
    const auto begin = dump.find(decision);
    require(begin != std::string::npos &&
                dump.substr(begin, dump.find('\n', begin) - begin).contains(placement_rejection),
            "the failure report lost the destination candidate rejection");
    require(sink.coord == old, "a failed placement changed the sink Tile");
    expectPath(mesh.route(trunk), trunk_path);
    mesh.audit();
}

} // namespace routing_engines
