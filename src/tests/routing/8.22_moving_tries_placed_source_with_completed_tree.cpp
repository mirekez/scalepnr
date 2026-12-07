#include "Mesh.h"

namespace routing_engines
{

void case822()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, alternative{5, 4}, requested_sink{8, 4}, existing_sink{2, 6};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &request = mesh.cell(requested_sink, "requested_sink", {{"I0", false}});
    auto &existing = mesh.cell(existing_sink, "existing_sink", {{"I0", false}});
    auto &requested_signal = mesh.net(driver, "O", request, "I0", "requested_branch");
    auto &existing_signal = mesh.net(driver, "O", existing, "I0", "existing_branch");
    auto task = mesh.task(requested_signal, driver, request);
    auto existing_task = mesh.task(existing_signal, driver, existing);
    mesh.packable(alternative);

    const auto requested_route = mesh.line({source, alternative, requested_sink});
    const auto existing_route = mesh.line({source, existing_sink});
    mesh.arc(alternative, CB_NODE_LOCAL, output_local, CB_NODE_SRC, requested_route[2].jump);
    mesh.line({alternative, existing_sink});
    mesh.store(existing_task, existing_route);
    mesh.finalize();

    mesh.router.moving_stage = true;
    std::string reason;
    bool moved = false;
    const bool complete = mesh.router.routeWithDriverMoving(task, nullptr, &reason, nullptr, &moved);
    require(complete, reason);
    require(!moved && driver.coord == source,
            "Moving relocated a driver before checking the current Takeoff for its new branch");
    expectPath(mesh.route(task), requested_route);
    expectPath(mesh.route(existing_task), existing_route);
    mesh.audit();
}
// Route from the current placement before searching for a new place for a driver with a completed tree.
// Called by runRoutingEngineRegression() for 8.22_moving_tries_placed_source_with_completed_tree.

} // namespace routing_engines
