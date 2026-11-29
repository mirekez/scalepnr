#include "Mesh.h"
#include "RouteDesign.h"

namespace routing_engines
{
namespace
{

// Finish a placed Fanout from a nearby branch or from its older branch by a detour.
// Called by case711() with and without Grounding at the nearby branch.
void checkNearbyBranch(bool near_branch_can_ground)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 1}, far_branch{2, 1}, near_branch{8, 5}, stable_sink{9, 7};
    const Coord first_relay{3, 4}, second_relay{6, 7};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &stable = mesh.cell(stable_sink, "stable", {{"I0", false}});
    auto &sink = mesh.cell(near_branch, "sink", {{"I0", false}});
    driver.outline.fixed = stable.outline.fixed = sink.outline.fixed = true;
    auto &net = mesh.net(driver, "O", stable, "I0", "fanout");
    mesh.net(driver, "O", sink, "I0", "fanout");
    const auto original = mesh.task(net, driver, stable);
    auto pending = mesh.task(net, driver, sink);
    pending.fanout = true;

    const auto trunk = mesh.line({source, far_branch, near_branch, stable_sink});
    Route detour{trunk[0], trunk[1], mesh.jump(far_branch, first_relay, landing_node),
                 mesh.jump(first_relay, second_relay, landing_node),
                 mesh.jump(second_relay, near_branch, landing_node, 35)};
    mesh.ground(detour, near_branch, 35);
    if (near_branch_can_ground)
        mesh.arc(near_branch, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(original, trunk);

    mesh.router.moving_stage = true;
    require(pnr::route_detail::traceMovingConnection(mesh.router, pending),
            "Moving could not finish the Fanout from an existing branch");
    const Route short_path{trunk[0], trunk[1], trunk[2],
                           mesh.pin(near_branch, input_local, false)};
    expectPath(mesh.route(pending), near_branch_can_ground ? short_path : detour);
    expectPath(mesh.route(original), trunk);
    mesh.audit();
}

} // namespace

// Prefer immediate Grounding from the retained tree before taking a free detour.
// Called by runRoutingEngineRegression() for 7.11_moving_prefers_nearby_branch.
void case711()
{
    checkNearbyBranch(false);
    checkNearbyBranch(true);
}

} // namespace routing_engines
