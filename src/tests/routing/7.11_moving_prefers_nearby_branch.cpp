#include "Mesh.h"
#include "RouteDesign.h"

namespace routing_engines
{
namespace
{

// Repair a placed input from a nearby branch or from its older branch by a detour.
// Called by case711() for both Moving stages and both Grounding options.
void checkNearbyBranch(bool near_branch_can_ground, bool trunk_stage)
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

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = trunk_stage;
    const auto backward_before = work(Engine::moving_trunk);
    std::vector inputs{pending};
    std::string reason;
    require(router.moveInputSources(inputs, &reason), reason);
    require(work(Engine::moving_trunk) == backward_before,
            "a placed input with a usable branch entered driver Moving");
    const Route short_path{trunk[0], trunk[1], trunk[2],
                           mesh.pin(near_branch, input_local, false)};
    expectPath(mesh.route(pending), near_branch_can_ground ? short_path : detour);
    expectPath(mesh.route(original), trunk);
    mesh.audit();
}

void checkDriverTakeoffAfterRetainedBranches()
{
    Mesh mesh;
    const Coord source{0, 4}, trunk_relay{3, 4}, stable_sink{5, 4};
    const Coord branch_relay{3, 6}, waiting_sink{8, 6};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &stable = mesh.cell(stable_sink, "stable", {{"I0", false}});
    auto &waiting = mesh.cell(waiting_sink, "waiting", {{"I0", false}});
    stable.outline.fixed = waiting.outline.fixed = true;
    auto &net = mesh.net(driver, "O", stable, "I0", "feedback");
    mesh.net(driver, "O", waiting, "I0", "feedback");
    const auto enclosing = mesh.task(net, driver, stable);
    const auto input = mesh.task(net, driver, waiting);
    const auto trunk = mesh.line({source, trunk_relay, stable_sink});
    const auto branch = mesh.line({source, branch_relay, waiting_sink},
                                  output_local, input_local, 1);
    mesh.finalize();
    mesh.store(enclosing, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::BlockingRouteRepair parent(router, enclosing, true);
    std::vector inputs{input};
    std::string reason;
    const auto backward_before = work(Engine::moving_trunk);
    const bool completed = router.moveInputSources(inputs, &reason);
    require(completed, reason);
    require(work(Engine::moving_trunk) == backward_before,
            "the seeded input entered backward Moving Trunks before trying its second Takeoff");
    require(driver.coord == source && waiting.coord == waiting_sink,
            "the second Takeoff changed an enclosing placement");
    expectPath(mesh.route(input), branch);
    expectPath(mesh.route(enclosing), trunk);
    mesh.audit();
}
// Finish a nested Fanout through a second Takeoff from its retained driver's LOCAL.
// Called by case711() after the retained landing preference checks.

} // namespace

void case711()
{
    checkNearbyBranch(false, false);
    checkNearbyBranch(true, false);
    checkNearbyBranch(false, true);
    checkNearbyBranch(true, true);
    checkDriverTakeoffAfterRetainedBranches();
}
// Prefer retained Grounding and retain a second Takeoff for a nested input.
// Called by runRoutingEngineRegression() for 7.11_moving_prefers_nearby_branch.

} // namespace routing_engines
