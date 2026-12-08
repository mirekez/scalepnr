#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkReplacementOvershoot(int overshoot, bool expected, bool dense_guide = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 12);
    constexpr Coord driver{8, 6}, anchor{8, 4}, old_relay{8, 2}, new_source{5, 4};
    const Coord outside{driver.x - overshoot, 4}, outside_turn{outside.x, 5};
    constexpr int entry = 70, contested_joint = 60, bypass_dst = 72, new_dst = 73;
    const auto incumbent = connection(mesh, driver, driver);
    auto requester = connection(mesh, new_source, anchor);
    requester.from->outline.fixed = requester.to->outline.fixed = true;
    Route original{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, anchor, output_local, entry, 0, true),
                   mesh.jump(anchor, old_relay, entry, landing_node, 0, false, contested_joint),
                   mesh.jump(old_relay, driver, landing_node)};
    mesh.ground(original, driver, landing_node);
    Route bypass{original[0], original[1], mesh.jump(anchor, outside, entry, bypass_dst),
                 mesh.jump(outside, outside_turn, bypass_dst, bypass_dst),
                 mesh.jump(outside_turn, driver, bypass_dst, bypass_dst)};
    mesh.ground(bypass, driver, bypass_dst);

    Route requested{mesh.pin(new_source, output_local, true),
                    mesh.jump(new_source, anchor, output_local, new_dst, 1, true)};
    mesh.ground(requested, anchor, new_dst, input_local, contested_joint);

    if (dense_guide)
    {
        constexpr Coord decoy{8, 7};
        constexpr int isolated_dst = 76, isolated_arrival = 77;
        const auto dead = mesh.jump(decoy, driver, isolated_dst, isolated_arrival);
        mesh.arc(driver, CB_NODE_DST, isolated_arrival, CB_NODE_LOCAL, input_local);
        for (int joint = 100; joint < 2500; ++joint)
            mesh.arc(decoy, CB_NODE_JOINT, joint, CB_NODE_SRC, dead.jump);
    }

    mesh.finalize();
    mesh.store(incumbent, original);
    auto &router = mesh.router;
    router.route_preemption_enabled = router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(requester, nullptr, &reason, nullptr, nullptr,
                                                       nullptr, nullptr, /*fixed_endpoints=*/true);
    require(complete == expected && router.routeTaskIsComplete(requester) == expected,
            std::format("replacement with {} Tiles of overshoot returned {}: {}", overshoot, complete, reason));
    if (complete)
        expectPath(mesh.route(requester), requested);
    expectPath(mesh.route(incumbent), complete ? bypass : original);
    require(router.route_stats.preempt_success == (expected ? 1 : 0) && router.pending_route_todo.empty(),
            "the requesting call must prove the owner before accepting the cut");
    mesh.audit();
}
// Check the requester and incumbent routes at one replacement overshoot distance.
// Called by case54() for both widths and a dense reverse guide at the allowed width.

} // namespace

void case54()
{
    checkReplacementOvershoot(7, true);
    checkReplacementOvershoot(8, false);
    checkReplacementOvershoot(7, true, true);
}
// Verify the seven-Tile retry for a retained preemption replacement.
// Called by runRoutingEngineRegression() for 5.4_preemption_retries_wider_retained_suffix.

} // namespace routing_engines
