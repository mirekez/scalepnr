#include "Mesh.h"

namespace routing_engines
{

void case772()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{1, 4}, far_branch{2, 4}, near_branch{7, 4}, sibling{8, 2};
    constexpr Coord old_sink{9, 4}, far_placement{3, 4}, near_placement{8, 4};
    auto pending = connection(mesh, driver, old_sink);
    pending.fanout = true;
    pending.from->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    other.outline.fixed = true;
    mesh.net(*pending.from, "O", other, "I0", "request");
    const auto stable = mesh.task(*pending.net, *pending.from, other);
    const auto trunk = mesh.line({driver, far_branch, near_branch, sibling});
    Route far_route{trunk[0], trunk[1]};
    far_route.push_back(mesh.jump(far_branch, far_placement, landing_node));
    mesh.ground(far_route, far_placement, landing_node);
    Route expected{trunk[0], trunk[1], trunk[2]};
    expected.push_back(mesh.jump(near_branch, near_placement, landing_node));
    mesh.ground(expected, near_placement, landing_node);
    mesh.packable(far_placement);
    mesh.packable(near_placement);
    mesh.finalize();
    mesh.store(stable, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    require(router.moveSinkAndReconnect(pending, nullptr, &pending, &reason), reason);
    require(pending.to->coord == near_placement,
            "Moving chose the far placement reachable from the first branch in route order");
    expectPath(mesh.route(pending), expected);
    expectPath(mesh.route(stable), trunk);
    mesh.audit();
}
// Prefer a one-JUMP placement near the old sink to one on an earlier, distant branch.
// Called by runRoutingEngineRegression() for 7.72_moving_starts_placement_near_old_sink.

} // namespace routing_engines
