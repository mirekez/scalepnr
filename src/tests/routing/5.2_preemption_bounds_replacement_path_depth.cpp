#include "Mesh.h"

namespace routing_engines
{

void case52()
{
    using namespace fpga;
    Mesh mesh(344, 8);
    constexpr Coord driver{2, 4}, branch{4, 4}, cut_landing{5, 4};
    constexpr Coord corridor{6, 4}, alternate{6, 3}, receiver{337, 4};
    constexpr int corridor_dst = 94, disconnected_dst = 177;
    constexpr int first_joint = 181, last_joint = 190;
    auto requester = connection(mesh, branch, {10, 4});
    auto victim = connection(mesh, driver, receiver);
    const auto original = mesh.line({driver, branch, cut_landing, receiver});
    const auto proposed = mesh.line({branch, cut_landing, requester.to->coord});
    const auto expected = mesh.line({driver, branch, alternate, receiver});
    mesh.jump(branch, corridor, landing_node, corridor_dst);
    for (int x = corridor.x; x < receiver.x; ++x)
    {
        const Coord at{x, corridor.y};
        mesh.jump(at, {x + 1, corridor.y}, disconnected_dst, corridor_dst, 0, false, last_joint);
        mesh.arc(at, CB_NODE_DST, corridor_dst, CB_NODE_JOINT, first_joint);
        for (int relay = first_joint; relay < last_joint; ++relay)
            mesh.arc(at, CB_NODE_JOINT, relay, CB_NODE_JOINT, relay + 1);
    }
    mesh.arc(receiver, CB_NODE_DST, corridor_dst, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(victim, original);

    mesh.router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest scope(mesh.router, requester, true);
    require(pnr::RouteDesign::preemptTakeoff(&mesh.router, proposed[1], requester, true,
                                            nullptr, false, false, proposed),
            "Preemption did not prove the short replacement after discarding the long departure");
    expectPath(mesh.route(victim), expected);
    mesh.store(requester, proposed);
    require(scope.finish(true), "the requester could not use its proved Takeoff");
    require(mesh.router.routeTaskIsComplete(victim) && mesh.router.routeTaskIsComplete(requester),
            "Preemption reported an incomplete replacement or requester");
    mesh.audit();
}
// Prove a short replacement before the first departure can exhaust the recursive route depth.
// Called by runRoutingEngineRegression() for 5.2_preemption_bounds_replacement_path_depth.
// Each loop installs distinct physical JUMPs or JOINT arcs, so a mask operation cannot replace it.

} // namespace routing_engines
