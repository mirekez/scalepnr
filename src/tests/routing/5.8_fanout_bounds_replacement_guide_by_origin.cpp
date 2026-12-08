#include "Mesh.h"

namespace routing_engines
{

void case58()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{8, 4}, retained{2, 3}, cut{2, 4}, contested_arrival{3, 4};
    constexpr Coord requester_sink{3, 6}, owner_sink{2, 6}, unrelated_tile{9, 6};
    constexpr int entry = 70, bypass_arrival = 75, unrelated_arrival = 6;
    auto requester = connection(mesh, cut, requester_sink);
    requester.fanout = true;
    auto owner = connection(mesh, driver, owner_sink);
    const auto requested = mesh.line({cut, contested_arrival, requester_sink});
    Route original{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, retained, output_local, landing_node, 0, true),
                   mesh.jump(retained, cut, landing_node, entry),
                   mesh.jump(cut, contested_arrival, entry),
                   mesh.jump(contested_arrival, owner_sink, landing_node)};
    mesh.ground(original, owner_sink, landing_node);
    Route bypass(original.begin(), original.begin() + 3);
    bypass.push_back(mesh.jump(cut, {1, 4}, entry));
    bypass.push_back(mesh.jump({1, 4}, {1, 5}, landing_node));
    bypass.push_back(mesh.jump({1, 5}, owner_sink, landing_node, bypass_arrival));
    mesh.ground(bypass, owner_sink, bypass_arrival);

    const auto unrelated = mesh.jump(unrelated_tile, owner_sink, output_local, unrelated_arrival, 0, true);
    mesh.arc(owner_sink, CB_NODE_DST, unrelated_arrival, CB_NODE_LOCAL, input_local);
    for (int joint = 100; joint < 2500; ++joint)
        mesh.arc(unrelated_tile, CB_NODE_JOINT, joint, CB_NODE_SRC, unrelated.jump);
    mesh.finalize();
    mesh.store(owner, original);

    auto &router = mesh.router;
    router.fanout_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::FANOUT_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, requester, false);
    const auto before = work(Engine::preemption_replacement);
    require(pnr::RouteDesign::preemptTakeoff(&router, requested[1], requester, true,
                                             nullptr, false, false, requested),
            "the owner could not use its three-JUMP bypass");
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(expanded < 100, "the guide visited unrelated nodes outside the current origin's corridor: " +
                            std::to_string(expanded) + " states");
    expectPath(mesh.route(owner), bypass);
    mesh.audit();
}
// Prove a short replacement without walking fabric that only an earlier origin could reach.
// Called by runRoutingEngineRegression() for 5.8_fanout_bounds_replacement_guide_by_origin.
// Each unrelated JOINT needs its own directed arc to the remote SRC.

} // namespace routing_engines
