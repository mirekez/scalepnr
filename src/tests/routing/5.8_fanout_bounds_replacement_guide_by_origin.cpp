#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

static void checkReplacementGuideBounds(bool nested_moving, bool expensive_nearby_component = false)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{8, 4}, retained{2, 3}, cut{2, 4}, contested_arrival{3, 4};
    constexpr Coord requester_sink{3, 6}, owner_sink{2, 6};
    const Coord unrelated_tile = expensive_nearby_component ? Coord{5, 8} : Coord{9, 6};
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
    router.route_preemption_enabled = true;
    router.fanout_stage = !nested_moving;
    router.moving_stage = nested_moving;
    router.route_progress_stage = nested_moving ? pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX
                                                : pnr::route_detail::FANOUT_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, requester, false);
    const pnr::route_detail::RouteReplacementBudget budget(expensive_nearby_component ? 100 : 0);
    const auto before = work(Engine::preemption_replacement);
    require(pnr::RouteDesign::preemptTakeoff(&router, requested[1], requester, true,
                                             nullptr, false, false, requested),
            "the owner could not use its three-JUMP bypass");
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(expanded < 100, "the guide used " + std::to_string(expanded) +
                " states with unrelated nodes outside the current origin's corridor");
    expectPath(mesh.route(owner), bypass);
    mesh.audit();
}
// Prove a short replacement with an irrelevant component outside the corridor or inside the partial guide.
// Called by case58() for Fanouts and Moving destinations with both placements of the component.
// Each unrelated JOINT needs its own directed arc to the remote SRC.

static void checkDisconnectedReplacementGuide(bool farther_origin_connected)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{0, 2}, early{2, 2}, middle{4, 2}, late{6, 2};
    constexpr Coord sink{8, 2}, contested{8, 3}, requester_sink{9, 3};
    constexpr int retained_dst = 70, contested_dst = 71, terminal = 72;
    auto incumbent = connection(mesh, driver, sink);
    auto requester = connection(mesh, sink, requester_sink);
    const Route prefix{mesh.pin(driver, output_local, true),
        mesh.jump(driver, early, output_local, retained_dst, 0, true),
        mesh.jump(early, middle, retained_dst, retained_dst),
        mesh.jump(middle, late, retained_dst, retained_dst),
        mesh.jump(late, sink, retained_dst, retained_dst)};
    Route original = prefix;
    const auto cut = mesh.jump(sink, contested, retained_dst, contested_dst);
    original.push_back(cut);
    const auto return_jump = mesh.jump(contested, sink, contested_dst, terminal);
    original.push_back(return_jump);
    mesh.ground(original, sink, terminal);
    for (int joint = 100; joint < 250; ++joint)
        mesh.arc(contested, CB_NODE_JOINT, joint, CB_NODE_SRC, return_jump.jump);
    for (const auto &origin : {early, middle, late})
    {
        const Coord dead_end{origin.x, 0};
        const Coord relay{origin.x, 1};
        mesh.jump(origin, relay, retained_dst);
        mesh.jump(relay, dead_end, landing_node);
    }
    Route alternate;
    if (farther_origin_connected)
    {
        constexpr Coord outside{2, 3}, inside{4, 3};
        alternate.assign(prefix.begin(), prefix.begin() + 2);
        alternate.push_back(mesh.jump(early, outside, retained_dst, landing_node, 2));
        alternate.push_back(mesh.jump(outside, inside, landing_node));
        alternate.push_back(mesh.jump(inside, sink, landing_node, terminal));
        mesh.ground(alternate, sink, terminal);
    }
    Route requested{mesh.pin(sink, output_local, true),
                    mesh.jump(sink, contested, output_local, contested_dst, 0, true),
                    mesh.jump(contested, requester_sink, contested_dst)};
    mesh.ground(requested, requester_sink, landing_node);
    mesh.finalize();
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::preemption_replacement);
    const bool replaced = router.replacePreemptedRoutes(requester,
        {{sink, CB_NODE_SRC, cut.jump}, {contested, CB_NODE_DST, contested_dst}}, requested);
    require(replaced == farther_origin_connected, "the reverse guide misclassified the farther origin");
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(farther_origin_connected || expanded < 160,
            "the same closed replacement component was measured in " + std::to_string(expanded) + " states");
    expectPath(mesh.route(incumbent), farther_origin_connected ? alternate : original);
    if (replaced)
        mesh.store(requester, requested);
    mesh.audit();
}
// Verify that a closed guide covers all origins and that a corridor edge keeps farther origins eligible.
// Called by case58() with and without a path from an earlier retained prefix.

void case58()
{
    checkReplacementGuideBounds(false);
    checkReplacementGuideBounds(true);
    checkReplacementGuideBounds(true, true);
    checkDisconnectedReplacementGuide(false);
    checkDisconnectedReplacementGuide(true);
}
// Check replacement guide bounds and reuse for ordinary and nested Fanouts.
// Called by runRoutingEngineRegression() for 5.8_fanout_bounds_replacement_guide_by_origin.

} // namespace routing_engines
