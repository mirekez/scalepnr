#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{
namespace
{

void addEarlierPrefixAlternatives(Mesh &mesh, Coord driver)
{
    const std::array tiles{driver, Coord{9, 6}, Coord{9, 5}, Coord{10, 5},
                           Coord{10, 4}, Coord{11, 4}, Coord{11, 3}, Coord{12, 3}};
    constexpr int lanes = 8, first_dst = 85;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(tiles[0], tiles[1], output_local, first_dst + lane, lane, true);
        for (size_t i = 2; i < tiles.size(); ++i)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.jump(tiles[i - 1], tiles[i], first_dst + previous, first_dst + lane, lane);
    }
}
// Add free, unrelated JUMP paths reachable only from the earlier driver LOCAL.
// Called by checkReplacementOvershoot() for the retained-origin priority case.
// Each Tile and lane needs its own typed JUMP arc and physical landing.

void checkReplacementOvershoot(int overshoot, bool expected, bool dense_guide = false,
                               bool earlier_prefix_paths = false)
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

    if (earlier_prefix_paths)
        addEarlierPrefixAlternatives(mesh, driver);

    mesh.finalize();
    mesh.store(incumbent, original);
    auto &router = mesh.router;
    router.route_preemption_enabled = router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    const RouteReplacementBudget replacement_budget(2 * full_search_states_per_hop);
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
// Called by case54() for both widths, a dense guide, and earlier prefix alternatives.

void checkSameCrossbarReplacementOvershoot(int overshoot, bool expected)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(18, 12);
    constexpr Coord owner_source{9, 7}, sink{9, 5}, request_source{8, 5}, prior_turn{9, 4};
    const Coord turn{sink.x - overshoot, sink.y};
    constexpr int owner_dst = 70, request_dst = 71, return_dst = 72, prior_return = 73, occupied_joint = 61;
    auto request = connection(mesh, request_source, sink);
    auto &owner = mesh.cell(owner_source, "local_grounding_owner", {{"O", true}});
    auto &load = mesh.cell(sink, "owner_sink", {{"I1", false}});
    auto &net = mesh.net(owner, "O", load, "I1", "occupied_grounding");
    const auto incumbent = mesh.task(net, owner, load, "I1");
    Route original{mesh.pin(owner_source, output_local, true),
        mesh.jump(owner_source, sink, output_local, owner_dst, 0, true),
        mesh.jump(sink, prior_turn, owner_dst), mesh.jump(prior_turn, sink, landing_node, prior_return)};
    mesh.ground(original, sink, prior_return, secondary_local, occupied_joint);

    Route bypass{original[0], original[1], original[2], original[3], mesh.jump(sink, turn, prior_return),
        mesh.jump(turn, sink, landing_node, return_dst)};
    mesh.ground(bypass, sink, return_dst, secondary_local, 62);
    Route requested{mesh.pin(request_source, output_local, true),
        mesh.jump(request_source, sink, output_local, request_dst, 0, true)};
    mesh.ground(requested, sink, request_dst, input_local, occupied_joint);
    mesh.finalize();
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.route_preemption_enabled = router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(request, nullptr, &reason, nullptr, nullptr,
                                                       nullptr, nullptr, /*fixed_endpoints=*/true);
    require(complete == expected && router.routeTaskIsComplete(request) == expected,
        std::format("the same-Crossbar replacement at {} Tiles returned {}: {}", overshoot, complete, reason));
    if (complete)
        expectPath(mesh.route(request), requested);
    expectPath(mesh.route(incumbent), complete ? bypass : original);
    require(router.route_stats.preempt_success == (expected ? 1 : 0),
            "the held request must prove the Grounding owner's return before taking the JOINT");
    mesh.audit();
}
// Check a Grounding JOINT owner whose retained DST and sink LOCAL share a Crossbar.
// Called by case54() at the allowed overshoot and beyond it.

} // namespace

void case54()
{
    checkReplacementOvershoot(7, true);
    checkReplacementOvershoot(8, false);
    checkReplacementOvershoot(7, true, true);
    checkReplacementOvershoot(7, true, true, true);
    checkSameCrossbarReplacementOvershoot(7, true);
    checkSameCrossbarReplacementOvershoot(8, false);
}
// Verify the seven-Tile retry for a retained preemption replacement.
// Called by runRoutingEngineRegression() for 5.4_preemption_retries_wider_retained_suffix.

} // namespace routing_engines
