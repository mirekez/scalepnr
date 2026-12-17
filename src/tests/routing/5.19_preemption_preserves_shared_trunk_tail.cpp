#include "RouteFork.h"
#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

static void checkSharedTrunkReturn(bool detour_connected, bool use_requester_prefix, bool cut_landing_joint = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 27);
    constexpr Coord source{14, 12}, departure{12, 12}, contested{12, 13}, rejoin{12, 14};
    const Coord branch = cut_landing_joint ? Coord{12, 24} : rejoin;
    const Coord first_end = cut_landing_joint ? Coord{16, 25} : Coord{16, 16};
    const Coord second_end = cut_landing_joint ? Coord{17, 26} : Coord{17, 17};
    constexpr int departure_dst = 72, contested_dst = 73, shared_dst = 74, joint = 61;
    const Coord requester = use_requester_prefix ? Coord{13, 12} : departure;
    auto request = connection(mesh, requester, cut_landing_joint ? departure : contested);
    auto &driver = mesh.cell(source, "shared_driver", {{"O", true}});
    auto &first_sink = mesh.cell(first_end, "first_sink", {{"I0", false}});
    auto &second_sink = mesh.cell(second_end, "second_sink", {{"I0", false}});
    auto &shared = mesh.net(driver, "O", first_sink, "I0", "shared_trunk");
    mesh.net(driver, "O", second_sink, "I0", "shared_trunk");
    const auto first = mesh.task(shared, driver, first_sink);
    const auto second = mesh.task(shared, driver, second_sink);

    const Route prefix{mesh.pin(source, output_local, true),
        mesh.jump(source, departure, output_local, departure_dst, 0, true)};
    const auto contested_jump = mesh.jump(departure, contested, departure_dst, contested_dst,
                                          0, false, cut_landing_joint ? joint : -1);
    const auto original_return = mesh.jump(contested, rejoin, contested_dst, shared_dst);
    Route intact_transit;
    for (int y = rejoin.y; y < branch.y; ++y)
        intact_transit.push_back(mesh.jump({branch.x, y}, {branch.x, y + 1}, shared_dst, shared_dst));
    Route old_trunk{prefix[0], prefix[1], contested_jump, original_return};
    old_trunk.insert(old_trunk.end(), intact_transit.begin(), intact_transit.end());
    auto original_first = old_trunk;
    original_first.push_back(mesh.jump(branch, first_end, shared_dst));
    mesh.ground(original_first, first_end, anchor_node);
    Route second_tail{mesh.jump(branch, second_end, shared_dst)};
    second_tail.front().pos = ROUTE_POS_FORK;
    second_tail.front().owns_dst = false;
    mesh.ground(second_tail, second_end, anchor_node);

    auto bypass = prefix;
    bypass.push_back(mesh.jump(departure, {5, 12}, departure_dst));
    bypass.push_back(mesh.jump({5, 12}, {5, 14}, anchor_node));
    const Coord far_turn{5, cut_landing_joint ? 19 : 21};
    bypass.push_back(mesh.jump({5, 14}, far_turn, anchor_node));
    bypass.push_back(mesh.jump(far_turn, {5, 20}, anchor_node));
    bypass.push_back(mesh.jump({5, 20}, {5, 18}, anchor_node));
    if (detour_connected && cut_landing_joint)
    {
        bypass.push_back(mesh.jump({5, 18}, contested, anchor_node, contested_dst));
        bypass.push_back(original_return);
        bypass.insert(bypass.end(), intact_transit.begin(), intact_transit.end());
    }
    else if (detour_connected)
    {
        constexpr int bypass_dst = 75;
        bypass.push_back(mesh.jump({5, 18}, contested, anchor_node, bypass_dst));
        mesh.arc(contested, CB_NODE_DST, bypass_dst, CB_NODE_SRC, original_return.jump);
        auto final_jump = original_return;
        final_jump.local = bypass_dst;
        bypass.push_back(final_jump);
    }

    Route requested{mesh.pin(requester, output_local, true)};
    if (cut_landing_joint)
    {
        constexpr int requester_dst = 76;
        requested.push_back(mesh.jump(requester, departure, output_local, requester_dst, 0, true));
        mesh.ground(requested, departure, requester_dst, input_local, joint);
    }
    else if (use_requester_prefix)
    {
        constexpr int requester_dst = 76;
        requested.push_back(mesh.jump(requester, departure, output_local, requester_dst, 0, true));
        mesh.arc(departure, CB_NODE_DST, requester_dst, CB_NODE_SRC, contested_jump.jump);
        auto final_jump = contested_jump;
        final_jump.local = requester_dst;
        requested.push_back(final_jump);
    }
    else
        requested.push_back(mesh.jump(departure, contested, output_local, contested_dst, 0, true));
    if (!cut_landing_joint)
        mesh.ground(requested, contested, contested_dst);
    mesh.finalize();
    mesh.store(first, original_first);
    const auto &live_first = mesh.route(first);
    Route original_second(live_first.begin(), live_first.begin() + old_trunk.size());
    for (auto &wire : original_second)
    {
        wire.shared = true;
        wire.owns_anchor = false;
    }
    original_second.insert(original_second.end(), second_tail.begin(), second_tail.end());
    require(pnr::commitPreparedRoute(second_tail), "cannot lease the second terminal branch");
    fillTilePinEndpoint(original_second.back(), second_sink, "I0", TILE_PIN_INPUT);
    if (use_requester_prefix)
    {
        Route branch_path{forkAfter(old_trunk.back())};
        branch_path.insert(branch_path.end(), original_second.begin() + old_trunk.size(), original_second.end());
        second_sink.wires.push_back(std::move(branch_path));
    }
    else
        second_sink.wires.push_back(original_second);
    const size_t second_binding = attachNetRoute(shared, second_sink, 0, &driver, &second_sink,
                                                "O", "I0", second.net_name);
    registerNetRouteTiles(shared, second_sink.wires[0], second_binding);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    const auto cuts = cut_landing_joint
        ? std::vector<RouteCutNode>{{departure, CB_NODE_JOINT, joint}}
        : std::vector<RouteCutNode>{{departure, CB_NODE_SRC, contested_jump.jump},
                                    {contested, CB_NODE_DST, contested_dst}};
    const RouteReplacementBudget budget(240);
    const auto before = work(Engine::preemption_replacement);
    const bool replaced = router.replacePreemptedRoutes(request, cuts, requested);
    require(replaced == detour_connected, detour_connected
        ? "the shared trunk did not rejoin its retained downstream branches"
        : "the incomplete detour displaced a completed branch");
    if (replaced)
    {
        const auto expanded = work(Engine::preemption_replacement) - before;
        require(expanded <= 24,
                std::format("the shared return expanded {} states after a {} cut",
                            expanded, cut_landing_joint ? "JOINT" : "paired JUMP"));
        auto expected_first = bypass;
        expected_first.insert(expected_first.end(), original_first.begin() + old_trunk.size(), original_first.end());
        auto expected_second = bypass;
        expected_second.insert(expected_second.end(), second_tail.begin(), second_tail.end());
        expectPath(mesh.route(first), expected_first);
        expectPath(mesh.route(second), expected_second);
        require(mesh.route(second).front().type == Wire::WIRE_FORK,
                "the second sink must reference the proved detour without copying it");
        mesh.store(request, requested);
    }
    else
    {
        expectPath(mesh.route(first), original_first);
        expectPath(mesh.route(second), original_second);
    }
    mesh.audit();
}
// Prove the same shared transit detour for two complete routes, or preserve both when it is disconnected.
// Called by case519() for direct Takeoff, paired Landing and single-JOINT cuts.

void case519()
{
    checkSharedTrunkReturn(true, false);
    checkSharedTrunkReturn(false, false);
    checkSharedTrunkReturn(true, true);
    checkSharedTrunkReturn(false, true);
    checkSharedTrunkReturn(true, true, true);
    checkSharedTrunkReturn(false, true, true);
}
// Exercise a timed trunk replacement from a common retained DST back to its two intact branches.
// Called by runRoutingEngineRegression() for 5.19_preemption_preserves_shared_trunk_tail.

} // namespace routing_engines
