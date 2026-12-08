#include "Mesh.h"

namespace routing_engines
{

void case57()
{
    Mesh mesh(20, 20);
    constexpr Coord source{10, 12}, branch{10, 9}, sink{10, 5};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    mesh.packable(sink);
    auto &receiver_tile = mesh.tile(sink);
    receiver_tile.tile_type->elements.push_back({.name = "other_lut", .type = fpga::ELEMENT_LUT5, .bitmap_pos = 2});
    receiver_tile.tile_type->pin_map.nodes[{"LUT6", "I1", 11}].setBit(secondary_local);
    auto &receiver = mesh.cell(sink, "receiver", {{"I0", false}}, true);
    auto &seed_sink = mesh.cell(sink, "seed_sink", {{"I1", false}}, true, "LUT6", 11);
    auto &net = mesh.net(driver, "O", seed_sink, "I1", "shared_source");
    mesh.net(driver, "O", receiver, "I0", "shared_source");
    const auto seed = mesh.task(net, driver, seed_sink, "I1");
    auto request = mesh.task(net, driver, receiver, "I0");
    request.fanout = true;
    const auto original = mesh.line({source, branch, sink}, output_local, secondary_local);
    constexpr Coord transit{3, 6}, turn{3, 5};
    constexpr int entry = 75;
    Route expected{original[0], original[1], original[2], mesh.jump(sink, transit, landing_node, landing_node, 1),
                   mesh.jump(transit, turn, landing_node),
                   mesh.jump(turn, sink, landing_node, entry)};
    mesh.ground(expected, sink, entry);
    mesh.finalize();
    mesh.store(seed, original);

    auto &router = mesh.router;
    router.fanout_stage = router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::FANOUT_STAGE_INDEX;
    require(router.routeNetTask(request, 0), "Fanouts missed the wider free return from its retained tree");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(seed), original);
    require(router.route_stats.preempt_success == 0 && router.pending_route_todo.empty(),
            "the free return changed leases on the retained sibling");
    mesh.audit();
}
// Check the placed Fanout's wider return from a same-Crossbar arrival with no direct Grounding.
// Called by runRoutingEngineRegression() for 5.7_fanout_returns_without_direct_grounding.

} // namespace routing_engines
