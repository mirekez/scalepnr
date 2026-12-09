#include "Mesh.h"

namespace routing_engines
{

void case878()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord origin{5, 9}, relocated{1, 0}, entry{4, 2}, sink{5, 2};
    auto request = connection(mesh, relocated, sink);
    const auto expected = mesh.line({relocated, {2, 0}, {2, 1}, {3, 1}, entry, sink});

    constexpr int first_decoy = 100;
    constexpr int lane_count = 5;
    for (int y = entry.y; y < origin.y; ++y)
    {
        const Coord from{entry.x, y + 1}, to{entry.x, y};
        for (int lane = 0; lane < lane_count; ++lane)
        {
            const auto decoy = mesh.jump(from, to, first_decoy, first_decoy + lane, lane);
            for (int predecessor = 1; predecessor < lane_count; ++predecessor)
                mesh.arc(from, CB_NODE_DST, first_decoy + predecessor, CB_NODE_SRC, decoy.jump);
            if (to == entry)
                mesh.arc(entry, CB_NODE_DST, decoy.dst, CB_NODE_SRC, expected[expected.size() - 3].jump);
        }

    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    constexpr size_t allowance = full_search_states_per_hop;
    size_t remaining = allowance;
    const auto route = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, origin, index,
        [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == relocated && src == expected[1].jump;
        }, {}, nullptr, nullptr, allowance,
        [&](Tile &tile) { return tile.coord == relocated; },
        Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, &remaining, {}, {},
        full_search_states_per_hop, std::numeric_limits<size_t>::max(), true);
    require(route.success, "the angle-favored detour spent the allowance before the short driver placement");
    require(allowance - remaining == route.expansions_used && remaining != 0,
            "the relocation passes did not share the state allowance");
    expectPath(route.fragments, expected);
    mesh.store(request, route.fragments);
    mesh.audit();
}
// Find a distant driver placement whose short route begins away from the old driver's heading.
// Called by runRoutingEngineRegression() for 8.78_moving_checks_shallow_driver_placements_at_each_depth.
// Each decoy arrival leads to multiple distinct physical SRCs and needs directed Crossbar arcs.

} // namespace routing_engines
