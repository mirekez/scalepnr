#include "Mesh.h"

namespace routing_engines
{
// Check that a short exact Takeoff skips nearby Tiles without a JUMP to the required departure.
// Called by case415() for both direct and bridged final departures.
// Each lane connects different physical arrivals and exits across multiple Tiles.
static void checkFinalDeparture(int joint)
{
    using namespace fpga;
    Mesh mesh(12, 12);
    constexpr Coord driver{5, 5}, sink{4, 5}, turn{6, 5}, departure{6, 6};
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, turn, output_local, anchor_node, 0, true),
                   mesh.jump(turn, departure, anchor_node, anchor_node),
                   mesh.jump(departure, sink, anchor_node, anchor_node, 0, false, joint)};
    mesh.ground(expected, sink, anchor_node);
    constexpr int lanes = 13, first_arrival = 80, second_arrival = 100;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(driver, sink, output_local, first_arrival + lane, lane, true);
        const auto exit = mesh.jump(sink, {3, 5}, first_arrival, second_arrival + lane, lane);
        for (int arrival = 1; arrival < lanes; ++arrival)
            mesh.arc(sink, CB_NODE_DST, first_arrival + arrival, CB_NODE_SRC, exit.jump);
    }
    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const size_t allowance = joint < 0 ? 24 : 100;
    size_t work_left = allowance;
    Route prefix;
    if (joint >= 0)
    {
        const bool short_join = pnr::visitTakeoff(pnr::TakeoffNearby{
            .anchor = {mesh.tile(driver), NodeMask{0, 1} << output_local,
             mesh.tile(sink), anchor_node, prefix, work_left},
            .incoming = &index,
            .max_hops = 3});
        require(!short_join && prefix.empty() && work_left > 0,
                "the final JOINT must cost an extra hop");
        work_left = allowance;
    }
    const bool joined = pnr::visitTakeoff(pnr::TakeoffNearby{
        .anchor = {mesh.tile(driver), NodeMask{0, 1} << output_local,
         mesh.tile(sink), anchor_node, prefix, work_left},
        .incoming = &index,
        .max_hops = joint < 0 ? 3u : 4u});
    require(joined && work_left > 0, "Takeoff exhausted its allowance before reaching the final SRC");
    prefix.insert(prefix.end(), expected.end() - 2, expected.end());
    expectPath(prefix, expected);
    mesh.audit();
}

// Verify the exact final JUMP and the depth needed for a JOINT on its departure Tile.
// Called by runRoutingEngineRegression() for 4.15_takeoff_checks_final_jump_connectivity.
void case415()
{
    checkFinalDeparture(-1);
    checkFinalDeparture(55);
}
}
