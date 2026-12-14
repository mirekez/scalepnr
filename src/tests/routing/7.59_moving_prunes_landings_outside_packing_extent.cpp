#include "Mesh.h"

namespace routing_engines
{

void case759()
{
    using namespace fpga;
    Mesh mesh(24, 28);
    constexpr Coord driver{11, 6}, old_sink{3, 6}, new_sink{13, 8};
    constexpr Coord west_landing{5, 6}, west_end{5, 26};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto task = connection(mesh, driver, old_sink);
    task.from->outline.fixed = true;
    mesh.packable(new_sink);
    const auto expected = mesh.line({driver, {12, 7}, new_sink});

    for (int lane = 0; lane < 8; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.jump(driver, west_landing, output_local, arrival, lane, true);
        mesh.jump(west_landing, {5, 7}, arrival, track_a);
        mesh.jump(west_landing, {5, 7}, arrival, track_b, 1);
    }
    for (int y = 7; y < west_end.y; ++y)
        for (int arrival : {track_a, track_b})
        {
            mesh.jump({5, y}, {5, y + 1}, arrival, track_a);
            mesh.jump({5, y}, {5, y + 1}, arrival, track_b, 1);
        }
    mesh.arc(west_end, CB_NODE_DST, track_a, CB_NODE_LOCAL, 181);
    mesh.arc(west_end, CB_NODE_DST, track_b, CB_NODE_LOCAL, 182);
    mesh.finalize();

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(complete, reason);
    require(work(Engine::moving_destination) - before <= 40,
            "Moving expanded landings whose bounds exclude every packing Crossbar");
    require(task.to->coord == new_sink && mesh.router.routeTaskIsComplete(task),
            "Moving did not reach the actual packing area");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Skip west landings that cannot reach any packing Crossbar within the overshoot margin.
// Called by runRoutingEngineRegression() for 7.59_moving_prunes_landings_outside_packing_extent.
// The loops create distinct Tiles and numeric JUMPs, which a Crossbar mask cannot create.

} // namespace routing_engines
