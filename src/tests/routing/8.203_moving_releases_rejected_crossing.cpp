#include "Mesh.h"
#include "MovingRollback.h"

namespace routing_engines
{
// Reject a move after a new input and an old route have crossed the same Tile.
// Called by runRoutingEngineRegression() for 8.203_moving_releases_rejected_crossing.
void case8203()
{
    Mesh mesh;
    const Coord crossing{4, 4};
    auto input = connection(mesh, {2, 4}, {6, 4});
    const auto horizontal = mesh.line({{2, 4}, crossing, {6, 4}});
    auto &driver = mesh.cell({4, 2}, "neighbor_driver", {{"O", true}});
    auto &sink = mesh.cell({4, 6}, "neighbor_sink", {{"I0", false}});
    auto &neighbor = mesh.net(driver, "O", sink, "I0", "neighbor");
    const auto other = mesh.task(neighbor, driver, sink);
    Route vertical{mesh.pin({4, 2}, output_local, true),
                   mesh.jump({4, 2}, crossing, output_local, 70, 1, true),
                   mesh.jump(crossing, {4, 6}, 70, 71, 1)};
    mesh.ground(vertical, {4, 6}, 71);
    mesh.store(other, vertical);
    mesh.finalize();
    mesh.audit();

    mesh.router.moving_stage = mesh.router.moving_trunks_stage = true;
    pnr::MovingRollback move;
    pnr::MovingRollback::changing(input.net);
    Route probe{vertical[2]};
    require(pnr::commitPreparedRouteWithPreemption(probe, {
                {crossing, fpga::CB_NODE_DST, 70}, {crossing, fpga::CB_NODE_SRC, vertical[2].jump}}),
            "the read-only preemption check could not use its projected leases");
    mesh.audit();
    require(mesh.router.routeNetTask(input), "the trial input could not cross the Tile");
    expectPath(mesh.route(input), horizontal);
    mesh.audit();

    require(fpga::unrouteNetBranch(neighbor, 0), "could not detach the neighboring route");
    require(fpga::unrouteNetBranch(*input.net, 0), "could not detach the trial input");
    const auto &cb = mesh.tile(crossing).cb;
    // Check both ends of the trial transit without inspecting the other route.
    // Called before and after rejecting the placement.
    const auto free_crossing = [&]
    {
        return !cb.src_busy.nodes.testBit(horizontal[2].jump) && !cb.dst_busy.nodes.testBit(anchor_node);
    };
    require(free_crossing(), "the detached input still leased its transit");
    move.restore();
    require(!mesh.router.routeTaskIsComplete(input), "rejection left the input connected");
    expectPath(mesh.route(other), vertical);
    require(free_crossing(), "rejecting the move restored a detached input's SRC or DST");
    mesh.audit();
}
}
