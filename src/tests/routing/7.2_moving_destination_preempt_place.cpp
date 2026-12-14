#include "Mesh.h"

namespace routing_engines
{
namespace
{

enum class Grounding
{
    free,
    released_joint,
    alternate_joint,
};

void checkTakeoffGrounding(Grounding grounding)
{
    using namespace fpga;
    Mesh m;
    const bool same_crossbar = grounding == Grounding::alternate_joint;
    const Coord source{3, 3}, selected = same_crossbar ? source : Coord{4, 3}, old{9, 3};
    const Coord takeoff_landing{4, 3};
    const int driver_pos = same_crossbar ? 11 : 3;
    auto &driver = m.cell(source, "driver", {{"O", true}}, false, "LUT6", driver_pos);
    auto &source_tile = m.tile(source);
    source_tile.tile_type->pin_map.output_nodes[
        source_tile.getNodeNum("LUT6", "O", driver_pos)].setBit(output_local);
    auto &sink = m.cell(old, "sink", {{"I0", false}}, true);
    auto &net = m.net(driver, "O", sink, "I0", "moving_sink");
    auto task = m.task(net, driver, sink);
    m.packable(selected);
    constexpr int shared_joint = 50, alternate_joint = 51;
    Route proposed{m.pin(source, output_local, true),
                   m.jump(source, takeoff_landing, output_local, landing_node, 0, true,
                          same_crossbar ? shared_joint : -1)};
    Transit owner = occupyJump(m, proposed[1]);
    if (same_crossbar)
        proposed.push_back(m.jump(takeoff_landing, selected, landing_node,
                                  landing_node, 2));
    if (grounding != Grounding::free)
    {
        Route alternate;
        m.ground(proposed, selected, landing_node, input_local,
                 same_crossbar ? alternate_joint : shared_joint);
        if (same_crossbar)
        {
            // The preferred Grounding JOINT is already needed by this Takeoff.
            m.ground(alternate, selected, landing_node, input_local, shared_joint);
        }
        else
        {
            // Packing has input capacity through another arrival that the
            // requesting connection cannot reach.
            constexpr int alternate_dst = 53;
            m.jump({3, 4}, selected, background_dst + 10, alternate_dst, 11);
            m.ground(alternate, selected, alternate_dst);
        }
        auto &contested = owner.original[same_crossbar ? 3 : 4];
        m.arc(contested.from, CB_NODE_DST, contested.local, CB_NODE_JOINT, shared_joint);
        m.arc(contested.from, CB_NODE_JOINT, shared_joint, CB_NODE_SRC, contested.jump);
        contested.joint = shared_joint;
    }
    else
        m.ground(proposed, selected, landing_node);
    m.finalize();
    if (grounding != Grounding::free)
    {
        require(fpga::discardNetBranch(*owner.task.net, owner.binding),
                "could not install the victim's JOINT at the Takeoff landing");
        m.store(owner.task, owner.original);
    }
    m.router.moving_stage = true;
    m.router.route_preemption_enabled = true;
    std::string reason;
    const bool completed = m.router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(completed, reason);
    require(sink.coord == selected && m.router.route_stats.preempt_success == 1,
            "occupied Takeoff did not lead to the proposed placement");
    expectPath(m.route(task), proposed);
    require(m.route(task).at(proposed.size() - 2).joint == proposed[proposed.size() - 2].joint,
            "the moved sink did not lease the expected Grounding JOINT");
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.pending_route_todo.empty(), "Destination Moving deferred a Takeoff victim");
    m.audit();
}
// Prove Grounding from the occupied Takeoff and check the displaced route.
// Called by case72() for each available landing topology.

} // namespace

void case72()
{
    checkTakeoffGrounding(Grounding::free);
    checkTakeoffGrounding(Grounding::released_joint);
    checkTakeoffGrounding(Grounding::alternate_joint);
}
// Prove Grounding at a first physical landing before cutting its transit owner.
// Called by runRoutingEngineRegression() for 7.2_moving_destination_preempt_place.

} // namespace routing_engines
