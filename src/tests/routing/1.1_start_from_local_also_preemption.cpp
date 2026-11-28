#include "Mesh.h"

namespace routing_engines
{

// Reach the only live ingress through a longer LOCAL/JOINT chain.
// Used by 1.1_start_from_local_also_preemption.
void case11()
{
    using namespace fpga;
    Mesh m;
    const Coord driver{1, 2}, sink{8, 2};
    auto task = connection(m, driver, sink);
    Route proposed{m.pin(driver, output_local, true),
                   m.jump(driver, {4, 2}, output_local, landing_node, 0, true),
                   m.jump({4, 2}, sink, landing_node)};
    m.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, 300);
    m.arc(sink, CB_NODE_JOINT, 300, CB_NODE_JOINT, 301);
    m.arc(sink, CB_NODE_JOINT, 301, CB_NODE_JOINT, 302);
    m.arc(sink, CB_NODE_JOINT, 302, CB_NODE_LOCAL, input_local);
    m.arc(sink, CB_NODE_DST, background_dst, CB_NODE_LOCAL, input_local);
    proposed.push_back(m.pin(sink, input_local, false));
    m.finalize();

    auto index = pnr::buildBackwardResolveIndex(m.device, sink, 10);
    const auto result = pnr::traceBackwardToTakeoff(
        m.tile(sink), NodeMask{0, 1} << input_local, driver, index,
        [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == driver && src == proposed[1].jump;
        });
    require(result.success && result.free_terminal_ingress,
            "reverse trace could not leave the sink's mapped input");
    expectPath(result.fragments, proposed);
    require(std::ranges::count_if(result.fragments, [](const Wire &wire)
    {
        return wire.type == Wire::WIRE_ROUTE_EDGE && wire.to_node_type == CB_NODE_JOINT;
    }) == 3, "reverse ingress lost the longer JOINT chain");
    require(m.tile(sink).cb.dst_busy.jump.testBit(background_dst) &&
                !m.tile(sink).isPinNodeLeased(input_local),
            "reverse ingress took an occupied entry or left a search lease");
    const auto owner = occupyJump(m, proposed[1]);
    m.finalize();
    m.router.route_preemption_enabled = true;
    std::string reason;
    const bool completed = m.router.moveUnfinishedSource(task, nullptr, &reason);
    require(completed, reason);
    expectPath(m.route(task), proposed);
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.route_stats.preempt_success == 1 && m.router.pending_route_todo.empty(),
            "the long sink ingress did not finish its proved Takeoff and repair");
    m.audit();
}

} // namespace routing_engines
