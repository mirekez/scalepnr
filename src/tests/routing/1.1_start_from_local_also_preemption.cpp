#include "Mesh.h"

namespace routing_engines
{

// Ground through a directed SRC-to-JOINT arc in the sink Crossbar and respect its lease.
// Used by case11() for free and occupied internal SRCs.
static void checkSourceJointIngress(bool occupied)
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{1, 2}, sink{4, 2};
    auto task = connection(mesh, driver, sink);
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, sink, output_local, anchor_node, 0, true)};
    expected.push_back(mesh.pin(sink, input_local, false));
    const int relay = occupied ? mesh.tile(sink).cb.src_busy.nodes.firstSetBit() : 304;
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_SRC, relay);
    mesh.arc(sink, CB_NODE_SRC, relay, CB_NODE_JOINT, 300);
    mesh.arc(sink, CB_NODE_JOINT, 300, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 5);
    const auto found = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index,
        [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == driver && src == expected[1].jump;
        });
    require(found.success == !occupied, occupied ? "Landing reused an occupied SRC"
                                                 : "reverse Landing missed the directed SRC-to-JOINT arc");
    if (found.success)
    {
        expectPath(found.fragments, expected);
        require(std::ranges::any_of(found.fragments, [&](const Wire &edge)
        {
            return edge.type == Wire::WIRE_ROUTE_EDGE && edge.from == sink && edge.to == sink &&
                   edge.from_node_type == CB_NODE_SRC && edge.from_node == relay &&
                   edge.to_node_type == CB_NODE_JOINT && edge.to_node == 300;
        }), "the internal SRC-to-JOINT arc was absent from the proved route");
        Route complete{expected.front()};
        complete.insert(complete.end(), found.fragments.begin(), found.fragments.end());
        mesh.store(task, std::move(complete));
        require(mesh.tile(sink).cb.src_busy.nodes.testBit(relay), "the internal SRC has no lease");
    }
    mesh.audit();
}

// Reach the only live ingress through a longer LOCAL/JOINT chain.
// Used by 1.1_start_from_local_also_preemption.
void case11()
{
    checkSourceJointIngress(false);
    checkSourceJointIngress(true);
    using namespace fpga;
    Mesh m;
    const Coord driver{1, 2}, sink{8, 2};
    auto task = connection(m, driver, sink);
    Route proposed{m.pin(driver, output_local, true),
                   m.jump(driver, {4, 2}, output_local, anchor_node, 0, true),
                   m.jump({4, 2}, sink, anchor_node)};
    m.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_JOINT, 300);
    m.arc(sink, CB_NODE_JOINT, 300, CB_NODE_JOINT, 301);
    m.arc(sink, CB_NODE_JOINT, 301, CB_NODE_JOINT, 302);
    m.arc(sink, CB_NODE_JOINT, 302, CB_NODE_LOCAL, input_local);
    m.arc(sink, CB_NODE_DST, background_dst, CB_NODE_LOCAL, input_local);
    proposed.push_back(m.pin(sink, input_local, false));
    m.finalize();

    auto index = pnr::buildBackwardResolveIndex(m.device, sink, 10);
    const auto result = pnr::visitBackwardTraceToTakeoff(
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
    require(m.tile(sink).cb.dst_busy.nodes.testBit(background_dst) &&
                !m.tile(sink).isPinNodeLeased(input_local),
            "reverse ingress took an occupied entry or left a search lease");
    const auto owner = occupyJump(m, proposed[1]);
    m.finalize();
    m.router.route_preemption_enabled = true;
    std::string reason;
    const bool completed = m.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(completed, reason);
    expectPath(m.route(task), proposed);
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.route_stats.preempt_success == 1 && m.router.pending_route_todo.empty(),
            "the long sink ingress did not finish its proved Takeoff and repair");
    m.audit();
}

} // namespace routing_engines
