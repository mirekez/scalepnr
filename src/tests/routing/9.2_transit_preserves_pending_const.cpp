#include "Mesh.h"

namespace routing_engines
{
namespace
{

// Exercise the reserved and unreserved bridges in either angle-guided direction.
// Called by case92() for forward, backward and sparse high-numbered nodes.
void checkTransit(bool backward, int constant_root, int required_joint)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 3}, relay{3, 3}, exit{6, 3}, sink{9, 3};
    const int bypass_joint = required_joint + 1;
    auto signal = connection(mesh, source, sink);
    auto &load = mesh.cell(relay, "pending_const_load", {{"I0", false}}, true);
    auto &constant = mesh.cell(relay, "constant_one", {{"O", true}});
    auto &net = mesh.net(constant, "O", load, "I0", "one");
    net.distributed_source = net.distributed_one = net.route_protected = true;
    auto const_task = mesh.task(net, constant, load);
    auto &literal = constant.conns.front();
    literal.port_ref->is_global = true;
    literal.port_ref->designator = load.conns.front().port_ref->designator = -2;
    mesh.tech.design.VCC = &rtl::Conn::fromBase(literal);
    auto &tile = mesh.tile(relay);
    tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I0", load.pos)].setBit(input_local);
    tile.cb_type->constant_one_nodes.setBit(constant_root);
    mesh.arc(relay, CB_NODE_LOCAL, constant_root, CB_NODE_JOINT, required_joint);
    mesh.arc(relay, CB_NODE_JOINT, required_joint, CB_NODE_LOCAL, input_local);

    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, anchor_node, 0, true),
                   mesh.jump(relay, exit, anchor_node, anchor_node, 0, false, bypass_joint),
                   mesh.jump(exit, sink, anchor_node)};
    mesh.arc(relay, CB_NODE_DST, anchor_node, CB_NODE_JOINT, required_joint);
    mesh.arc(relay, CB_NODE_JOINT, required_joint, CB_NODE_SRC, expected[2].jump);
    mesh.ground(expected, sink, anchor_node);
    mesh.finalize();
    tile.invalidatePlacementCaches();
    require(packedInputJointReservations(tile).testBit(required_joint) &&
                !tile.cb.joint_busy.nodes.testBit(required_joint),
            "the unbound Const input must reserve its only JOINT without leasing it");

    if (backward)
    {
        auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
        auto result = pnr::visitBackwardTraceToTakeoff(
            mesh.tile(sink), NodeMask{0, 1} << input_local, source, index,
            [&](Tile &takeoff, int src, pnr::BackwardTakeoffChoice &choice)
            {
                choice.local = output_local;
                return takeoff.coord == source && src == expected[1].jump;
            });
        require(result.success, "reverse transit did not use the free JOINT bypass");
        result.fragments.insert(result.fragments.begin(), expected.front());
        mesh.store(signal, std::move(result.fragments));
    }
    else
    {
        require(mesh.router.routeNetTask(signal),
                "forward transit did not use the free JOINT bypass");
    }

    const auto &traced = mesh.route(signal);
    expectPath(traced, expected);
    require(std::ranges::any_of(traced, [&](const Wire &wire)
    {
        return wire.from == relay && wire.joint == bypass_joint;
    }), backward ? "reverse transit borrowed the pending Const JOINT"
                 : "forward transit borrowed the pending Const JOINT");
    require(mesh.router.routeDistributedLocalTask(const_task),
            "the routed signal prevented the Const retry from its local root");
    require(mesh.route(const_task).front().to_node == required_joint,
            "the repaired Const load missed its mandatory JOINT");
    mesh.audit();
}

} // namespace

// Check that angle-guided transit preserves mandatory Const JOINTs across mask words.
// Called by runRoutingEngineRegression() for 9.2_transit_preserves_pending_const.
void case92()
{
    checkTransit(false, 100, 101);
    checkTransit(true, 100, 101);
    checkTransit(true, 390, 259);
}

} // namespace routing_engines
