#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkGroundingPreservesUnboundConst()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 2}, sink{6, 2};
    auto &driver = mesh.cell(source, "data_driver", {{"O", true}});
    auto &receiver = mesh.cell(sink, "packed_receiver", {{"I0", false}, {"I1", false}}, true);
    auto &signal = mesh.net(driver, "O", receiver, "I0", "data");
    auto data = mesh.task(signal, driver, receiver);
    auto &constant = mesh.cell(sink, "constant", {{"O", true}});
    auto &net = mesh.net(constant, "O", receiver, "I1", "one");
    net.distributed_source = net.distributed_one = net.route_protected = true;
    auto load = mesh.task(net, constant, receiver, "I1");
    auto &literal = constant.conns.front();
    literal.port_ref->is_global = true;
    literal.port_ref->designator = -2;
    receiver.conns[1].port_ref->designator = -2;
    mesh.tech.design.VCC = &rtl::Conn::fromBase(literal);

    constexpr int root = 100, required = 101, bypass = 102;
    auto &tile = mesh.tile(sink);
    tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I0", receiver.pos)] =
        NodeMask{0, 1} << input_local;
    tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I1", receiver.pos)] =
        NodeMask{0, 1} << secondary_local;
    tile.cb_type->constant_one_nodes.setBit(root);
    mesh.arc(sink, CB_NODE_LOCAL, root, CB_NODE_JOINT, required);
    mesh.arc(sink, CB_NODE_JOINT, required, CB_NODE_LOCAL, secondary_local);
    Route path{mesh.pin(source, output_local, true),
               mesh.jump(source, sink, output_local, landing_node, 0, true)};
    mesh.ground(path, sink, landing_node, input_local, required);
    mesh.finalize();
    tile.invalidatePlacementCaches();
    mesh.router.moving_trunks_stage = true;

    require(!tile.cb.joint_busy.nodes.testBit(required) &&
                packedInputJointReservations(tile, &receiver, "I0").testBit(required),
            "the packed Const input must reserve its only JOINT before routing");
    require(!pnr::route_detail::traceMovingConnection(mesh.router, data, true),
            "ordinary Grounding took the only JOINT for the packed Const input");

    mesh.arc(sink, CB_NODE_LOCAL, root, CB_NODE_JOINT, bypass);
    mesh.arc(sink, CB_NODE_JOINT, bypass, CB_NODE_LOCAL, secondary_local);
    mesh.finalize();
    tile.invalidatePlacementCaches();
    require(!packedInputJointReservations(tile, &receiver, "I0").testBit(required) &&
                pnr::route_detail::traceMovingConnection(mesh.router, data, true) &&
                mesh.router.routeDistributedLocalTask(load),
            "an alternate local Const path must leave the ordinary Grounding usable");
    expectPath(mesh.route(data), path);
    require(mesh.route(load).front().to_node == bypass, "Const did not use the alternate JOINT");
    mesh.audit();
}
// Reserve the only Const JOINT before its lease is installed and allow an independent alternate.
// Called by case91() for the Map Reduce D and CE conflict.

void checkConstGrounding(bool alternate, bool shared_joint = false, bool occupy_bypass = false)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 2}, first_relay{3, 2}, second_relay{4, 2}, sink{6, 2};
    constexpr int root = 100, contested = 101, bypass = 102, peer_joint = 103;
    constexpr int peer_local = 104;
    constexpr int load_pos = 11, peer_pos = 15;
    auto &driver = mesh.cell(source, "signal_driver", {{"O", true}}, true);
    auto &receiver = mesh.cell(sink, "signal_sink", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", receiver, "I0", "signal");
    auto task = mesh.task(signal, driver, receiver);
    Route path{mesh.pin(source, output_local, true),
               mesh.jump(source, first_relay, output_local, landing_node, 0, true),
               mesh.jump(first_relay, second_relay, landing_node),
               mesh.jump(second_relay, sink, landing_node)};
    mesh.ground(path, sink, landing_node, input_local, contested);
    mesh.arc(sink, CB_NODE_LOCAL, root, CB_NODE_JOINT, contested);
    mesh.arc(sink, CB_NODE_JOINT, contested, CB_NODE_JOINT, bypass);
    mesh.arc(sink, CB_NODE_JOINT, bypass, CB_NODE_LOCAL, secondary_local);
    if (shared_joint)
        mesh.arc(sink, CB_NODE_JOINT, contested, CB_NODE_JOINT, peer_joint);
    else
        mesh.arc(sink, CB_NODE_LOCAL, root, CB_NODE_JOINT, peer_joint);
    mesh.arc(sink, CB_NODE_JOINT, peer_joint, CB_NODE_LOCAL, peer_local);
    auto &tile = mesh.tile(sink);
    tile.cb_type->constant_one_nodes.setBit(root);
    auto &constant = mesh.cell(sink, "constant", {{"O", true}});
    auto &load = mesh.cell(sink, "constant_load", {{"I0", false}}, false, "LUT6", load_pos);
    auto &peer = mesh.cell(sink, "constant_peer", {{"I0", false}}, false, "LUT6", peer_pos);
    auto &net = mesh.net(constant, "O", load, "I0", "one");
    mesh.net(constant, "O", peer, "I0", "one_peer");
    net.distributed_source = net.distributed_one = net.route_protected = true;
    tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I0", load_pos)] =
        NodeMask{0, 1} << secondary_local;
    tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I0", peer_pos)] =
        NodeMask{0, 1} << peer_local;
    auto victim = mesh.task(net, constant, load);
    auto sibling = mesh.task(net, constant, peer);
    // The logical Const inputs consume their LOCALs without fabric ingress reservations.
    auto &literal = constant.conns.front();
    literal.port_ref->is_global = true;
    literal.port_ref->designator = -2;
    load.conns.front().port_ref->designator = -2;
    peer.conns.front().port_ref->designator = -2;
    mesh.tech.design.VCC = &rtl::Conn::fromBase(literal);
    mesh.finalize();
    require(mesh.router.routeDistributedLocalTask(victim) &&
                mesh.router.routeDistributedLocalTask(sibling),
            "could not seed the two protected Const loads");
    const auto &original = mesh.route(victim);
    require(original.size() == 4 && original.front().to_node == contested,
            "the original Const route must own the signal Grounding JOINT");
    const auto victim_id = net.routeId(net.findRouteBinding(
        victim.from, victim.to, victim.from_port, victim.to_port, victim.net_name).index);
    const auto peer_id = net.routeId(net.findRouteBinding(
        sibling.from, sibling.to, sibling.from_port, sibling.to_port, sibling.net_name).index);
    if (alternate)
    {
        mesh.arc(sink, CB_NODE_LOCAL, root, CB_NODE_JOINT, bypass);
        mesh.finalize();
    }
    mesh.router.route_preemption_enabled = true;
    if (shared_joint)
    {
        mesh.router.moving_trunks_stage = true;
        const auto before = work(Engine::moving_destination);
        require(!pnr::route_detail::traceMovingConnection(mesh.router, task, true) &&
                    work(Engine::moving_destination) == before,
                "fixed-position trace searched beyond a protected shared Const at every sink entry");
        mesh.router.moving_trunks_stage = false;
    }

    if (occupy_bypass)
    {
        pnr::RouteDesign::BlockingRouteRepair repair(mesh.router, task, true);
        require(mesh.router.preemptLocalConstBranch(tile, {{sink, CB_NODE_JOINT, contested}}, path, nullptr),
                "the open replacement should admit a Const cut");
        mesh.store(task, path);

        const Coord other_source{6, 3};
        auto &other_driver = mesh.cell(other_source, "other_driver", {{"O", true}});
        auto &other_load = mesh.cell(sink, "other_load", {{"I0", false}}, false, "LUT6", 19);
        auto &other_net = mesh.net(other_driver, "O", other_load, "I0", "other");
        auto other = mesh.task(other_net, other_driver, other_load);
        constexpr int other_pin = 106, other_dst = 78;
        tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I0", 19)] = NodeMask{0, 1} << other_pin;
        Route crossing{mesh.pin(other_source, output_local, true),
                       mesh.jump(other_source, sink, output_local, other_dst, 3, true)};
        mesh.ground(crossing, sink, other_dst, other_pin, bypass);
        mesh.finalize();
        mesh.store(other, crossing);
        require(repair.finish(true) && mesh.router.routeTaskIsComplete(task) &&
                    mesh.router.routeTaskIsComplete(other) && !mesh.router.route_stage_failed,
                "exhausted Const Repair damaged the requester or bypass owner");
        const auto &queued = mesh.router.constant_repair_todo;
        require(mesh.router.pending_route_todo.empty() && mesh.router.repair_restart_todo.empty() &&
                    mesh.route(victim).empty() && mesh.route(sibling).empty() && queued.size() == 2 &&
                    queued[0].to == &load && queued[1].to == &peer &&
                    !queued[0].fanout && !queued[1].fanout && queued[0].net == &net && queued[1].net == &net,
                "both Const loads must stay in the dedicated local retry queue");
        mesh.audit();

        constexpr int retry_joint = 108;
        mesh.arc(sink, CB_NODE_LOCAL, root, CB_NODE_JOINT, retry_joint);
        mesh.arc(sink, CB_NODE_JOINT, retry_joint, CB_NODE_LOCAL, secondary_local);
        mesh.finalize();
        mesh.router.retryConstantRepairs();
        require(queued.empty() && mesh.router.pending_route_todo.empty() &&
                    mesh.router.routeTaskIsComplete(victim) && mesh.router.routeTaskIsComplete(sibling) &&
                    mesh.route(victim).front().to_node == retry_joint &&
                    mesh.route(sibling).front().to_node == peer_joint,
                "the Const retry did not rebuild both loads from their local root");
        expectPath(mesh.route(task), path);
        expectPath(mesh.route(other), crossing);
        mesh.audit();
        return;
    }

    std::string reason;
    const bool routed = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    const bool repairable = alternate && !shared_joint;
    require(routed == repairable, "unexpected Const preemption result: " + reason);
    require(mesh.router.routeTaskIsComplete(victim) && mesh.router.routeTaskIsComplete(sibling),
            "the requesting call left a Const load disconnected");
    require(net.findRouteBindingById(victim_id) < net.routes.size(),
            "the repaired branch lost its original binding");
    require(mesh.route(sibling).size() == (shared_joint ? 4 : 3) &&
                mesh.route(sibling).front().to_node == (shared_joint ? contested : peer_joint) &&
                net.findRouteBindingById(peer_id) < net.routes.size(),
            "the other load on the same root was changed");
    if (repairable)
    {
        expectPath(mesh.route(task), path);
        const auto &repaired = mesh.route(victim);
        require(repaired.size() == 3 && repaired.front().from_node == root &&
                    repaired.front().to_node == bypass && repaired.back().local == secondary_local,
                "repair did not reuse the original root and pin through its alternate JOINT");
    }

    else
        require(mesh.route(victim).size() == 4 && mesh.route(victim).front().to_node == contested,
                "the router cut a Const branch without an alternate path");

    require(mesh.router.route_stats.preempt_success == (repairable ? 1 : 0),
            "unexpected count of Const cuts");
    mesh.audit();
}
// Exercise Const preemption and a local retry after a proved replacement becomes occupied.
// Called by case91() for the free, blocked, shared and post-cut occupancy controls.

} // namespace

void case91()
{
    checkGroundingPreservesUnboundConst();
    checkConstGrounding(true);
    checkConstGrounding(false);
    checkConstGrounding(true, true);
    checkConstGrounding(true, false, true);
}
// Exercise mandatory Const reservations, synchronous repairs and restarts in one Crossbar.
// Called by runRoutingEngineRegression() for 9.1_const_repair_during_preemption.

} // namespace routing_engines
