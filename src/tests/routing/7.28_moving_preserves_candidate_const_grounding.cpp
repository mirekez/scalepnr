#include "Mesh.h"

namespace routing_engines
{

static void checkMovedSinkConst()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{3, 4}, rejected{4, 4}, selected{6, 4}, old{9, 4};
    const Coord peer_source{4, 6}, remote{6, 7};
    constexpr int root = 100, required = 104, occupied = 105;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}, {"I1", false}}, true);
    auto &signal = mesh.net(driver, "O", sink, "I0", "moving_data");
    auto data = mesh.task(signal, driver, sink);

    auto &constant = mesh.cell(old, "constant_zero", {{"O", true}});
    constant.cell_ref->module_ref.set(mesh.module);
    auto &ground = mesh.net(constant, "O", sink, "I1", "zero");
    ground.distributed_source = ground.route_protected = true;
    ground.distributed_one = false;
    auto &remote_load = mesh.cell(remote, "remote_load", {{"I1", false}});
    mesh.net(constant, "O", remote_load, "I1", "remote_zero");
    auto reset = mesh.task(ground, constant, sink, "I1");
    auto remote_reset = mesh.task(ground, constant, remote_load, "I1");
    auto &literal = constant.conns.front();
    literal.port_ref->is_global = true;
    literal.port_ref->designator = sink.conns[1].port_ref->designator = -1;
    remote_load.conns[0].port_ref->designator = -1;
    mesh.tech.design.GND = &rtl::Conn::fromBase(literal);
    for (Coord at : {old, rejected, selected, remote})
    {
        auto &tile = mesh.tile(at);
        tile.cb_type->constant_zero_nodes.setBit(root);
        tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I1", 3)].setBit(secondary_local);
        if (at != rejected)
            mesh.arc(at, CB_NODE_LOCAL, root, CB_NODE_LOCAL, secondary_local);
    }
    mesh.packable(rejected);
    mesh.packable(selected);

    for (int relay : {required, occupied})
    {
        mesh.arc(rejected, CB_NODE_LOCAL, root, CB_NODE_LOCAL, relay);
        mesh.arc(rejected, CB_NODE_LOCAL, relay, CB_NODE_LOCAL, secondary_local);
    }
    mesh.arc(rejected, CB_NODE_DST, landing_node, CB_NODE_LOCAL, required);
    mesh.arc(rejected, CB_NODE_LOCAL, required, CB_NODE_LOCAL, input_local);
    const auto expected = mesh.line({source, rejected, selected});

    auto &peer_driver = mesh.cell(peer_source, "peer_driver", {{"O", true}});
    auto &peer_load = mesh.cell(rejected, "peer_sink", {{"I0", false}}, false, "LUT6", 15);
    auto &peer_net = mesh.net(peer_driver, "O", peer_load, "I0", "occupied_const_relay");
    const auto peer = mesh.task(peer_net, peer_driver, peer_load);
    auto &peer_tile = mesh.tile(rejected);
    peer_tile.tile_type->pin_map.input_nodes[peer_tile.getNodeNum("LUT6", "I0", 15)].setBit(occupied);
    constexpr int peer_arrival = 45;
    Route peer_path{mesh.pin(peer_source, output_local, true),
                    mesh.jump(peer_source, rejected, output_local, peer_arrival, 1, true)};
    mesh.ground(peer_path, rejected, peer_arrival, occupied);
    mesh.finalize();
    mesh.tile(rejected).packing_input_limit = 3;
    mesh.tile(selected).packing_input_limit = 2;
    mesh.store(peer, peer_path);
    require(peer_tile.cb.local_busy.nodes.testBit(occupied) &&
                !peer_tile.cb.local_busy.nodes.testBit(required),
            "fixture must leave exactly one free Const relay");
    require(mesh.router.routeDistributedLocalTask(reset) &&
                mesh.router.routeDistributedLocalTask(remote_reset),
            "could not route the original Const inputs");

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(data, nullptr, &data, &reason);
    require(sink.coord != rejected, "Moving used the last LOCAL that connects the new Const input");
    require(complete, reason);
    require(sink.coord == selected, "Moving did not reach the next legal candidate");
    expectPath(mesh.route(data), expected);
    expectPath(mesh.route(peer), peer_path);
    require(router.routeTaskIsComplete(reset) && mesh.route(reset).front().from == selected &&
                router.routeTaskIsComplete(remote_reset) && mesh.route(remote_reset).front().from == remote, "Moving released a Const load after Grounding");
    mesh.audit();
}
// Skip an otherwise usable Grounding when its LOCAL would block the moved sink's Const path.
// Called by case728().

static void checkRehomedEndpointConst()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{3, 4}, rejected{4, 4}, selected{6, 4}, old{9, 4};
    constexpr int root = 100, relay = 104, const_pin = 124;
    for (const auto site : {rejected, selected, old})
    {
        auto &tile = mesh.tile(site);
        auto &elements = tile.tile_type->elements;
        elements.push_back({.name = "logic", .type = ELEMENT_LUT5});
        elements.push_back({.name = "endpoint", .type = ELEMENT_MUXF7});
        elements[0].elements_to_left = ELEMENT_LUT5;
        elements[0].right_blockers[0] = 1;
        elements[1].elements_to_left = ELEMENT_MUXF7;
        elements[1].left_blockers[0] = 1;
        tile.tile_type->pin_map.nodes[{"MUXF7", "S", 1}].setBit(const_pin);
        tile.tile_type->pin_map.input_nodes[tile.getNodeNum("MUXF7", "S", 1)].setBit(const_pin);
        tile.cb_type->constant_zero_nodes.setBit(root);
        if (site != rejected)
            mesh.arc(site, CB_NODE_LOCAL, root, CB_NODE_LOCAL, const_pin);
    }
    mesh.arc(rejected, CB_NODE_LOCAL, root, CB_NODE_LOCAL, relay);
    mesh.arc(rejected, CB_NODE_LOCAL, relay, CB_NODE_LOCAL, const_pin);
    mesh.arc(rejected, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);
    mesh.arc(rejected, CB_NODE_LOCAL, relay, CB_NODE_LOCAL, input_local);

    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "movable", {{"I0", false}, {"O", true}}, true);
    auto &mux = mesh.cell(old, "generated_endpoint", {{"I1", false}, {"S", false}, {"O", true}},
                          false, "MUXF7", 1);
    mux.cell_ref->attributes["scalepnr_passthrough"] = "source";
    auto &data_net = mesh.net(driver, "O", sink, "I0", "moving_data");
    auto data = mesh.task(data_net, driver, sink);
    auto &linked = mesh.net(sink, "O", mux, "I1", "local_link");
    require(linked.markDesignatorVoid(sink.conns[1].port_ref->designator),
            "fixture could not mark the local link");
    auto &constant = mesh.cell(old, "constant_zero", {{"O", true}});
    constant.cell_ref->module_ref.set(mesh.module);
    constant.tile.set(nullptr);
    auto &ground = mesh.net(constant, "O", mux, "S", "zero");
    ground.distributed_source = ground.route_protected = true;
    ground.distributed_one = false;
    auto &literal = constant.conns.front();
    literal.port_ref->is_global = true;
    literal.port_ref->designator = mux.conns[1].port_ref->designator = -1;
    mesh.tech.design.GND = &rtl::Conn::fromBase(literal);
    auto load = mesh.task(ground, constant, mux, "S");
    mux.tile.set(nullptr);
    std::string reason;
    const bool rehomed = fpga::rehomeGeneratedPassthrough(mux, &reason);
    require(rehomed && mux.pos == 1, "cannot place the original generated endpoint: " + reason);

    const auto expected = mesh.line({source, rejected, selected});
    mesh.finalize();
    mesh.tile(rejected).packing_input_limit = 3;
    mesh.tile(selected).packing_input_limit = 3;
    require(mesh.router.routeDistributedLocalTask(load), "cannot route the original generated Const load");

    mesh.router.moving_stage = true;
    const bool complete = mesh.router.moveSinkAndReconnect(data, nullptr, &data, &reason);
    require(complete, reason);
    require(sink.coord == selected && mux.coord == selected,
            "Moving accepted the site with a blocked generated Const load");
    expectPath(mesh.route(data), expected);
    require(mesh.router.routeTaskIsComplete(load) && mesh.route(load).front().from == selected,
            "the moved generated Const load is incomplete");
    mesh.audit();
}
// Reject Grounding that blocks a Const input on a rehomed passthrough.
// Called by case728().

void case728()
{
    checkMovedSinkConst();
    checkRehomedEndpointConst();
}
// Check Const Grounding for both the moved sink and an attached generated endpoint.
// Called by runRoutingEngineRegression() for 7.28_moving_preserves_candidate_const_grounding.

} // namespace routing_engines
