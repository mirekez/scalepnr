#include "Mesh.h"
#include "RouteMoving.h"

namespace routing_engines
{

// Check whether Moving keeps a colocated mux with the register it drives.
// Used by case83() for both the fabric-input and mandatory packing topologies.
static void checkRegisterCluster(bool mandatory)
{
    using namespace fpga;
    Mesh mesh;
    const Coord site{4, 4};
    auto &tile = mesh.tile(site);
    auto &elements = tile.tile_type->elements;
    elements.push_back({.name = "mux", .type = ELEMENT_MUXF8});
    elements.push_back({.name = "register", .type = ELEMENT_FD});
    if (mandatory)
    {
        elements[elements.size() - 2].right_blockers[0] = 1;
        elements.back().left_blockers[0] = 1;
    }

    auto &driver = mesh.cell(site, "driver", {{"O", true}}, false, "MUXF8", 2);
    auto &sink = mesh.cell(site, "sink", {{"D", false}}, false, "FDRE", 0);
    mesh.net(driver, "O", sink, "D", "data");
    tile.invalidatePlacementCaches();
    const auto sink_cluster = pnr::route_detail::strictMoveCluster(&sink);
    const auto driver_cluster = pnr::route_detail::strictMoveCluster(&driver);
    require(std::ranges::count(sink_cluster, &driver) == int(mandatory) &&
                std::ranges::count(driver_cluster, &sink) == int(mandatory),
            "Moving grouped a mux and register differently from their packing dependency");
}

// Move a blocked sink to the first packable Grounding and repair its transit victim.
// Used by runRoutingEngineRegression() for 8.3_moving_trunks_move_grounding_preemption.
void case83()
{
    using namespace fpga;
    checkRegisterCluster(false);
    checkRegisterCluster(true);
    Mesh mesh;
    const Coord old_driver{1, 4}, new_driver{2, 4}, relay{4, 4};
    const Coord old_sink{7, 4}, bad_sink{8, 4}, new_sink{8, 5}, farther_sink{9, 4};
    auto &driver = mesh.cell(old_driver, "driver", {{"O", true}}, true);
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}, {"I1", false}}, true);
    mesh.packable(new_driver);
    mesh.packable(bad_sink);
    mesh.packable(new_sink);
    mesh.packable(farther_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "trunk");
    auto task = mesh.task(net, driver, sink);

    constexpr int root = 100;
    auto &constant = mesh.cell(old_sink, "constant", {{"O", true}});
    auto &const_net = mesh.net(constant, "O", sink, "I1", "VCC_NET");
    auto const_input = mesh.task(const_net, constant, sink, "I1");
    const_net.distributed_source = const_net.distributed_one = const_net.route_protected = true;
    Referable<rtl::Port> literal_port;
    literal_port.name = "one";
    literal_port.type = rtl::Port::PORT_OUT;
    literal_port.is_global = true;
    literal_port.designator = -2;
    Referable<rtl::Conn> literal;
    literal.port_ref.set(&literal_port);
    literal.inst_ref.set(&mesh.tech.design.top);
    sink.conns[1].port_ref->designator = -2;
    sink.conns[1].set(&literal);
    mesh.tech.design.VCC = &literal;
    for (const auto coord : {old_sink, bad_sink, new_sink, farther_sink})
    {
        auto &tile = mesh.tile(coord);
        tile.cb_type->constant_one_nodes.setBit(root);
        tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I0", 3)] =
            NodeMask{0, 1} << input_local;
        tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I1", 3)] =
            NodeMask{0, 1} << secondary_local;
    }

    for (const auto coord : {old_sink, new_sink, farther_sink})
        mesh.arc(coord, CB_NODE_LOCAL, root, CB_NODE_LOCAL, secondary_local);

    mesh.arc(old_sink, CB_NODE_DST, background_dst, CB_NODE_LOCAL, input_local);
    mesh.line({new_driver, relay, bad_sink});
    const auto proposed = mesh.line({new_driver, relay, new_sink});
    const auto victim = occupyJump(mesh, proposed[2], true);
    mesh.line({new_driver, {5, 4}, farther_sink});
    mesh.finalize();
    // Leave one data input slot beside the protected background in each trial Tile.
    for (const auto coord : {old_sink, bad_sink, new_sink, farther_sink})
        mesh.tile(coord).packing_input_limit = 2;
    require(mesh.router.routeDistributedLocalTask(const_input),
            "could not route the old sink's Const input");
    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const auto before = work(Engine::moving_trunk);
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(sink.coord == new_sink && driver.coord == new_driver,
            "the trunk did not use the nearest Grounding and its traced driver placement");
    require(work(Engine::moving_trunk) > before,
            "no backward trace ran from the selected Grounding");
    expectPath(mesh.route(task), proposed);
    expectPath(mesh.route(victim.task), victim.bypass);
    require(mesh.router.routeTaskIsComplete(const_input) &&
                mesh.route(const_input).back().from == new_sink &&
                !mesh.tile(old_sink).isPinNodeLeased(secondary_local),
            "the moved sink's Const input was not reconnected in the same call");
    require(mesh.router.route_stats.preempt_success == 1 &&
                mesh.router.pending_route_todo.empty(),
            "Grounding did not cut and repair the transit route in the same call");
    mesh.audit();
}

} // namespace routing_engines
