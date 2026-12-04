#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkResolvedLocalBoundary(bool direct_join, bool foreign_relay = false)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 5}, local_tile{3, 5}, cut{4, 5}, sink_boundary{5, 5};
    const Coord retained{6, 5}, sink{7, 5}, relay{6, 6};
    constexpr int relay_dst = 41, retained_local = 150;
    const auto task = connection(mesh, source, sink);
    const auto load_local_link = [&](Coord to, int dst)
    {
        CBType::ResolvedLocal link;
        link.delta = to - local_tile;
        link.target_cb_type_id = mesh.tile(to).cb_type->type_id;
        link.target_node_type = CB_NODE_DST;
        link.target_nodes.setBit(dst);
        mesh.tile(local_tile).cb_type->local_by_local[retained_local].push_back(link);
        Wire edge;
        edge.type = Wire::WIRE_ROUTE_EDGE;
        edge.from = local_tile;
        edge.to = to;
        edge.from_node_type = CB_NODE_LOCAL;
        edge.from_node = retained_local;
        edge.to_node_type = CB_NODE_DST;
        edge.to_node = dst;
        return edge;
    };
    // Load a dedicated physical link and describe the same typed fragment for the route.
    // Called for the original arrival before the cut and the alternate bridge.
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, local_tile, output_local, landing_node, 1, true)};
    mesh.arc(local_tile, CB_NODE_DST, landing_node, CB_NODE_LOCAL, retained_local);
    Wire local_entry;
    local_entry.type = Wire::WIRE_ROUTE_EDGE;
    local_entry.from = local_entry.to = local_tile;
    local_entry.from_node_type = CB_NODE_DST;
    local_entry.from_node = landing_node;
    local_entry.to_node_type = CB_NODE_LOCAL;
    local_entry.to_node = retained_local;
    const auto original_exit = mesh.jump(cut, sink_boundary, landing_node);
    const auto retained_exit = mesh.jump(sink_boundary, retained, landing_node);
    original.insert(original.end(), {local_entry, load_local_link(cut, landing_node),
                                    original_exit, retained_exit,
                                    mesh.jump(retained, sink, landing_node)});
    mesh.ground(original, sink, landing_node);
    const auto binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original_exit.jump);
    const auto &partial = mesh.route(task);
    require(partial[3].landing_unrouted && partial[4].type == Wire::WIRE_GAP &&
                partial[4].from_node_type == CB_NODE_DST,
            "cut did not leave a GAP behind the typed LOCAL arrival");
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original_exit.jump);

    const Coord blocker_source{4, 6}, blocker_sink{4, 7};
    auto &blocker_driver = mesh.cell(blocker_source, "blocker_driver", {{"O", true}});
    auto &blocker_load = mesh.cell(blocker_sink, "blocker_sink", {{"I0", false}});
    auto &blocker_signal = mesh.net(blocker_driver, "O", blocker_load, "I0", "blocker");
    const auto blocker = mesh.task(blocker_signal, blocker_driver, blocker_load);
    const auto blocker_path = mesh.line({blocker_source, cut, blocker_sink}, output_local, input_local, 3);
    mesh.store(blocker, blocker_path);

    const auto alternate = direct_join ? load_local_link(sink_boundary, landing_node)
                                       : load_local_link(relay, relay_dst);
    const auto relay_exit = mesh.jump(relay, sink_boundary, relay_dst, landing_node, 2);
    if (foreign_relay)
    {
        const Coord neighbor_source{7, 6}, neighbor_sink{7, 7};
        auto &driver = mesh.cell(neighbor_source, "neighbor_driver", {{"O", true}});
        auto &load = mesh.cell(neighbor_sink, "neighbor_sink", {{"I0", false}});
        auto &signal = mesh.net(driver, "O", load, "I0", "neighbor");
        const auto neighbor = mesh.task(signal, driver, load);
        Route existing{mesh.pin(neighbor_source, output_local, true),
                       mesh.jump(neighbor_source, relay, output_local, relay_dst, 3, true),
                       mesh.jump(relay, neighbor_sink, relay_dst, landing_node, 3)};
        mesh.ground(existing, neighbor_sink, landing_node);
        mesh.store(neighbor, std::move(existing));
    }
    mesh.finalize();
    const bool repaired = repairNetRouteGaps(*task.net, binding, {}, 128, 20);
    const auto &route = mesh.route(task);
    if (foreign_relay)
    {
        require(!repaired, "Repair used another driver's DST on the resolved link");
        require(route[3].type == Wire::WIRE_GAP && route[3].from == local_tile &&
                    route[3].from_node_type == CB_NODE_LOCAL && route[3].from_node == retained_local &&
                    route[3].to == sink_boundary && route[3].to_node_type == CB_NODE_SRC &&
                    route[3].to_node == retained_exit.jump,
                "unsuccessful Repair lost the retained LOCAL or SRC boundary");
    }
    else
    {
        require(repaired && isRouteComplete(route), "Repair could not reopen the retained LOCAL boundary");
        const auto &opening = route[3];
        require(opening.type == Wire::WIRE_ROUTE_EDGE && opening.from == alternate.from &&
                    opening.from_node_type == CB_NODE_LOCAL && opening.from_node == retained_local &&
                    opening.to == alternate.to && opening.to_node_type == CB_NODE_DST &&
                    opening.to_node == alternate.to_node,
                "Repair did not use the resolved numeric LOCAL-to-DST link");
        Route expected{original[0], original[1], local_entry, alternate};
        if (!direct_join)
            expected.push_back(relay_exit);
        expected.insert(expected.end(), original.begin() + 5, original.end());
        expectPath(route, expected);
    }
    expectPath(mesh.route(blocker), blocker_path);
    require(mesh.tile(cut).cb.dst_busy.nodes.testBit(landing_node),
            "Repair cleared the foreign driver's DST at the cut");
    require(mesh.tile(sink_boundary).cb.dst_busy.nodes.testBit(landing_node) == repaired,
            "Repair set the sink-side DST lease without a completed bridge");
    require(mesh.tile(retained).cb.dst_busy.nodes.testBit(landing_node),
            "Repair cleared the DST owned by the shifted retained tail");
    mesh.audit();
}
// Verify that a foreign driver DST forces Repair back to the dedicated LOCAL link.
// Called by case62ResolvedLocalBoundary() for direct, relay and foreign-lease paths.

} // namespace

void case62ResolvedLocalBoundary()
{
    checkResolvedLocalBoundary(true);
    checkResolvedLocalBoundary(false);
    checkResolvedLocalBoundary(false, true);
}
// Exercise post-cut Repair at a retained LOCAL with a dedicated physical link.
// Called by runRoutingEngineRegression() for 6.2_repair_resumes_from_resolved_local.

} // namespace routing_engines
