#include "Mesh.h"

#include <algorithm>
#include <sstream>

namespace routing_engines
{

// Close a retained GAP through a typed LOCAL relay before considering a driver restart.
// Called by runRoutingEngineRegression() for 6.4_repair_retained_gap_through_local.
void case64()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, start{3, 4}, relay_tile{4, 5}, end{5, 4}, sink{6, 4};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, start, end, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, start, original[2].jump);
    mesh.tile(start).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);

    constexpr int relay = 151;
    const auto first = mesh.jump(start, relay_tile, landing_node);
    const auto second = mesh.jump(relay_tile, end, landing_node);
    auto &type = *mesh.tile(relay_tile).cb_type;
    type.dst_src[landing_node].jump.clearBit(second.jump);
    mesh.arc(relay_tile, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);
    mesh.arc(relay_tile, CB_NODE_LOCAL, relay, CB_NODE_SRC, second.jump);
    mesh.finalize();

    auto incoming = mesh.router.backwardDockingIndex(end, 5);
    const RepairIncomingSources physical_predecessors = [&](Coord at, CBNodeNameType kind, int node,
                                                            const RepairIncomingSourceVisitor &visit) {
        pnr::visitBackwardPhysicalSources(incoming, at, kind, node, visit);
    };
    struct Decisions : RouteSearchTrace
    {
        std::ostringstream events;

        // Collect Repair's selected search decisions.
        // Called by RouteRepair's tracing entry points.
        std::ostream &stream() override { return events; }

        // Keep this observer focused on decisions about the numeric bypass.
        // Called by RouteRepair::traceRepairDecision().
        void snapshot(Tile &) override {}
    } decisions;
    require(repairNetRouteGaps(*task.net, binding, {}, 64, 12, {}, {}, physical_predecessors),
            "Repair missed the LOCAL relay between two retained DSTs");

    Route expected{original[0], original[1], first, second};
    expected.insert(expected.end(), original.begin() + 3, original.end());
    const auto &repaired = mesh.route(task);
    expectPath(repaired, expected);
    require(std::ranges::any_of(repaired, [](const Wire &fragment) {
        return fragment.type == Wire::WIRE_ROUTE_EDGE && fragment.from_node_type == CB_NODE_LOCAL &&
               fragment.from_node == relay && fragment.to_node_type == CB_NODE_SRC;
    }), "repaired path did not record its LOCAL-to-SRC relay arc");
    require(mesh.tile(relay_tile).cb.local_busy.local.testBit(relay),
            "repaired path did not lease its LOCAL relay");
    const auto search_log = decisions.events.str();
    require(search_log.find("phase=source_pop") == std::string::npos,
            "Repair restarted the forward trace from the driver");
    require(search_log.find("phase=gap_relay") != std::string::npos,
            "the retained-boundary decision did not identify the LOCAL relay");
    mesh.audit();
}

} // namespace routing_engines
