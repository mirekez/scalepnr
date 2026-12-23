#include "Mesh.h"

namespace routing_engines
{

void case7118()
{
    Mesh mesh(10, 10);
    const Coord source{1, 3}, fork{3, 3}, trunk_sink{3, 1}, fanout_sink{5, 3};
    auto &logical_driver = mesh.cell(source, "logical_driver", {{"O", true}});
    auto &adapter = mesh.cell(source, "source_adapter", {{"I0", false}, {"O", true}},
                              false, "LUT5", 4);
    auto &first = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
    auto &second = mesh.cell(fanout_sink, "fanout_sink", {{"I0", false}});
    adapter.cell_ref->attributes["scalepnr_passthrough"] = "source";
    mesh.net(logical_driver, "O", adapter, "I0", "local_link").void_net = true;
    auto &signal = mesh.net(adapter, "O", first, "I0", "signal");
    mesh.net(adapter, "O", second, "I0", "signal");

    auto &source_tile = mesh.tile(source);
    // The logical driver occupies lane zero and feeds the adapter in lane one.
    source_tile.elements_initialized = true;
    source_tile.elements_right[fpga::ELEMENT_LUT5][1] = 1u << 0;
    const auto trunk = mesh.task(signal, adapter, first);
    auto request = mesh.task(signal, logical_driver, second);
    request.endpoints_prepared = false;
    request.fanout = true;

    const auto trunk_path = mesh.line({source, fork, trunk_sink});
    Route branch_path{trunk_path[0], trunk_path[1],
                      mesh.jump(fork, fanout_sink, anchor_node)};
    mesh.ground(branch_path, fanout_sink, anchor_node);
    mesh.finalize();
    mesh.store(trunk, trunk_path);

    std::vector<Task> displaced;
    mesh.router.fanout_stage = true;
    require(mesh.router.prepareRouteTaskEndpoints(request, false, &displaced) &&
                request.from == &adapter && request.net == &signal,
            "the Fanout did not resolve to the trunk's physical adapter output");
    require(request.fanout && displaced.empty(),
            "resolving the existing output displaced the trunk or changed the Fanout into a trunk");
    expectPath(mesh.route(trunk), trunk_path);

    require(mesh.router.routeFanoutTask(request), "the Fanout could not extend the existing trunk");
    expectPath(mesh.route(request), branch_path);
    expectPath(mesh.route(trunk), trunk_path);
    mesh.audit();
}
// Verify that resolving an existing source adapter keeps the completed trunk and its Fanout fork.
// Called by runRoutingEngineRegression() for 7.118_fanout_keeps_resolved_source_tree.

} // namespace routing_engines
