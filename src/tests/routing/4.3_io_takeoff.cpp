#include "Mesh.h"

namespace routing_engines
{

// Finish a fixed I/O sink's traced suffix by docking forward from a fixed driver.
// Used by runRoutingEngineRegression() for 4.3_docking_driver_io.
void case43()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 5}, relay{3, 5}, anchor{6, 5}, io{9, 5};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(io, "io_sink", {{"I", false}}, false, "OBUF", 0);
    driver.outline.fixed = sink.outline.fixed = true;
    mesh.tile(io).type = Tile::TILE_IO;
    mesh.tile(io).tile_type->type = Tile::TILE_IO;
    mesh.tile(io).tile_type->pin_map.nodes[{"OBUF", "I", 0}].setBit(input_local);
    auto &net = mesh.net(driver, "O", sink, "I", "io_signal");
    auto task = mesh.task(net, driver, sink, "I");
    const auto proposed = mesh.line({source, relay, anchor, io});
    mesh.tile(relay).cb_type->dst_src[landing_node].nodes.clearBit(proposed[2].jump);
    mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 306);
    mesh.arc(relay, CB_NODE_LOCAL, 306, CB_NODE_LOCAL, 307);
    mesh.arc(relay, CB_NODE_LOCAL, 307, CB_NODE_SRC, proposed[2].jump);
    mesh.finalize();
    const auto backwards_before = work(Engine::moving_trunk);
    const auto docking_before = work(Engine::forward_join);
    std::string reason;
    const bool routed = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(routed, reason);
    const auto &path = mesh.route(task);
    expectPath(path, proposed);
    require(driver.coord == source && sink.coord == io &&
                path.back().endpoint().resource == io &&
                path.back().endpoint().pin_dir == TILE_PIN_INPUT,
            "driver RouteEndpoints failed to bind the mapped I/O input at its fixed position");
    require(work(Engine::moving_trunk) - backwards_before == 2 &&
                work(Engine::forward_join) > docking_before,
            "the I/O suffix did not enter driver RouteEndpoints at the five-Tile anchor");
    mesh.audit();
}

} // namespace routing_engines
