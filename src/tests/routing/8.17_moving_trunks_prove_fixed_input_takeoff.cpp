#include "Mesh.h"

namespace routing_engines
{

void case817()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 3}, landing{4, 3}, approach{6, 4}, sink{8, 4};
    auto &input = mesh.cell(source, "edge_input", {{"O", true}}, false, "IBUF", 0);
    auto &load = mesh.cell(sink, "receiver", {{"I0", false}}, true);
    input.outline.fixed = load.outline.fixed = true;
    auto &edge = mesh.tile(source);
    edge.type = Tile::TILE_IO;
    edge.tile_type->type = Tile::TILE_IO;
    edge.tile_type->pin_map.rememberResourcePinName(TILE_PIN_OUTPUT, 0, "I");
    edge.tile_type->pin_map.output_nodes[0].setBit(output_local);
    auto &net = mesh.net(input, "O", load, "I0", "edge_trunk");
    auto task = mesh.task(net, input, load);
    const Route expected = mesh.line({source, landing, approach, sink});
    mesh.finalize();

    auto &router = mesh.router;
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(work(Engine::moving_trunk) > before && router.routeTaskIsComplete(task),
            "Moving Trunks did not prove the fixed input's Takeoff from Grounding");
    require(input.coord == source && load.coord == sink && input.pos == 0,
            "the backward wire search changed a fixed placement");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Require backward trunk routing to use the mapped Takeoff of an immovable input buffer.
// Called by runRoutingEngineRegression() for 8.17_moving_trunks_prove_fixed_input_takeoff.

} // namespace routing_engines
