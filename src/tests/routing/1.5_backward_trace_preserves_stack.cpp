#include "Mesh.h"

namespace routing_engines
{

// Check that physical reverse traversal unwinds before reaching the thread stack boundary.
// Called by runRoutingEngineRegression() for 1.5_backward_trace_preserves_stack.
// Each corridor Tile needs its own resolved JUMP, so a node mask cannot replace the loop.
void case15()
{
    using namespace fpga;
    constexpr int width = 1120;
    Mesh mesh(width, 1);
    constexpr Coord sink{width - 4, 0}, driver{width - 3, 0}, source_hint{4, 0};
    constexpr int corridor_dst = 95;
    auto task = connection(mesh, driver, sink);
    for (int x = 9; x < sink.x; ++x)
        mesh.jump({x, 0}, {x + 1, 0}, corridor_dst,
                  x + 1 == sink.x ? anchor_node : corridor_dst);
    const auto expected = mesh.line({driver, sink});
    mesh.finalize();

    auto incoming = pnr::buildBackwardResolveIndex(mesh.device, sink, width);
    // Accept only the mapped driver output on the short branch.
    // Called by visitBackwardTraceToTakeoff() at each physical Takeoff candidate.
    const auto probe = [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == driver && src == expected[1].jump;
    };
    auto result = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
                                            source_hint, incoming, probe);
    require(result.expanded > 1, "the Backward trace did not explore the first corridor");
    require(result.success, "the Backward trace failed to resume at the shorter Takeoff");
    expectPath(result.fragments, expected);
    mesh.store(task, std::move(result.fragments));
    mesh.audit();
}

} // namespace routing_engines
