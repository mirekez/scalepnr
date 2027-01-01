#include "Mesh.h"

namespace routing_engines
{

// Finish the fixed driver Takeoff through a physical JUMP longer than the direction-switch distance.
// Called by runRoutingEngineRegression() for 4.8_fixed_takeoff_follows_long_direct_jump.
void case48()
{
    using namespace fpga;
    Mesh mesh(24, 16);
    constexpr Coord source{6, 3}, relay{6, 10}, sink{12, 10};
    const auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, relay, sink});
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    // Trace Landing toward the mapped driver with no placement candidates.
    // Called by case48() for the valid output LOCAL and an unrelated output LOCAL.
    const auto search = [&](int local)
    {
        const pnr::FixedDriverTakeoff fixed[]{ {&mesh.tile(source), NodeMask{0, 1} << local} };
        return pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
            source, index, [](Tile &, int, pnr::BackwardTakeoffChoice &) { return false; },
            {}, nullptr, nullptr, 2000, [](Tile &) { return false; }, Engine::moving_trunk,
            {}, fixed, {}, nullptr, {}, nullptr, {}, nullptr, source);
    };
    require(!search(output_local + 1).success, "an unrelated output LOCAL completed the fixed Takeoff");
    auto routed = search(output_local);
    require(routed.success && routed.used_fixed_takeoff,
            "Backward skipped the mapped driver's direct JUMP beyond the direction-switch distance");
    routed.fragments.insert(routed.fragments.begin(), expected.front());
    mesh.store(task, std::move(routed.fragments));
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

} // namespace routing_engines
