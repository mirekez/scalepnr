#include "Mesh.h"

namespace routing_engines
{
namespace
{
void checkFixedTakeoffHopLimit(size_t hop_limit, bool occupied_takeoff)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{1, 4}, detour{7, 4}, landing{4, 4}, sink{8, 4};
    const auto expected = mesh.line({driver, detour, landing, sink});
    std::optional<Transit> incumbent;
    if (occupied_takeoff)
        incumbent = occupyJump(mesh, expected[1]);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    pnr::FixedTakeoffPreemptionProbe approve_takeoff;
    if (occupied_takeoff)
        approve_takeoff = [&](const Wire &first, bool)
        {
            return first.from == driver && first.to == detour && first.jump == expected[1].jump;
        };
    // Let the search preview the known occupied first JUMP while the incumbent stays leased.
    // Called by the fixed Takeoff probe in TraceRouteBackward::tryForwardJoin().
    const auto route = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, 256, {}, Engine::moving_trunk, {}, {&fixed, 1}, approve_takeoff,
        nullptr, {}, nullptr, {}, nullptr, driver, {}, 256, hop_limit);
    if (hop_limit == 2)
    {
        require(!route.success && route.fragments.empty(),
                occupied_takeoff ? "occupied Takeoff exceeded the backward hop limit"
                                 : "free Takeoff exceeded the backward hop limit");
    }
    else
    {
        require(route.success && route.used_fixed_takeoff, "the exact three-JUMP path was not found");
        require(route.takeoff_needs_preemption == occupied_takeoff, "the Takeoff lease was misclassified");
        expectPath(route.fragments, expected);
    }
    if (incumbent)
        expectPath(mesh.route(incumbent->task), incumbent->original);
    mesh.audit();
}
// Check the same reverse landing under two total hop allowances and two lease states.
// Called by case49().
}

void case49()
{
    checkFixedTakeoffHopLimit(2, false);
    checkFixedTakeoffHopLimit(3, false);
    checkFixedTakeoffHopLimit(2, true);
    checkFixedTakeoffHopLimit(3, true);
}
// Exercise free and occupied Takeoff across a direction switch with a fixed hop limit.
// Called by the routing engine harness in Run.cpp.
}
