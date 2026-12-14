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

void checkBackwardStepsBeforeTakeoff(bool switch_early)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{1, 1}, sink{8, 1};
    if (switch_early)
        mesh.line({driver, {1, 2}, {1, 3}, {1, 4}, {2, 4}, {3, 4}, {4, 4}, {5, 4},
                   {6, 4}, {6, 3}, {6, 2}, {6, 1}, sink});
    else
        mesh.line({driver, {6, 6}, {7, 6}, {8, 6}, {9, 6}, {9, 5}, {9, 4}, {9, 3},
                   {9, 2}, {8, 2}, {7, 2}, {7, 3}, {7, 4}, {7, 5}, {7, 1}, sink});
    const auto shorter = mesh.line({driver, {5, 0}, {8, 0}, sink});
    mesh.finalize();

    // The direction-preferred final JUMP leads to a detour beyond the first eleven-JUMP pass.
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    const auto route = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, 512, {}, Engine::backward_join, {}, {&fixed, 1}, {},
        nullptr, {}, nullptr, {}, nullptr, driver);
    require(route.success && route.used_fixed_takeoff, "backward STEP did not reach the fixed driver");
    expectPath(route.fragments, shorter);
    mesh.audit();
}
// Check that the first backward STEP reaches a short branch before the angle-preferred long detour.
// Called by case49().
}

void case49()
{
    checkFixedTakeoffHopLimit(2, false);
    checkFixedTakeoffHopLimit(3, false);
    checkFixedTakeoffHopLimit(2, true);
    checkFixedTakeoffHopLimit(3, true);
    checkBackwardStepsBeforeTakeoff(false);
    checkBackwardStepsBeforeTakeoff(true);
}
// Exercise free and occupied Takeoff limits and the order of backward depth passes.
// Called by the routing engine harness in Run.cpp.
}
