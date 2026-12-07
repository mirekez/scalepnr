#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkSinkWindow(int relay_y, bool reachable)
{
    using namespace fpga;
    Mesh mesh(18, 20);
    constexpr Coord source{8, 5}, anchor{8, 6}, sink{8, 10};
    const Coord first_relay{8, relay_y}, second_relay{7, relay_y};
    constexpr Coord last_relay{7, 10};
    const auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, anchor, first_relay, second_relay, last_relay, sink});
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 16);
    size_t work = 128;
    auto proof = pnr::fastSearchToGroundingAnchor(mesh.tile(anchor), expected[1].dst, {},
        target, NodeMask{0, 1} << input_local, 4, 16, false,
        packedInputJointReservations(target, task.to, task.to_port), &index,
        false, false, &work);
    require(proof.success == reachable,
            reachable ? "Grounding rejected a relay inside the sink window"
                      : "Grounding reached a relay outside both endpoint windows");
    if (!reachable)
        return;

    Route route{expected[0], expected[1]};
    route.insert(route.end(), proof.fragments.begin(), proof.fragments.end());
    expectPath(route, expected);
    mesh.store(task, std::move(route));
    mesh.audit();
}
// Check the four-JUMP return from the forward DST with the relay inside or outside the sink window.
// Called by case320() for the free route and the overshoot control.

} // namespace

void case320()
{
    checkSinkWindow(12, true);
    checkSinkWindow(16, false);
}
// Verify the direction switch preserves a legal return near the sink without expanding the sink window.
// Called by runRoutingEngineRegression() for 3.20_reverse_grounding_keeps_sink_window.

} // namespace routing_engines
