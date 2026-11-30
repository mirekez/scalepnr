#include "Mesh.h"

namespace routing_engines
{

void case46()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, relay{5, 4}, sink{8, 4};
    const auto accepted = mesh.line({source, relay, sink});
    constexpr int dead_ingresses = 4;
    for (int i = 0; i < dead_ingresses; ++i)
    {
        const int ingress = 2 + i;
        const int landing = 34 + i;
        mesh.jump(relay, sink, landing, ingress, i + 1);
        mesh.arc(sink, CB_NODE_DST, ingress, CB_NODE_LOCAL, input_local);
    }

    constexpr int first_joint = 40, last_joint = 48;
    for (int joint = first_joint; joint <= last_joint; ++joint)
    {
        mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, joint);
        for (int next = first_joint; next <= last_joint; ++next)
            if (next != joint)
                mesh.arc(source, CB_NODE_JOINT, joint, CB_NODE_JOINT, next);
    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::docking_forward);
    const auto result = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, source, index, {}, {},
        nullptr, nullptr, 128, {}, Engine::trace_backward, {}, {&fixed, 1});
    require(result.success && result.used_fixed_takeoff && result.source_tile == fixed.tile,
            "disconnected reverse anchors exhausted fixed-driver Docking");
    require(work(Engine::docking_forward) - before < 32 && result.expanded > 2,
            "Docking ran on an unreachable reverse anchor");
    expectPath(result.fragments, accepted);
    mesh.audit();
}
// Verify that disconnected reverse anchors leave enough work to reach the real Takeoff.
// Called by runRoutingEngineRegression() for 4.6_fixed_takeoff_skips_disconnected_anchors.
// Each synthetic jump and JOINT arc belongs to a distinct Crossbar row and resolves independently.

} // namespace routing_engines
