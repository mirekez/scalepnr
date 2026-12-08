#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkIngress(bool incoming, bool busy)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{3, 4}, sink{7, 4};
    constexpr int arrival = 81, relay_local = 131, first_joint = 70;
    auto task = connection(mesh, source, sink);
    int source_exit = -1;
    if (incoming)
        source_exit = mesh.jump(source, sink, output_local, arrival, 0, true).jump;
    mesh.arc(sink, CB_NODE_DST, arrival, CB_NODE_LOCAL, relay_local);
    mesh.arc(sink, CB_NODE_LOCAL, relay_local, CB_NODE_JOINT, first_joint);
    for (int joint = 100; joint < 1300; ++joint)
    {
        mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    if (busy)
        mesh.tile(sink).cb.dst_busy.nodes.setBit(arrival);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const auto trace = pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == source_exit;
        }, {}, nullptr, nullptr);
    const bool usable_ingress = incoming && !busy;
    require(trace.success == usable_ingress, "the terminal walk used the wrong physical ingress");
    require(trace.expansions_used < 20, "unusable ingress spent " +
                                        std::to_string(trace.expansions_used) + " Grounding states");
    if (usable_ingress)
    {
        Route routed{mesh.pin(source, output_local, true)};
        routed.insert(routed.end(), trace.fragments.begin(), trace.fragments.end());
        mesh.store(task, std::move(routed));
        mesh.audit();
    }
}
// Check one typed Grounding with an absent, occupied or usable physical ingress.
// Called by case12UnusableIngress() for the three ingress states.
// Each JOINT adds a distinct typed path that the disconnected cases must skip.

void checkDedicatedLocalIngress(bool incoming)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{3, 4}, relay{6, 4}, sink{7, 4};
    constexpr int arrival = 81, exit_local = 131, first_joint = 70, lanes = 4, layers = 5;
    auto task = connection(mesh, source, sink);
    int source_exit = -1;
    if (incoming)
        source_exit = mesh.jump(source, relay, output_local, arrival, 0, true).jump;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(relay, CB_NODE_DST, arrival, CB_NODE_JOINT, first_joint + lane);
        for (int layer = 1; layer < layers; ++layer)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.arc(relay, CB_NODE_JOINT, first_joint + (layer - 1) * lanes + previous,
                         CB_NODE_JOINT, first_joint + layer * lanes + lane);
        mesh.arc(relay, CB_NODE_JOINT, first_joint + (layers - 1) * lanes + lane,
                 CB_NODE_LOCAL, exit_local);
    }
    CBType::ResolvedLocal link;
    link.delta = sink - relay;
    link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
    link.target_node_type = CB_NODE_LOCAL;
    link.target_nodes.setBit(input_local);
    mesh.tile(relay).cb_type->local_by_local[exit_local].push_back(link);
    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const auto trace = pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == source_exit;
        }, {}, nullptr, nullptr);
    require(trace.success == incoming, "the trace used the wrong side of the dedicated LOCAL");
    require(trace.expansions_used < 65, "a dedicated LOCAL spent " +
                                        std::to_string(trace.expansions_used) + " states without an ingress");
    if (incoming)
    {
        Route routed{mesh.pin(source, output_local, true)};
        routed.insert(routed.end(), trace.fragments.begin(), trace.fragments.end());
        mesh.store(task, std::move(routed));
        mesh.audit();
    }
}
// Check a resolved LOCAL arriving from a Crossbar whose shared typed paths may lack a physical ingress.
// Called by case12UnusableIngress() with and without the incoming JUMP on the other Crossbar.

} // namespace

void case12UnusableIngress()
{
    checkIngress(false, false);
    checkIngress(true, true);
    checkIngress(true, false);
    checkDedicatedLocalIngress(false);
    checkDedicatedLocalIngress(true);
}
// Check that the terminal filter saves work and keeps a reachable typed route.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_skips_unusable_ingress.

} // namespace routing_engines
