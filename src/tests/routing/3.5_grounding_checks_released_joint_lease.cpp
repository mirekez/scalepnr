#include "Mesh.h"
#include "FastSearch.h"

#include <algorithm>

namespace routing_engines
{

void case35()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, relay{5, 2}, sink{8, 4};
    constexpr int landing_joint = 56, terminal_joint = 41;
    auto task = connection(mesh, source, sink);
    Route proposed{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, landing_node, 0, true),
                   mesh.jump(relay, sink, landing_node, landing_node, 2)};
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, landing_joint);
    mesh.arc(sink, CB_NODE_JOINT, landing_joint, CB_NODE_JOINT, terminal_joint);
    mesh.arc(sink, CB_NODE_JOINT, terminal_joint, CB_NODE_LOCAL, input_local);
    proposed.push_back(mesh.pin(sink, input_local, false));
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto trace = [&](const NodeMask &reserved)
    {
        return pnr::traceBackwardToTakeoff(target, pins, source, index, {}, {},
            nullptr, nullptr, 256, {}, Engine::trace_backward, {}, {&fixed, 1}, {}, nullptr, reserved);
    };
    // Trace Grounding and Takeoff with the supplied packed-input reservations.
    // Called for the leased, reserved, and available compact entries.
    const auto requester_reservations =
        packedInputJointReservations(target, task.to, task.to_port);
    const auto free_state = target.cb;
    target.cb.joint_busy.nodes.setBit(landing_joint);
    pnr::markJointDstDeadend(target, terminal_joint, &index, nullptr, &requester_reservations);
    require(target.cb.joint_dst_deadend.nodes.testBit(terminal_joint),
            "the busy predecessor did not learn a reverse JOINT deadend");
    require(!trace(requester_reservations).success, "compact Grounding used a leased predecessor");
    target.cb.restoreLeases(free_state);
    require(target.cb.joint_dst_deadend.nodes.testBit(terminal_joint),
            "lease release unexpectedly cleared the learned mark");

    NodeMask reserved = requester_reservations;
    reserved.setBit(terminal_joint);
    require(!trace(reserved).success, "compact Grounding used a JOINT reserved for another input");
    const auto result = trace(requester_reservations);
    require(result.success, "a learned JOINT mark hid a free compact Grounding");
    expectPath(result.fragments, proposed);
    require(std::ranges::any_of(result.fragments, [&](const Wire &wire)
        {
            return wire.from == sink && wire.joint == terminal_joint &&
                   wire.joint2 == landing_joint;
        }), "the restored path did not use both compact Grounding JOINTs");
    std::string reason;
    const bool completed = mesh.router.routeWithDriverMoving(
        task, nullptr, &reason, nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(completed && mesh.router.routeTaskIsComplete(task), reason);
    expectPath(mesh.route(task), proposed);
    require(target.cb.joint_dst_deadend.nodes.testBit(terminal_joint),
            "the compact proof removed the learned mark");
    mesh.audit();
}

// Recover the compact Grounding after its predecessor lease is released.
// Called by runRoutingEngineRegression() for 3.5_grounding_checks_released_joint_lease.

} // namespace routing_engines
