#include "Mesh.h"
#include "FastSearch.h"

#include <algorithm>

namespace routing_engines
{
void case8193()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord source{1, 3}, departure{6, 3}, sink{7, 3};
    constexpr Coord owner_source{6, 7}, rejoin{8, 3}, owner_sink{9, 3};
    constexpr int owner_dst = 91, sink_dst = 92, rejoin_dst = 93, request_dst = 94;
    constexpr int ingress_joint = 56, marked_joint = 41, terminal_joint = 18;
    auto request = connection(mesh, source, sink);
    const auto incumbent = connection(mesh, owner_source, owner_sink);
    const auto takeoff = mesh.jump(source, departure, output_local, request_dst, 0, true);
    const auto owner_takeoff = mesh.jump(owner_source, departure, output_local, owner_dst, 0, true);
    const auto contested = mesh.jump(departure, sink, owner_dst, sink_dst);
    mesh.arc(departure, CB_NODE_DST, request_dst, CB_NODE_SRC, contested.jump);
    mesh.arc(sink, CB_NODE_DST, sink_dst, CB_NODE_JOINT, ingress_joint);
    mesh.arc(sink, CB_NODE_JOINT, ingress_joint, CB_NODE_JOINT, marked_joint);
    mesh.arc(sink, CB_NODE_JOINT, marked_joint, CB_NODE_JOINT, terminal_joint);
    mesh.arc(sink, CB_NODE_JOINT, terminal_joint, CB_NODE_LOCAL, input_local);
    const auto tail = mesh.jump(rejoin, owner_sink, rejoin_dst);
    Route original{mesh.pin(owner_source, output_local, true), owner_takeoff, contested,
                   mesh.jump(sink, rejoin, sink_dst, rejoin_dst), tail};
    mesh.ground(original, owner_sink, anchor_node);
    Route bypass{original.front(), owner_takeoff, mesh.jump(departure, {6, 4}, owner_dst),
                 mesh.jump({6, 4}, {7, 4}, anchor_node),
                 mesh.jump({7, 4}, rejoin, anchor_node, rejoin_dst), tail};
    mesh.ground(bypass, owner_sink, anchor_node);
    mesh.finalize();
    mesh.store(incumbent, original);
    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const auto free_joints = target.cb.joint_busy.nodes;
    target.cb.joint_busy.nodes.setBit(ingress_joint);
    const auto reservations = packedInputJointReservations(target, request.to, request.to_port);
    pnr::markJointDstDeadend(target, marked_joint, &index, nullptr, &reservations);
    target.cb.joint_busy.nodes = free_joints;
    require(target.cb.joint_dst_deadend.nodes.testBit(marked_joint),
            "the predecessor lease did not produce the recorded JOINT mark");
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    pnr::RouteDesign::MovedRouteConnections affected;
    Route placement;
    std::string reason;
    size_t work_left = full_search_states_per_hop;
    const bool connected = router.driverMoving(request, &reason, nullptr, nullptr, nullptr, affected,
        false, pnr::RouteDesign::DriverPlacementSearch::held_endpoints, placement, &work_left);
    require(active.finish(connected), reason);
    const auto &path = mesh.route(request);
    require(path.size() == 8 && path[1].jump == takeoff.jump &&
            path[2].jump == contested.jump && path[2].dst == sink_dst,
            "the requester did not use the expected paired JUMP and typed Landing");
    require(std::ranges::any_of(path, [](const Wire &fragment)
    {
        return fragment.from_node_type == CB_NODE_JOINT && fragment.from_node == marked_joint &&
               fragment.to_node_type == CB_NODE_JOINT && fragment.to_node == terminal_joint;
    }), "the proof did not pass through the marked JOINT");
    // Check for the physical arc after the learned mark.
    // Called by the path assertion in case8193().
    expectPath(mesh.route(incumbent), bypass);
    require(request.from->coord == source && request.to->coord == sink &&
            target.cb.joint_dst_deadend.nodes.testBit(marked_joint),
            "the proof changed either endpoint or removed the learned mark");
    mesh.audit();
}
// Replace an occupied final JUMP using the chain through a persistent JOINT mark.
// Called by runRoutingEngineRegression() for 8.193_moving_checks_marked_joint_at_occupied_landing.
}
