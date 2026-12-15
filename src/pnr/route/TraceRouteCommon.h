#include "RouteEndpoints.h"
#include "LocalSearch.h"
#pragma once

#include "Device.h"

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

namespace pnr
{

namespace route_detail
{
// Expansion allowance for an angle-guided fixed-position trace.
inline constexpr std::size_t fixed_trace_budget = 200;
// States per hop in a bounded full Grounding or Takeoff search.
inline constexpr std::size_t full_search_states_per_hop = 10 * fixed_trace_budget;
// Search states available before the full Moving placement pass.
inline constexpr std::size_t initial_moving_placement_states = 2 * full_search_states_per_hop;
// States for a Moving trace or a Moving Trunks proof shared by several bindings.
inline constexpr std::size_t moving_trace_budget = 32768;
// Physical JUMPs allowed in the first placement scan.
inline constexpr std::size_t initial_moving_placement_hops = 8;
}

struct RoutePlacementBounds
{
    fpga::Coord minimum;
    fpga::Coord maximum;

    bool narrow(fpga::Coord start, fpga::Coord from, fpga::Coord to,
                int overshoot = route_overshoot_tiles)
    {
        const auto narrow_axis = [overshoot](int root, int departure, int landing,
                                                 int &lower, int &upper)
        {
            if (landing > std::min(root, departure) + overshoot)
                lower = std::max(lower, landing - overshoot);
            if (landing < std::max(root, departure) - overshoot)
                upper = std::min(upper, landing + overshoot);
            return lower <= upper;
        };
        return narrow_axis(start.x, from.x, to.x, minimum.x, maximum.x) &&
               narrow_axis(start.y, from.y, to.y, minimum.y, maximum.y);
    }
    // Restrict endpoint placement coordinates to the corridor of the traced JUMP.
    // Called by TraceRouteForward::run(), TraceRouteForward::next(), TraceRouteBackward::next() and TraceRouteBackward::tryBlockedTakeoff().

    bool contains(fpga::Coord tile) const
    {
        return minimum.x <= tile.x && tile.x <= maximum.x &&
               minimum.y <= tile.y && tile.y <= maximum.y;
    }
    // Check whether this endpoint Tile is compatible with the traced path.
    // Called by forward Grounding and backward Takeoff probes.
};
// Carry the possible endpoint coordinates down a recursive placement search.
// Used by TraceRouteForward and TraceRouteBackward during Moving.

// Placement invalidates both reservation maps; a remote LOCAL arrival may reach a tile before any DST placement probe has initialized those maps.
// Called by RouteEndpoints::TerminalSearch::consider(), RouteEndpoints::blocksReservedTransit(),
// RouteEndpoints::canEnterReservedLocal(), RouteEndpoints::visitLeasedIngress(), ForwardJoinSearch::next(),
// RouteDiagnostic::local(), TraceRouteBackward::next(), TraceRouteForward::next() and routeBackwardToTakeoff().
inline bool inputLocalReserved(fpga::Tile &tile, int node)
{
    if (!tile.input_joint_reservations_initialized)
        fpga::packedInputJointReservations(tile);
    return tile.input_local_reservations.contains(node);
}

inline bool inputJointReserved(fpga::Tile &tile, int node)
{
    if (!tile.input_joint_reservations_initialized)
        fpga::packedInputJointReservations(tile);
    return std::ranges::any_of(tile.input_joint_reservations, [&](const auto &reservation)
    {
        return reservation.second.testBit(node);
    });
}
// Detect a mandatory JOINT for a packed input before a transit hop leases it.
// Called by TraceRouteForward::next() and TraceRouteBackward::next().
// Multiple packed inputs own separate masks and any one can reserve this JOINT.

// Check that the SRC, DST and bridge JOINTs permit this physical jump.
// Called by TraceRouteBackward::next(), canLeaseJump(), reverseFastSearchToAnchor(), dumpBackwardTerminalReport() and routeBackwardToTakeoff().
inline bool canUsePhysicalJump(const fpga::CBState &cb, int dst, int src,
                               int joint, int joint2,
                               bool allow_existing_dst = false)
{
    if (cb.src_busy.nodes.testBit(src))
    {
        return false;
    }

    if (!allow_existing_dst && cb.dst_busy.nodes.testBit(dst))
    {
        return false;
    }

    if ((joint >= 0 && cb.joint_busy.nodes.testBit(joint)) ||
        (joint2 >= 0 && cb.joint_busy.nodes.testBit(joint2)))
    {
        return false;
    }

    return true;
}

// Test whether this jump may be leased under the requested DST-sharing rule.
// No in-tree callers.
inline bool canLeaseJump(const fpga::CBState &cb, int dst, int src, int joint,
                         int joint2, bool allow_existing_dst = false)
{
    return canUsePhysicalJump(cb, dst, src, joint, joint2, allow_existing_dst);
}

// Select exact JOINTs before a Takeoff or transit jump to an SRC.
// Called by dumpBackwardTerminalReport(), routeBackwardToTakeoff() and selectPreferredJointToSrc().
inline int selectJointToSrc(const fpga::Tile &tile,
                            fpga::CBNodeNameType from_type, int from_node,
                            int src, int *joint2, bool free_joints_only = false)
{
    if (!tile.cb_type)
    {
        return -2;
    }

    int joint = -1;
    if (joint2)
    {
        *joint2 = -1;
    }

    if (from_type == fpga::CB_NODE_LOCAL)
    {
        const auto path = localSearch(*tile.cb_type, LocalSearchDirection::output,
            from_node, src, free_joints_only ? tile.cb.joint_busy.nodes : NodeMask{});
        if (path && joint2)
            *joint2 = path->joint2;
        return path ? path->joint : -2;
    }

    tile.cb_type->ensureDerivedMasks();
    // Free placement growth must exhaust alternate joints before asking for a
    // transit cut; the topology-only selector can return an occupied first
    // joint.
    if (free_joints_only && from_type == fpga::CB_NODE_DST)
    {
        if (tile.cb_type->dst_src.get(from_node).nodes.testBit(src))
            return -1;
        const NodeMask ends =
            tile.cb_type->src_reachable_joints.get(src).nodes &
            ~tile.cb.joint_busy.nodes;
        if (ends == NodeMask{})
            return -2;
        const NodeMask starts = tile.cb_type->dst_joint.get(from_node).nodes &
                                ~tile.cb.joint_busy.nodes;
        joint = (starts & ends).firstSetBit();
        if (joint >= 0)
            return joint;
        starts.for_each_set_bit(
            [&](int first)
            {
                joint = (tile.cb_type->joint_joint.get(first).nodes & ends)
                            .firstSetBit();
                if (joint < 0)
                    return false;
                if (joint2)
                    *joint2 = first;
                return true;
            });
        return joint >= 0 ? joint : -2;
    }

    if (from_type == fpga::CB_NODE_DST)
    {
        return tile.cb_type->canJump(from_node, src, src, joint, joint2) ? joint
                                                                         : -2;
    }

    if (tile.cb_type->joint_src.get(from_node).nodes.testBit(src))
    {
        return -1;
    }

    NodeMask joints_to_src = tile.cb_type->src_reachable_joints.get(src).nodes;
    joint = (tile.cb_type->joint_joint.get(from_node).nodes & joints_to_src)
                .firstSetBit();
    return joint >= 0 ? joint : -2;
}

inline int selectPreferredJointToSrc(const fpga::Tile &tile, fpga::CBNodeNameType type,
                                     int node, int src, int &joint2, bool allow_occupied)
{
    const int joint = selectJointToSrc(tile, type, node, src, &joint2);
    const auto &busy = tile.cb.joint_busy.nodes;
    if (joint < 0 || (!busy.testBit(joint) && !busy.testBit(joint2)))
        return joint;

    const int occupied_joint2 = joint2;
    const int alternate = selectJointToSrc(tile, type, node, src, &joint2, true);
    if (alternate != -2 || !allow_occupied)
        return alternate;

    joint2 = occupied_joint2;
    return joint;
}
// Prefer a free path to the selected SRC and retain the original JOINTs for an optional replacement proof.
// Called by reverseFastSearchToAnchor(), freeAnchorLandings() and RouteDesign::visitTakeoffJumps().

// Resolve the named SRC wire of a direct or bridged Crossbar exit.
// Called by ReverseTraceHop::appendSuffix(), ForwardJoinSearch::visitBlockedJumps(),
// RouteDesign::visitTakeoffJumps(), TraceRouteBackward::EdgeBuilder::operator(), TraceRouteForward::next() and
// routeBackwardToTakeoff().
inline fpga::InternedString srcWireName(const fpga::Tile &tile,
                                        fpga::CBNodeNameType from_type,
                                        int from_node, int src, int joint,
                                        const std::string &incoming_wire)
{
    if (!tile.cb_type)
    {
        return {};
    }

    if (joint >= 0)
    {
        if (const fpga::CBConnName *conn = pnr::RouteEndpoints::connName(*(tile.cb_type),
                fpga::CB_NODE_JOINT, joint, fpga::CB_NODE_SRC, src))
        {
            return conn->to;
        }

        if (const fpga::CBConnName *conn = pnr::RouteEndpoints::connName(*(tile.cb_type),
                fpga::CB_NODE_SRC, src, fpga::CB_NODE_JOINT, joint))
        {
            return conn->from;
        }

    }

    if (const fpga::CBConnName *conn = pnr::RouteEndpoints::connName(*(tile.cb_type),
            from_type, from_node, fpga::CB_NODE_SRC, src))
    {
        if (!incoming_wire.empty() && conn->from != incoming_wire)
        {
            return {};
        }

        return conn->to;
    }

    if (!incoming_wire.empty())
    {
        return {};
    }

    if (const std::string *name =
            tile.cb_type->nodeName(fpga::CB_NODE_SRC, src))
    {
        return *name;
    }

    return {};
}

// Resolve the originating wire name of a direct or bridged Crossbar connection.
// Called by TraceRouteBackward::EdgeBuilder::operator() and routeBackwardToTakeoff().
inline fpga::InternedString fromWireName(const fpga::Tile &tile,
                                         fpga::CBNodeNameType from_type,
                                         int from_node, int src, int joint,
                                         const std::string &src_wire)
{
    if (!tile.cb_type)
    {
        return {};
    }

    if (joint >= 0)
    {
        if (const fpga::CBConnName *conn = pnr::RouteEndpoints::connName(*(tile.cb_type),
                from_type, from_node, fpga::CB_NODE_JOINT, joint))
        {
            return conn->from;
        }

    }

    if (const fpga::CBConnName *conn = pnr::RouteEndpoints::connName(*(tile.cb_type),
            from_type, from_node, fpga::CB_NODE_SRC, src))
    {
        if (!src_wire.empty() && conn->to != src_wire)
        {
            return {};
        }

        return conn->from;
    }

    if (const std::string *name = tile.cb_type->nodeName(from_type, from_node))
    {
        return *name;
    }

    return {};
}

// Mark a Crossbar departure when the following fragment supplies its graph arrival.
// Called by ReverseTraceHop::suffix(), TraceRouteBackward::next(), TraceRouteBackward::tryBlockedTakeoff(),
// TraceRouteBackward::tryForwardJoin() and routeBackwardToTakeoff().
// Graph arrivals are identified by comparing adjacent pairs in the ordered route.
inline void markGraphArrivals(std::vector<fpga::Wire> &route)
{
    for (size_t i = 1; i < route.size(); ++i)
    {
        auto &hop = route[i - 1];
        const auto &next = route[i];
        if (hop.type == fpga::Wire::WIRE_CROSSBAR && hop.jump >= 0 &&
            next.type == fpga::Wire::WIRE_ROUTE_EDGE &&
            next.from_node_type == fpga::CB_NODE_DST &&
            next.from_node == hop.dst && next.from == hop.to)
        {
            hop.owns_landing = true;
        }

    }

}

} // namespace pnr
