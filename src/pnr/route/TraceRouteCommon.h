#include "RouteEndpoints.h"
#include "LocalSearch.h"
#pragma once

#include "Device.h"
#include "RouteSearchBudget.h"

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

namespace pnr
{

namespace route_detail
{
// Recover the recursive depth of a route when it must be retraced from scratch.
// Called by Moving placement retraces and the endpoint checks in both directions.
// Compact wires can represent multiple intermediate nodes and typed arcs can stay in one Tile.
inline size_t routeSearchDepth(std::span<const fpga::Wire> path)
{
    using namespace fpga;
    size_t depth = 0;
    for (size_t i = 0; i < path.size(); ++i)
    {
        const auto &wire = path[i];
        if (wire.type == Wire::WIRE_CROSSBAR)
            depth += (wire.jump >= 0) + (wire.joint >= 0) + (wire.joint2 >= 0);
        else if (wire.type == Wire::WIRE_ROUTE_EDGE)
        {
            if (wire.from_node_type == CB_NODE_SRC && wire.to_node_type == CB_NODE_DST)
                ++depth;
            else if (wire.to_node_type == CB_NODE_JOINT ||
                     (wire.to_node_type == CB_NODE_LOCAL && i + 1 < path.size() &&
                      path[i + 1].type == Wire::WIRE_ROUTE_EDGE))
                ++depth;
        }
    }
    return depth;
}

// A movable cell can be placed at the starting Tile. Its former position
// guides the angle, but the shortest possible placement has STEP one.
inline bool searchPlacementByStep(fpga::Coord from, fpga::Coord heading, size_t limit,
                                  absl::FunctionRef<bool(size_t, bool &)> attempt,
                                  absl::FunctionRef<bool()> stopped, size_t initial_depth = 0,
                                  size_t first_nearby_depth = 1)
{
    const size_t step = fastSearchStep(from, heading);
    if (!initial_depth && step > 1 && limit >= step)
    {
        bool cutoff = false;
        const auto try_nearby = [&](size_t depth, bool &more)
        {
            const bool found = attempt(depth, more);
            cutoff = more;
            return found;
        };
        // Forward the cutoff from the last placement depth to the ordinary heading search.
        // Called by iterativeFastSearch() while any nearby placement is still possible.
        if (iterativeFastSearch(from, from, step - 1, try_nearby, stopped, first_nearby_depth))
            return true;
        if (!cutoff || stopped())
            return false;
    }
    return iterativeFastSearch(from, heading, limit, attempt, stopped, initial_depth);
}
// Try the nearest possible placement first and retain the full range toward the old position.
// Called by TraceRouteForward::run() and TraceRouteBackward::IngressVisitor::operator().

// Expansion allowance for an angle-guided fixed-position trace.
inline constexpr std::size_t fixed_trace_budget = 200;
// States per hop in a bounded full Landing or Takeoff search.
inline constexpr std::size_t full_search_states_per_hop = 10 * fixed_trace_budget;
// Search states available before the full Moving placement pass.
inline constexpr std::size_t initial_moving_placement_states = 2 * full_search_states_per_hop;
// States for a Moving trace or a Moving Trunks proof shared by several bindings.
inline constexpr std::size_t moving_trace_budget = RouteSearchBudget::default_state_limit;
}

struct RoutePlacementBounds
{
    fpga::Coord minimum;
    fpga::Coord maximum;

    bool narrow(fpga::Coord start, fpga::Coord from, fpga::Coord to,
                int overshoot = route_overshoot_tiles)
    {
        const auto narrow_axis = [overshoot](int root, int departure, int anchor,
                                                 int &lower, int &upper)
        {
            if (anchor > std::min(root, departure) + overshoot)
                lower = std::max(lower, anchor - overshoot);
            if (anchor < std::max(root, departure) - overshoot)
                upper = std::min(upper, anchor + overshoot);
            return lower <= upper;
        };
        return narrow_axis(start.x, from.x, to.x, minimum.x, maximum.x) &&
               narrow_axis(start.y, from.y, to.y, minimum.y, maximum.y);
    }
    // Restrict endpoint placement coordinates to the corridor of the traced JUMP.
    // Called by TraceRouteForward::run(), TraceRouteForward::traceForwardPath(), TraceRouteBackward::traceBackwardPath() and TraceRouteBackward::tryBlockedTakeoff().

    bool contains(fpga::Coord tile) const
    {
        return minimum.x <= tile.x && tile.x <= maximum.x &&
               minimum.y <= tile.y && tile.y <= maximum.y;
    }
    // Check whether this endpoint Tile is compatible with the traced path.
    // Called by forward Landing and backward Takeoff probes.
};
// Carry the possible endpoint coordinates down a recursive placement search.
// Used by TraceRouteForward and TraceRouteBackward during Moving.

// Placement invalidates both reservation maps; a remote LOCAL arrival may reach a tile before any DST placement probe has initialized those maps.
// Called by RouteEndpoints::TerminalSearch::consider(), RouteEndpoints::blocksReservedTransit(),
// RouteEndpoints::canEnterReservedLocal(), RouteEndpoints::visitLeasedIngress(), ForwardJoinSearch::next(),
// RouteDiagnostic::local(), TraceRouteBackward::traceBackwardPath(), TraceRouteForward::traceForwardPath() and routeBackwardToTakeoff().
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
// Called by TraceRouteForward::traceForwardPath() and TraceRouteBackward::traceBackwardPath().
// Multiple packed inputs own separate masks and any one can reserve this JOINT.

// Check that the SRC, DST and bridge JOINTs permit this physical jump.
// Called by TraceRouteBackward::traceBackwardPath(), canLeaseJump(), reverseFastSearchToAnchor(), dumpBackwardTerminalReport() and routeBackwardToTakeoff().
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

// Resolve the named SRC wire of a direct or bridged Crossbar exit.
// Called by ReverseTraceHop::appendSuffix(),
// visitTakeoffJumps(), TraceRouteBackward::EdgeBuilder::operator(), TraceRouteForward::traceForwardPath() and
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
// Called by ReverseTraceHop::suffix(), TraceRouteBackward::traceBackwardPath(), TraceRouteBackward::tryBlockedTakeoff(),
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
            hop.owns_anchor = true;
        }

    }

}

} // namespace pnr
