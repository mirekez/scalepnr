#include "FullSearch.h"
#include "FastSearch.h"
#include "Docking.h"
#include "LocalSearch.h"
#include <bit>
#include <numeric>

#include <algorithm>
#include <cstdlib>

namespace pnr
{
using namespace fpga;

// Check whether both coordinate offsets fit the square search radius.
// Called by DriverDockingSearch::land(), DriverDockingSearch::visitBlockedJumps(),
// TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryFixedDriverDocking(),
// buildBackwardResolveIndex(), dockGroundingFromSink(), dockTakeoffFromDriver(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), routeBackwardToTakeoff(), traceFixedConnection() and withinRepairFullSearch().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius)
{
    return std::abs(candidate.x - target.x) <= radius &&
           std::abs(candidate.y - target.y) <= radius;
}

// Exhaust numeric alternatives in order.
// Called by Docking::TerminalSearch::trace(), Docking::TerminalSearch::tried_compact_path(),
// DriverDockingSearch::blockedStart(), RouteRepair::next(), dockGroundingFromSink(), fullSearch(),
// routeBackwardToTakeoff() and visitBackwardPhysicalSources().
// Each visitor result determines whether the remaining numeric interval must be searched.
//
// A successful visitor ends the scan.
bool fullSearch(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit)
{
    if (begin >= end)
        return false;
    if (end - begin == 1)
        return visit(begin);
    const size_t middle = begin + (end - begin) / 2;
    return fullSearch(begin, middle, visit) || fullSearch(middle, end, visit);
}

// Visit set nodes in the requested index range until the visitor accepts one.
// Called by Docking::visitBackwardTerminals(), dockGroundingFromSink(), dockPrivateInputInTile(),
// dockTakeoffFromDriver(), fullSearch(), routeBackwardToTakeoff() and searchDockingLocalPath().
// Set bits identify candidates, but success depends on visiting them in order and testing the callback.
bool fullSearch(const NodeMask &mask, int begin, int end,
                absl::FunctionRef<bool(int)> visit)
{
    const int first = mask.nextSetBit(begin);
    if (first < 0 || first >= end)
        return false;
    const int second = mask.nextSetBit(first + 1);
    if (second < 0 || second >= end)
        return visit(first);
    const int middle = first + (end - first) / 2;
    return fullSearch(mask, first, middle, visit) ||
           fullSearch(mask, middle, end, visit);
}

// Return the first alias for Docking's route fragments and route tests; delegates the lookup to FullSearch::connNames.
// Called by Docking::connName().
const CBConnName *FullSearch::connName(const CBType &type,
                                       CBNodeNameType from_type, int from_value,
                                       CBNodeNameType to_type, int to_value)
{
    const std::vector<CBConnName> *conns =
        connNames(type, from_type, from_value, to_type, to_value);
    if (!conns || conns->empty())
    {
        return nullptr;
    }

    return &conns->front();
}

// Return aliases to Tech's selectConcreteConn, RouteDesign's route validation, and FullSearch::connName.
// Called by Docking::connNames() and FullSearch::connName().
const std::vector<CBConnName> *
FullSearch::connNames(const CBType &type, CBNodeNameType from_type,
                      int from_value, CBNodeNameType to_type, int to_value)
{
    if (from_value < 0 || from_value >= CB_MAX_NODES || to_value < 0 ||
        to_value >= CB_MAX_NODES)
    {
        return nullptr;
    }

    CBConnNameKey key{
        static_cast<uint16_t>(from_type), static_cast<uint16_t>(from_value),
        static_cast<uint16_t>(to_type), static_cast<uint16_t>(to_value)};
    auto it = type.conn_names.find(key);
    return it == type.conn_names.end() ? nullptr : &it->second;
}

// Read the loaded SRC candidates reachable from a typed Crossbar node.
// Called by Docking::srcNodes(), FullSearch::orderedSrcNodes(), RouteRepair::next() and RouteRepair::run(), with calls in fanout_gap_replay.cpp.
const std::vector<uint16_t> *FullSearch::srcNodes(const CBType &type,
                                                  CBNodeNameType from_type,
                                                  int from_value)
{
    if (from_type == CB_NODE_LOCAL)
        return localSearchOutputs(type, from_value);

    if (from_value < 0 || from_value >= CB_MAX_NODES)
    {
        return nullptr;
    }

    CBNodeNameKey key{static_cast<uint16_t>(from_type),
                      static_cast<uint16_t>(from_value)};
    auto it = type.outgoing_srcs.find(key);
    return it == type.outgoing_srcs.end() ? nullptr : &it->second;
}

// Enumerate the mask selector's complete order for bounded Docking callers.
// Called by Docking::orderedSrcNodes() and FullSearch::orderedSrcNodes().
// Sparse SRC and jump records contribute distinct offsets to the angle ordering.
const std::vector<uint16_t> &FullSearch::orderedSrcNodes(CBType &type,
                                                         Coord angle)
{
    const uint16_t key = CBType::directionIndex(angle);
    auto known = type.ordered_srcs_by_target.find(key);
    if (known != type.ordered_srcs_by_target.end())
        return known->second;
    type.ensureDerivedMasks();
    NodeMask valid;
    for (const auto &[src, entries] : type.dst_by_src.values)
        if (!entries.empty())
            valid.setBit(src);
    for (const auto &[node, sources] : type.outgoing_srcs)
        for (uint16_t src : sources)
            valid.setBit(src);
    auto &ordered = type.ordered_srcs_by_target[key];
    FastSearchCursor cursor;
    for (int src; (src = fastSearch(type, angle, cursor, valid)) >= 0;)
        ordered.push_back(static_cast<uint16_t>(src));
    return ordered;
}

// Filter the complete numeric order for Docking's typed-node enumeration.
// Called by Docking::orderedSrcNodes().
// Reachability must be combined with the order of the angle-ranked SRC list.
const std::vector<uint16_t> &
FullSearch::orderedSrcNodes(CBType &type, CBNodeNameType from_type,
                            int from_value, Coord angle)
{
    static const std::vector<uint16_t> empty;
    if (from_value < 0 || from_value >= CB_MAX_NODES)
        return empty;
    type.ensureDerivedMasks();
    const uint32_t key = (uint32_t(CBType::directionIndex(angle)) << 15) |
                         (uint32_t(from_type) << 12) | uint32_t(from_value);
    auto known = type.ordered_node_srcs_by_target.find(key);
    if (known != type.ordered_node_srcs_by_target.end())
        return known->second;
    auto &filtered = type.ordered_node_srcs_by_target[key];
    const auto *reachable = srcNodes(type, from_type, from_value);
    if (!reachable)
        return filtered;
    NodeMask allowed;
    for (uint16_t src : *reachable)
        allowed.setBit(src);
    for (uint16_t src : orderedSrcNodes(type, angle))
        if (allowed.testBit(src))
            filtered.push_back(src);
    return filtered;
}

// Sparse rank lookup keeps direction groups compact and access constant-time.
// Called by fastSearch().
const BackwardHopChoices::Range *
BackwardHopChoices::range(uint16_t direction) const
{
    const unsigned page = direction / 16, bit = direction % 16;
    const uint16_t present = directions[page];
    if (!(present & (uint16_t(1) << bit)))
        return nullptr;
    return &ranges[page_offsets[page] +
                   std::popcount(
                       uint16_t(present & ((uint16_t(1) << bit) - 1)))];
}

// Build immutable physical-hop groups once, outside recursive trace calls.
// Called by Docking::prepareBackwardTrace().
// The sorted source records must be grouped into contiguous runs of equal rank.
BackwardHopChoices
FullSearch::backwardHopChoices(std::span<const BackwardResolveSource> sources,
                               Coord target)
{
    BackwardHopChoices result;
    result.sources = sources;
    for (uint32_t at = 0; at < sources.size(); ++at)
        if (sources[at].tile && sources[at].tile->cb_type)
            result.source_indices.push_back(at);
    const auto direction = [&](uint32_t at)
    {
        return CBType::hopDirectionIndex(sources[at].tile->coord - target);
    };

    std::stable_sort(result.source_indices.begin(), result.source_indices.end(),
                     [&](uint32_t left, uint32_t right)
                     {
                         return direction(left) < direction(right);
                     });
    for (uint32_t begin = 0; begin < result.source_indices.size();)
    {
        const uint16_t bucket = direction(result.source_indices[begin]);
        uint32_t end = begin + 1;
        while (end < result.source_indices.size() &&
               direction(result.source_indices[end]) == bucket)
            ++end;
        result.directions[bucket / 16] |= uint16_t(1) << (bucket % 16);
        result.ranges.push_back({begin, end});
        begin = end;
    }

    uint32_t offset = 0;
    for (size_t page = 0; page < result.directions.size(); ++page)
    {
        result.page_offsets[page] = offset;
        offset += std::popcount(result.directions[page]);
    }

    return result;
}

// Invert only direct numeric arcs; backward hops do not enumerate CB paths.
// Called by Docking::prepareBackwardTrace().
// Each typed adjacency row contributes different reverse links to the destination masks.
BackwardCrossbarMasks FullSearch::backwardMasks(const CBType &type)
{
    BackwardCrossbarMasks result;
    for (const auto &[dst, row] : type.dst_src.values)
        row.jump.for_each_set_bit(
            [&](int src)
            {
                result.source_dsts[src].jump.setBit(dst);
                return false;
            });
    for (const auto &[local, row] : type.local_src.values)
        row.jump.for_each_set_bit(
            [&](int src)
            {
                result.source_locals[src].local.setBit(local);
                return false;
            });
    for (const auto &[joint, row] : type.joint_src.values)
        row.jump.for_each_set_bit(
            [&](int src)
            {
                result.source_joints[src].joint.setBit(joint);
                return false;
            });
    for (const auto &[dst, row] : type.dst_local.values)
        row.local.for_each_set_bit(
            [&](int local)
            {
                result.local_dsts[local].jump.setBit(dst);
                return false;
            });
    for (const auto &[dst, row] : type.dst_joint.values)
        row.joint.for_each_set_bit(
            [&](int joint)
            {
                result.joint_dsts[joint].jump.setBit(dst);
                return false;
            });
    return result;
}

// Visit direct CB arcs in typed numeric order until a candidate is accepted.
// Called by DriverDockingSearch::next() and RouteRepair::RepairSuccessorSearch::visitSuccessors().
bool FullSearch::visitSuccessors(
    const fpga::CBType &cb, fpga::CBNodeNameType kind, int id,
    absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit)
{
    if (id < 0 || id >= CB_MAX_NODES)
        return false;
    auto mask = [&](const NodeMask &bits, fpga::CBNodeNameType type)
    {
        return bits.for_each_set_bit([&](int node) { return visit(type, node); });
    };

    switch (kind)
    {
    case CB_NODE_LOCAL:
        return mask(cb.local_src[id].jump, CB_NODE_SRC) ||
               mask(cb.local_joint[id].joint, CB_NODE_JOINT) ||
               mask(cb.local_local[id].local, CB_NODE_LOCAL);
    case CB_NODE_DST:
        return mask(cb.dst_src[id].jump, CB_NODE_SRC) ||
               mask(cb.dst_joint[id].joint, CB_NODE_JOINT) ||
               mask(cb.dst_local[id].local, CB_NODE_LOCAL);
    case CB_NODE_JOINT:
        return mask(cb.joint_src[id].jump, CB_NODE_SRC) ||
               mask(cb.joint_joint[id].joint, CB_NODE_JOINT) ||
               mask(cb.joint_local[id].local, CB_NODE_LOCAL);
    case CB_NODE_SRC:
        return mask(cb.src_joint[id].joint, CB_NODE_JOINT);
    case CB_NODE_JUMP:
        break;
    }

    return false;
}

// Visit every directed predecessor inside the Crossbar, stopping on acceptance.
// Called by Docking::TerminalSearch::trace() and visitTypedGroundingEntries().
// Reverse lookup must inspect the source rows containing this destination bit.
bool FullSearch::predecessors(
    const CBType &cb, CBNodeNameType kind, int id,
    const std::function<bool(CBNodeNameType, int)> &visit)
{
    auto from = [&](const auto &table, auto mask, CBNodeNameType type)
    {
        for (const auto &[node, row] : table.values)
            if ((row.*mask).testBit(id) && visit(type, node))
                return true;
        return false;
    };

    switch (kind)
    {
    case CB_NODE_SRC:
        return from(cb.dst_src, &fpga::CBJumpState::jump, CB_NODE_DST) ||
               from(cb.local_src, &fpga::CBJumpState::jump, CB_NODE_LOCAL) ||
               from(cb.joint_src, &fpga::CBJumpState::jump, CB_NODE_JOINT);
    case CB_NODE_LOCAL:
        return from(cb.dst_local, &fpga::CBLocalState::local, CB_NODE_DST) ||
               from(cb.joint_local, &fpga::CBLocalState::local,
                    CB_NODE_JOINT) ||
               from(cb.local_local, &fpga::CBLocalState::local, CB_NODE_LOCAL);
    case CB_NODE_JOINT:
        return from(cb.dst_joint, &fpga::CBJointState::joint, CB_NODE_DST) ||
               from(cb.joint_joint, &fpga::CBJointState::joint,
                    CB_NODE_JOINT) ||
               from(cb.local_joint, &fpga::CBJointState::joint, CB_NODE_LOCAL) ||
               from(cb.src_joint, &fpga::CBJointState::joint, CB_NODE_SRC);
    case CB_NODE_DST:
    case CB_NODE_JUMP:
        return false;
    }

    return false;
}

} // namespace pnr
