#pragma once

#include "SearchNodeMask.h"
#include "RoutingSettings.h"

namespace pnr
{

struct BackwardHopChoices;
struct BackwardResolveSource;
struct ForwardRouteSearch;
struct SearchPosition;
struct SearchJump;
struct TypedGroundingSearch;
struct TypedGroundingPath;

// Cursors are local to one recursive crossbar hop.
struct FastSearchCursor
{
    SearchNodeCandidates remaining;
    bool initialized = false;
};

struct BackwardDstCursor
{
    SearchNodeCandidates remaining;
    const NodeMask *bucket = nullptr;
    uint16_t angle_rank = 0;
    bool initialized = false;

    // Discard the cursor for the previous reverse SRC or bridge.
    // Called by TraceRouteBackward::next().
    void reset()
    {
        bucket = nullptr;
        angle_rank = 0;
        initialized = false;
    }
};

struct BackwardIncomingCursor
{
    const BackwardHopChoices *choices = nullptr;
    uint16_t angle_rank = 0;
    uint32_t next = 0;
    uint32_t end = 0;
};

struct CrossbarBridgeCursor
{
    int next_local = 0;
    int next_joint = 0;
};

struct CrossbarBridge
{
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int node = -1;
};

struct ForwardSearchMasks
{
    const NodeMask &sources, &locals, &joints;
};

struct ForwardHopCursor
{
    FastSearchCursor exits;
    SearchNodeCandidates transit_locals;
    CrossbarBridgeCursor bridges_to_source;
    int first_local = CB_MAX_NODES;
    int first_joint = CB_MAX_NODES;
    int source = -1;
    int next_terminal = 0;
};

struct ForwardHopChoice
{
    fpga::CBNodeNameType type = fpga::CB_NODE_SRC;
    int node = -1;
    CrossbarBridge bridge;
};

using DirectionMasks = fpga::CBType::StateTable;

// Choose one angle-ranked exit, incoming link, or single intra-CB bridge.
// Called by FullSearch::orderedSrcNodes(), RouteDesign::routeOutTry(), RouteDesign::visitTakeoffJumps(),
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors(),
// TraceRouteForward::candidates() and fastSearch(), with calls in angle_priority.cpp.
int fastSearch(const fpga::CBType &type, fpga::Coord angle,
               FastSearchCursor &cursor, const NodeMask &allowed);
// Find the next angle-ranked exit reachable from the specified typed Crossbar node.
// Used in angle_priority.cpp and fanout_gap_replay.cpp.
int fastSearch(fpga::CBType &type, fpga::Coord angle, FastSearchCursor &cursor,
               fpga::CBNodeNameType from_type, int from_node);
// Select a reverse DST using an already filtered mask.
// Called by Docking::visitBackwardTerminals().
int fastSearch(const fpga::CBType &type, const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &allowed);
// Select a reverse DST by applying the live occupancy to its direct mask.
// Called by TraceRouteBackward::next().
int fastSearch(const fpga::CBType &type, const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &connected,
               const NodeMask &occupied);
// Read the next reverse physical source from the current angle bucket.
// Called by TraceRouteBackward::isDeadend(), TraceRouteBackward::next() and TraceRouteBackward::tryBlockedTakeoff().
// Empty angle buckets must be skipped before reading the next incoming link.
const BackwardResolveSource *fastSearch(BackwardIncomingCursor &cursor,
                                        fpga::Coord angle);
// Continue through caller-filtered LOCAL and JOINT masks.
// Called by TraceRouteBackward::next().
CrossbarBridge fastSearch(const fpga::CBType &type, CrossbarBridgeCursor &cursor, const NodeMask &locals,
                          const NodeMask &joints);
// Rank all one-bridge and direct SRC exits on the same angle table.
// Called by TraceRouteForward::next(), with calls in angle_priority.cpp.
ForwardHopChoice fastSearch(const fpga::CBType &type, fpga::Coord angle,
                            fpga::CBNodeNameType arrival_type, int arrival,
                            const ForwardSearchMasks &masks,
                            ForwardHopCursor &cursor, const fpga::CBState &state,
                            const NodeMask &pin_leases, bool probe_local_terminal,
                            const NodeMask &excluded);
// Borrow the three direct-connectivity masks for this arrival node.
// Called by TraceRouteForward::next(), with calls in angle_priority.cpp.
ForwardSearchMasks forwardSearchMasks(const fpga::CBType &type,
                                      fpga::CBNodeNameType arrival, int node);
// Follow angle-ranked physical hops and use full search when requested by the caller.
// Called by RouteRepair::searchGap(), RouteRepair::joinGapBackward() and fastSearch().
bool fastSearch(const ForwardRouteSearch &search, const SearchPosition &position,
                const SearchJump *proof = nullptr, bool replaying = false,
                bool *timed_out = nullptr);

// Search a typed endpoint with the configured intermediate-node depth.
// Called by visitTypedGroundingEntries() for fast Grounding.
bool fastSearch(const TypedGroundingSearch &search, const TypedGroundingPath &root,
                unsigned effort = ROUTING_EFFORT);


// Build an ordering-only state that can expose leased sources to preemption checks.
// No in-tree callers.
inline fpga::CBState sourceCandidateIterationState(const fpga::CBState &live,
                                                   NodeMask candidate_sources,
                                                   bool include_leased_sources)
{
    fpga::CBState result = live;
    if (include_leased_sources)
    {
        result.src_busy.nodes &= ~candidate_sources;
    }

    return result;
}

struct FailedEdgePolicy
{
    bool persist = false;
    bool retry_parent = false;
};

// Every exhausted incoming exit is remembered, even if its bit was already set.
// Used in routing_test.cpp.
//
// Advancing the parent's cursor never depends on whether the mask changed.
inline FailedEdgePolicy failedEdgePolicy(bool has_parent,
                                         bool has_incoming_jump)
{
    bool retry_parent = has_parent && has_incoming_jump;
    return {
        .persist = retry_parent,
        .retry_parent = retry_parent,
    };

}

// Keep leased source bits visible only when the caller will inspect their route owners.
// Used in routing_test.cpp.
inline NodeMask availableSourceCandidates(NodeMask candidates,
                                          const fpga::CBState &live,
                                          bool include_leased_sources)
{
    NodeMask available = candidates & ~live.src_deadend.nodes;
    if (!include_leased_sources)
    {
        available &= ~live.src_busy.nodes;
    }

    return available;
}

// Free candidates are always tried before the optional leased-source preemption phase.
// Used in routing_test.cpp.
inline bool sourceCandidateInPhase(bool leased, int phase)
{
    return phase == 0 ? !leased : leased;
}

// A route starting at a destination reuses it only when a committed trunk already owns the bit.
// Used in routing_test.cpp.
//
// A partial-route landing is unleased and must own it.
inline bool routeStartReusesDestination(const fpga::CBState &state,
                                        bool branch_from_existing,
                                        bool start_from_dst, int dst)
{
    return branch_from_existing && start_from_dst && dst >= 0 &&
           dst < CB_MAX_NODES &&
           (state.dst_busy.nodes & (NodeMask{0, 1} << dst)) != NodeMask{};
}

} // namespace pnr
