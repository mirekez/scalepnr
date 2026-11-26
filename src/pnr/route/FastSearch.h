#pragma once

#include "Crossbar.h"

namespace pnr
{

struct BackwardHopChoices;
struct BackwardResolveSource;

// Cursors are local to one recursive crossbar hop.
struct FastSearchCursor
{
    NodeMask remaining;
    uint32_t remaining_words = 0;
    uint16_t next_bucket = 0;
    uint8_t phase = 0;
    bool initialized = false;

    // Start a new bridge without clearing a mask that initialization overwrites.
    // Used by the forward crossbar selector.
    void reset()
    {
        remaining_words = 0;
        next_bucket = 0;
        phase = 0;
        initialized = false;
    }
};

struct BackwardDstCursor
{
    NodeMask remaining;
    const NodeMask *bucket = nullptr;
    uint32_t remaining_words = 0;
    uint16_t angle_rank = 0;
    bool initialized = false;

    // Discard the cursor for the previous reverse SRC or bridge.
    // Used by TraceRouteBackward when its connected DST mask changes.
    void reset()
    {
        bucket = nullptr;
        remaining_words = 0;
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
    const NodeMask *reachable = nullptr;
    FastSearchCursor exits;
    CrossbarBridgeCursor bridges;
    CrossbarBridge bridge;
};

struct ForwardHopChoice
{
    fpga::CBNodeNameType type = fpga::CB_NODE_SRC;
    int node = -1;
};

using DirectionMasks = fpga::CBType::StateTable<fpga::CBJumpState>;

// Choose one angle-ranked exit, incoming link, or single intra-CB bridge.
int fastSearch(const fpga::CBType &type, fpga::Coord angle,
               FastSearchCursor &cursor, const NodeMask &allowed);
int fastSearch(fpga::CBType &type, fpga::Coord angle, FastSearchCursor &cursor,
               fpga::CBNodeNameType from_type, int from_node);
int fastSearch(const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &allowed);
int fastSearch(const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &connected,
               const NodeMask &occupied);
const BackwardResolveSource *fastSearch(BackwardIncomingCursor &cursor,
                                        fpga::Coord angle);
CrossbarBridge fastSearch(CrossbarBridgeCursor &cursor, const NodeMask &locals,
                          const NodeMask &joints);
ForwardHopChoice fastSearch(const fpga::CBType &type, fpga::Coord angle,
                            fpga::CBNodeNameType arrival_type, int arrival,
                            const ForwardSearchMasks &masks,
                            ForwardHopCursor &cursor, const fpga::CBState &state,
                            const NodeMask &pin_leases, bool probe_local_terminal,
                            const NodeMask &excluded);
ForwardSearchMasks forwardSearchMasks(const fpga::CBType &type,
                                      fpga::CBNodeNameType arrival, int node);


// Build an ordering-only state that can expose leased sources to preemption
// checks.
// Used by routing_test.cpp.
inline fpga::CBState sourceCandidateIterationState(const fpga::CBState &live,
                                                   NodeMask candidate_sources,
                                                   bool include_leased_sources)
{
    fpga::CBState result = live;
    if (include_leased_sources)
    {
        result.src_busy.jump &= ~candidate_sources;
    }

    return result;
}

struct FailedEdgePolicy
{
    bool persist = false;
    bool retry_parent = false;
};

// Every exhausted incoming exit is remembered, even if its bit was already set.
// Advancing the parent's cursor never depends on whether the mask changed.
// Used by routing_test.cpp.
inline FailedEdgePolicy failedEdgePolicy(bool has_parent,
                                         bool has_incoming_jump)
{
    bool retry_parent = has_parent && has_incoming_jump;
    return {
        .persist = retry_parent,
        .retry_parent = retry_parent,
    };

}

// Keep leased source bits visible only when the caller will inspect their route
// owners.
// Used by routing_test.cpp.
inline NodeMask availableSourceCandidates(NodeMask candidates,
                                          const fpga::CBState &live,
                                          bool include_leased_sources)
{
    NodeMask available = candidates & ~live.src_deadend.jump;
    if (!include_leased_sources)
    {
        available &= ~live.src_busy.jump;
    }

    return available;
}

// Free candidates are always tried before the optional leased-source preemption
// phase.
// Used by routing_test.cpp.
inline bool sourceCandidateInPhase(bool leased, int phase)
{
    return phase == 0 ? !leased : leased;
}

// A route starting at a destination reuses it only when a committed trunk
// already owns the bit. A partial-route landing is unleased and must own it.
// Used by routing_test.cpp.
inline bool routeStartReusesDestination(const fpga::CBState &state,
                                        bool branch_from_existing,
                                        bool start_from_dst, int dst)
{
    return branch_from_existing && start_from_dst && dst >= 0 &&
           dst < CB_MAX_NODES &&
           (state.dst_busy.jump & (NodeMask{0, 1} << dst)) != NodeMask{};
}

} // namespace pnr
