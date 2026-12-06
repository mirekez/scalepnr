#pragma once

#include "SearchNodeMask.h"
#include "RouteVisitLimit.h"
#include <absl/functional/function_ref.h>
#include <functional>
#include <map>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace fpga
{
struct Tile;
struct TileJumpTarget;
struct Wire;
}

namespace pnr
{

struct BackwardTraceIndex;
struct BackwardResolveIndex;
struct RouteSearchBudget;

struct BackwardResolveSource
{
    fpga::Tile *tile = nullptr;
    int src = -1;
    int route_jump = -1;
};

// Immutable numeric direction groups built with Docking's reverse index.
// A recursive hop borrows this storage and keeps only scalar cursors.
struct BackwardHopChoices
{
    struct Range
    {
        uint32_t begin = 0;
        uint32_t end = 0;
    };

    std::array<uint16_t, 16> directions{};
    std::array<uint32_t, 16> page_offsets{};
    std::vector<Range> ranges;
    std::vector<uint32_t> source_indices;
    std::span<const BackwardResolveSource> sources;

    // Sparse rank lookup keeps direction groups compact and access constant-time.
    // Called by fastSearch().
    const Range *range(uint16_t direction) const;
};

// Direct inverse masks for one immutable CB type, built outside tracing.
struct BackwardCrossbarMasks
{
    fpga::CBType::StateTable source_dsts;
    fpga::CBType::StateTable source_locals;
    fpga::CBType::StateTable source_joints;
    fpga::CBType::StateTable local_dsts;
    fpga::CBType::StateTable joint_dsts;
    fpga::CBType::StateTable local_locals;
    fpga::CBType::StateTable local_joints;
    fpga::CBType::StateTable joint_locals;
    fpga::CBType::StateTable joint_joints;
};

struct CrossbarBridge
{
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int node = -1;
    bool operator==(const CrossbarBridge &) const = default;
};

// A departure and its in-Crossbar path. Short paths retain the compact wire representation.
struct CrossbarExit
{
    int src;
    int local = -1;
    int joint = -1;
    int joint2 = -1;
    std::vector<CrossbarBridge> bridges;
};

// A sequence of exact physical jumps supplied to a forward search.
struct SearchJump
{
    CrossbarExit exit;
    fpga::Tile &landing;
    int dst;
    const SearchJump *suffix;
};

// Exact departures that this frame may borrow from the same physical signal.
struct SharedSearchJump
{
    fpga::Coord to;
    int dst = -1;
    int joint = -1;
    int joint2 = -1;
    int local = -1;
    std::vector<CrossbarBridge> bridges;
};

using SharedSearchJumps = std::multimap<int, SharedSearchJump>;

struct CrossbarSearchLimits
{
    NodeMask used_sources;
    NodeMask used_locals;
    NodeMask used_joints;
    NodeMask shared_sources;
    SharedSearchJumps shared_jumps;
};

enum class CrossbarTransit
{
    direct,
    bridged,
    all
};

struct SearchPosition
{
    fpga::Tile &tile;
    int dst;
    size_t label;
    int depth = 0;
    int nearby_start_depth = -1;
    size_t depth_limit = std::numeric_limits<size_t>::max();
};

enum class SearchStep
{
    stop,
    done,
    expand
};

// The caller supplies the finish condition, live route exemptions and diagnostics.
struct ForwardRouteSearch
{
    fpga::Coord aim;
    absl::FunctionRef<SearchStep(const ForwardRouteSearch &, const SearchPosition &,
                                 CrossbarSearchLimits &, bool)> enter;
    absl::FunctionRef<std::optional<size_t>(const SearchPosition &, const CrossbarSearchLimits &,
                                            CrossbarExit, const fpga::TileJumpTarget &)> visit;
    absl::FunctionRef<void(const SearchPosition &, const fpga::TileJumpTarget &)> backtrack;
    absl::FunctionRef<bool()> stopped;
    absl::FunctionRef<bool()> has_capacity;
    using NearbyProbe = absl::FunctionRef<SearchStep(const ForwardRouteSearch &,
                                                    const SearchPosition &,
                                                    const CrossbarSearchLimits &)>;
    std::optional<NearbyProbe> nearby_probe;
};

using VisitIncomingSource = std::function<void(fpga::Coord, fpga::CBNodeNameType, int)>;
using IncomingSources = std::function<void(
    fpga::Coord, fpga::CBNodeNameType, int, const VisitIncomingSource &)>;

// The caller provides the physical incoming index, budget and exact join proof.
struct ReverseRouteSearch
{
    const IncomingSources &incoming;
    absl::FunctionRef<bool(fpga::Tile &, int)> expand;
    absl::FunctionRef<bool(fpga::Tile &, int, const SearchJump *)> join;
    absl::FunctionRef<bool()> stopped;
    fpga::Coord anchor;
    const BackwardTraceIndex *prepared_trace;
    std::optional<absl::FunctionRef<const NodeMask *(fpga::Tile &)>> forward_arrivals;
    const fpga::Tile *sole_join_tile = nullptr;
    int sole_join_dst = -1;
};

// One typed node and its path toward the mapped input, owned by the active call.
struct BackwardTerminalNode
{
    fpga::Tile *tile;
    fpga::CBNodeNameType type;
    int node;
};

struct TypedGroundingPath
{
    BackwardTerminalNode node;
    const TypedGroundingPath *parent;
    size_t size = parent ? parent->size + 1 : 1;
};

// Docking supplies the endpoint, lease and budget rules for the typed reverse search.
struct TypedGroundingSearch
{
    fpga::Coord target;
    int radius;
    const BackwardResolveIndex *incoming;
    absl::FunctionRef<SearchStep(const TypedGroundingPath &)> enter;
    absl::FunctionRef<bool(const TypedGroundingPath &, const BackwardTerminalNode &)> available;
    absl::FunctionRef<void(const TypedGroundingPath &)> exhausted;
    bool count_root = true;
    bool forward = false;
    absl::FunctionRef<bool()> stopped = +[] { return false; };
    const NodeMask *root_reserved_joints = nullptr;
    uint8_t unleased_target_visits = 0;
    bool check_joint_deadends = true;
};

// Numeric connectivity helpers used by transit, Docking and Repair.
struct CrossbarTraversal
{
    // Visit physical typed arcs for source repair and retained-path checks.
    // Called by DriverDockingSearch::next() and RouteRepair::RepairSuccessorSearch::visitSuccessors().
    static bool visitSuccessors(
        const fpga::CBType &type, fpga::CBNodeNameType from_type, int from_node,
        absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit);
    // Visit typed predecessors inside one CB, stopping on the first acceptance.
    // Called by Docking::TerminalSearch::trace() and visitTypedGroundingEntries().
    // Each sparse row owns a distinct predecessor number to emit.
    static bool predecessors(
        const fpga::CBType &type, fpga::CBNodeNameType to_type, int to_node,
        const std::function<bool(fpga::CBNodeNameType, int)> &visit,
        const NodeMask &excluded_joints = {});
    // Return the first alias for Docking's route fragments and route tests; delegates the lookup to CrossbarTraversal::connNames.
    // Called by Docking::connName().
    static const fpga::CBConnName *
    connName(const fpga::CBType &type, fpga::CBNodeNameType from_type,
             int from_value, fpga::CBNodeNameType to_type, int to_value);
    // Return aliases to Tech's selectConcreteConn, RouteDesign's route validation, and CrossbarTraversal::connName.
    // Called by Docking::connNames() and CrossbarTraversal::connName().
    static const std::vector<fpga::CBConnName> *
    connNames(const fpga::CBType &type, fpga::CBNodeNameType from_type,
              int from_value, fpga::CBNodeNameType to_type, int to_value);
    // Read the loaded SRC candidates reachable from a typed Crossbar node.
    // Called by Docking::srcNodes(), CrossbarTraversal::orderedSrcNodes(), RouteRepair::run(), with calls in fanout_gap_replay.cpp.
    static const std::vector<uint16_t> *srcNodes(const fpga::CBType &type,
                                                 fpga::CBNodeNameType from_type,
                                                 int from_value);
    // Enumerate the mask selector's complete order for bounded Docking callers.
    // Called by Docking::orderedSrcNodes() and CrossbarTraversal::orderedSrcNodes().
    // Sparse SRC and jump records contribute distinct offsets to the angle ordering.
    static const std::vector<uint16_t> &orderedSrcNodes(fpga::CBType &type,
                                                        fpga::Coord angle);
    // Filter the complete numeric order for Docking's typed-node enumeration.
    // Called by Docking::orderedSrcNodes().
    // Reachability must be combined with the order of the angle-ranked SRC list.
    static const std::vector<uint16_t> &
    orderedSrcNodes(fpga::CBType &type, fpga::CBNodeNameType from_type,
                    int from_value, fpga::Coord angle);
    // Build immutable physical-hop groups once, outside recursive trace calls.
    // Called by Docking::prepareBackwardTrace().
    // The sorted source records must be grouped into contiguous runs of equal rank.
    static BackwardHopChoices
    backwardHopChoices(std::span<const BackwardResolveSource> sources,
                       fpga::Coord target);
    // Invert only direct numeric arcs; backward hops do not enumerate CB paths.
    // Called by Docking::prepareBackwardTrace().
    // Each typed adjacency row contributes different reverse links to the destination masks.
    static BackwardCrossbarMasks backwardMasks(const fpga::CBType &type);
};

// Enumerate each choice in numeric order until a visitor succeeds.
// Called by Docking::TerminalSearch::trace(), Docking::TerminalSearch::tried_compact_path(),
// DriverDockingSearch::blockedStart(), dockGroundingFromSink(), fastSearch(),
// routeBackwardToTakeoff() and visitBackwardPhysicalSources().
// Each visitor result determines whether the remaining numeric interval must be searched.
bool visitSearchRange(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit);
// Visit set nodes in the requested index range until the visitor accepts one.
// Called by Docking::visitBackwardTerminals(), dockGroundingFromSink(), dockPrivateInputInTile(),
// dockTakeoffFromDriver(), fastSearch(), routeBackwardToTakeoff() and searchDockingLocalPath().
// Set bits identify candidates, but success depends on visiting them in order and testing the callback.
bool visitSearchNodes(const NodeMask &mask, int begin, int end,
                absl::FunctionRef<bool(int)> visit);
// Enumerate a typed numeric candidate set in the Crossbar's selected mask width.
// Called by fastSearch(), Docking and Repair.
bool visitSearchNodes(const fpga::CBType &type, fpga::CBNodeNameType kind,
                const NodeMask &mask, absl::FunctionRef<bool(int)> visit);
// Enumerate each eligible direct, JOINT or LOCAL departure, with occupied reuse supplied by the caller.
// Called by the forward and backward GAP searches and Repair connectivity checks.
bool fastSearch(fpga::Tile &tile, int dst, const CrossbarSearchLimits &limits,
                absl::FunctionRef<bool(CrossbarExit)> visit, int exact_src = -1,
                bool retained_src = false, fpga::Coord angle = {0, 0},
                absl::FunctionRef<bool()> stopped = +[] { return false; },
                CrossbarTransit transit = CrossbarTransit::all);
// Gather the DSTs with a free Crossbar path to one SRC using the caller's direction.
// Called by reverse GAP searches and RouteRepair's forward candidate checks.
NodeMask candidateDstsForSrc(fpga::Tile &tile, int src, bool ignore_reverse_joint_deadends = false);
// Follow physical predecessors from a target DST toward a caller-defined join.
// Called by RouteRepair::joinGapBackward().
bool fastSearch(const ReverseRouteSearch &search, fpga::Tile &tile, int dst, int max_hops);
// Find a free bridge to a compatible final DST.
// Called by RouteRepair::joinGapBackward() and the retained-ingress regression.
bool findGapBridge(const ReverseRouteSearch &search, const SearchPosition &start,
                   fpga::Tile &finish, const NodeMask &finish_dsts, int max_hops, size_t max_labels);
// Search every typed predecessor inside the Grounding window, including resolved LOCAL arcs.
// Called by Docking and recursively by fastSearch().
bool fastSearch(const TypedGroundingSearch &search, const TypedGroundingPath &path);
// Mark an exhausted JOINT when no usable DST or dedicated ingress can feed it.
// Called by visitTypedGroundingPath() and TraceRouteBackward::next().
void markJointDstDeadend(fpga::Tile &tile, int joint,
                        const BackwardResolveIndex *index, RouteSearchBudget *budget,
                        const NodeMask *reserved_joints = nullptr,
                        uint8_t typed_visits = 0);
// Prepend an existing route's physical jumps to an exact reverse trace.
// Called by RouteRepair::joinGapBackward() and fastSearch().
bool replaySearchPrefix(std::span<const fpga::Wire> prefix, const SearchJump *suffix,
                absl::FunctionRef<bool(const SearchJump *)> join);
// Check whether both coordinate offsets fit the square search radius.
// Called by DriverDockingSearch::land(), DriverDockingSearch::visitBlockedJumps(),
// TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryFixedDriverDocking(),
// buildBackwardResolveIndex(), dockGroundingFromSink(), dockTakeoffFromDriver(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), routeBackwardToTakeoff(), traceFixedConnection() and withinRepairSearchWindow().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius);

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

struct ForwardSearchMasks
{
    const NodeMask &sources, &locals, &joints;
};

// One intermediate node, linked back toward the start of this Crossbar walk.
struct CrossbarPath
{
    CrossbarBridge bridge;
    const CrossbarPath *previous;
};

using DirectionMasks = fpga::CBType::StateTable;

// Choose one angle-ranked exit from the filtered candidate mask.
// Called by CrossbarTraversal::orderedSrcNodes(), RouteDesign::routeOutTry(), RouteDesign::visitTakeoffJumps(),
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
// Rank departures by angle and visit each eligible in-Tile path to a departure.
// Called by TraceRouteForward::next(), GAP repair and angle_priority.cpp.
bool fastSearch(const fpga::CBType &type, fpga::Coord angle,
                fpga::CBNodeNameType arrival_type, int arrival,
                const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                const NodeMask &blocked_sources,
                absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                absl::FunctionRef<bool()> stopped,
                CrossbarTransit transit = CrossbarTransit::all);

// Rank reverse predecessors by angle and walk their free LOCAL and JOINT chains.
// Called by TraceRouteBackward::next() and candidateDstsForSrc().
bool visitBackwardTransit(const fpga::CBType &type, const BackwardCrossbarMasks &masks,
                          const DirectionMasks *directions, fpga::Coord angle, int src,
                          const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                          absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                          absl::FunctionRef<bool()> stopped,
                          CrossbarTransit transit = CrossbarTransit::all);

// Compute the hop increment at the current Tile.
// Called by both traces, GAP search and iterativeFastSearch().
size_t fastSearchStep(fpga::Coord from, fpga::Coord destination);

// Read the free SRCs reachable from a connected DST for Fanout branch selection.
// Called by RouteFanouts.cpp.
NodeMask freeTransitSources(fpga::Tile &tile, int dst);

// Run up to ten depth passes under the root's existing timer and state allowance.
// Called by both traces and the forward and backward GAP searches.
bool iterativeFastSearch(fpga::Coord from, fpga::Coord destination, size_t max_depth,
                         absl::FunctionRef<bool(size_t, bool &)> attempt,
                         absl::FunctionRef<bool()> stopped);

// Collect the LOCAL nodes unavailable as transit, including packed inputs.
// Called by both traces and GAP search.
NodeMask blockedTransitLocals(fpga::Tile &tile);

// Keep all intermediate leases active through a physical hop.
// Called by TraceRouteForward::next() and TraceRouteBackward::next().
bool withTransitLeases(fpga::Tile &tile, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit);

// Borrow the three direct-connectivity masks for this arrival node.
// Called by TraceRouteForward::next(), with calls in angle_priority.cpp.
ForwardSearchMasks forwardSearchMasks(const fpga::CBType &type,
                                      fpga::CBNodeNameType arrival, int node);
// Follow angle-ranked physical hops and use full search when requested by the caller.
// Called by RouteRepair::searchGap(), RouteRepair::joinGapBackward() and fastSearch().
bool fastSearch(const ForwardRouteSearch &search, const SearchPosition &position,
                const SearchJump *proof = nullptr, bool replaying = false,
                bool *timed_out = nullptr, RouteSearchBudget *shared_budget = nullptr,
                bool direct_only = false);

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
