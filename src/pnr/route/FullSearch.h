#pragma once

#include "Crossbar.h"
#include "RouteVisitLimit.h"
#include <absl/functional/function_ref.h>
#include <functional>
#include <map>
#include <optional>
#include <span>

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
};

// A departure and its optional in-Crossbar bridge.
struct CrossbarExit
{
    int src;
    int local = -1;
    int joint = -1;
    int joint2 = -1;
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

struct SearchPosition
{
    fpga::Tile &tile;
    int dst;
    size_t label;
    int depth = 0;
};

enum class SearchStep
{
    stop,
    done,
    fast,
    full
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
    bool allow_window_exit = false;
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

// Vector enumeration belongs to bounded full search used by Docking and repair.
// Crossbar loading retains ownership of the immutable connectivity tables.
struct FullSearch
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
    // Return the first alias for Docking's route fragments and route tests; delegates the lookup to FullSearch::connNames.
    // Called by Docking::connName().
    static const fpga::CBConnName *
    connName(const fpga::CBType &type, fpga::CBNodeNameType from_type,
             int from_value, fpga::CBNodeNameType to_type, int to_value);
    // Return aliases to Tech's selectConcreteConn, RouteDesign's route validation, and FullSearch::connName.
    // Called by Docking::connNames() and FullSearch::connName().
    static const std::vector<fpga::CBConnName> *
    connNames(const fpga::CBType &type, fpga::CBNodeNameType from_type,
              int from_value, fpga::CBNodeNameType to_type, int to_value);
    // Read the loaded SRC candidates reachable from a typed Crossbar node.
    // Called by Docking::srcNodes(), FullSearch::orderedSrcNodes(), RouteRepair::run(), with calls in fanout_gap_replay.cpp.
    static const std::vector<uint16_t> *srcNodes(const fpga::CBType &type,
                                                 fpga::CBNodeNameType from_type,
                                                 int from_value);
    // Enumerate the mask selector's complete order for bounded Docking callers.
    // Called by Docking::orderedSrcNodes() and FullSearch::orderedSrcNodes().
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
// DriverDockingSearch::blockedStart(), dockGroundingFromSink(), fullSearch(),
// routeBackwardToTakeoff() and visitBackwardPhysicalSources().
// Each visitor result determines whether the remaining numeric interval must be searched.
bool fullSearch(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit);
// Visit set nodes in the requested index range until the visitor accepts one.
// Called by Docking::visitBackwardTerminals(), dockGroundingFromSink(), dockPrivateInputInTile(),
// dockTakeoffFromDriver(), fullSearch(), routeBackwardToTakeoff() and searchDockingLocalPath().
// Set bits identify candidates, but success depends on visiting them in order and testing the callback.
bool fullSearch(const NodeMask &mask, int begin, int end,
                absl::FunctionRef<bool(int)> visit);
// Enumerate a typed numeric candidate set in the Crossbar's selected mask width.
// Called by the forward and backward FullSearch traversals, Docking and Repair.
bool fullSearch(const fpga::CBType &type, fpga::CBNodeNameType kind,
                const NodeMask &mask, absl::FunctionRef<bool(int)> visit);
// Enumerate each eligible direct, JOINT or LOCAL departure, with occupied reuse supplied by the caller.
// Called by fastSearch() for a forward full-search step and by fullSearch() in reverse.
bool fullSearch(fpga::Tile &tile, int dst, const CrossbarSearchLimits &limits,
                absl::FunctionRef<bool(CrossbarExit)> visit, int exact_src = -1,
                bool retained_src = false);
// Gather the DST candidates for one SRC, accounting for unavailable LOCAL relays.
// Called by visitReverseRoute() and RouteRepair::run() before testing exact paths.
NodeMask candidateDstsForSrc(fpga::Tile &tile, int src);
// Follow physical predecessors from a target DST toward a caller-defined join.
// Called by RouteRepair::joinGapBackward().
bool fullSearch(const ReverseRouteSearch &search, fpga::Tile &tile, int dst, int max_hops);
// Find a bridge to a free final DST, including exact shared departures supplied by Repair.
// Called by RouteRepair::searchGap() and RouteRepair::joinGapBackward().
bool findGapBridge(const ReverseRouteSearch &search, const SearchPosition &start,
                   fpga::Tile &finish, const NodeMask &finish_dsts, int max_hops, size_t max_labels,
                   std::optional<absl::FunctionRef<void(fpga::Tile &, int, CrossbarSearchLimits &)>>
                       shared_departures = std::nullopt);
// Search every typed predecessor inside the Grounding window, including resolved LOCAL arcs.
// Called by Docking and recursively by fullSearch().
bool fullSearch(const TypedGroundingSearch &search, const TypedGroundingPath &path,
                std::optional<unsigned> intermediate_nodes_left = std::nullopt);
// Mark an exhausted JOINT when no usable DST or dedicated ingress can feed it.
// Called by visitTypedGroundingPath() and TraceRouteBackward::next().
void markJointDstDeadend(fpga::Tile &tile, int joint,
                        const BackwardResolveIndex *index, RouteSearchBudget *budget,
                        const NodeMask *reserved_joints = nullptr,
                        uint8_t typed_visits = 0);
// Prepend an existing route's physical jumps to an exact reverse trace.
// Called by RouteRepair::joinGapBackward() and fullSearch().
bool fullSearch(std::span<const fpga::Wire> prefix, const SearchJump *suffix,
                absl::FunctionRef<bool(const SearchJump *)> join);
// Check whether both coordinate offsets fit the square search radius.
// Called by DriverDockingSearch::land(), DriverDockingSearch::visitBlockedJumps(),
// TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryFixedDriverDocking(),
// buildBackwardResolveIndex(), dockGroundingFromSink(), dockTakeoffFromDriver(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), routeBackwardToTakeoff(), traceFixedConnection() and withinRepairFullSearch().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius);

} // namespace pnr
