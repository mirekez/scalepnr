#pragma once

#include "RouteEndpoints.h"
#include "RouteDiagnostic.h"
#include "TraceRouteCommon.h"

#include <absl/container/flat_hash_map.h>
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <tuple>
#include <vector>

namespace pnr
{

struct RouteSearchBudget;

// Keep Landing work with the active first physical anchor.
struct TakeoffLandingBudget
{
    size_t per_anchor = 0;
    size_t *remaining = nullptr;
};

// Trace one source-connected anchor toward a movable destination.
// Moving callers try anchors per connection; Basic and Fanouts use the
// forward candidate selector below.
struct TraceRouteForward
{
    // Select angle-ranked candidates for the shared Basic/Fanouts trace.
    // No in-tree callers.
    // The angle-ranked cursor yields one candidate SRC at a time.
    //
    // The caller owns leasing, deadend marking, and unresolved diagnostics.
    static void candidates(fpga::CBType &type, fpga::CBNodeNameType from_type,
                           int from_node, fpga::Coord angle,
                           const NodeMask &allowed,
                           std::vector<uint16_t> &active,
                           std::vector<uint16_t> &unresolved);

    // Each descent leases exact bits in the live tile and restores only those
    // bits as its recursive call unwinds. Committed SRC deadends remain set.
    struct LeaseScope
    {
        fpga::Tile &tile;
        RouteDiagnostic *diagnostic;

        struct Bit
        {
            NodeMask *mask = nullptr;
            int node = -1;
            bool was_set = false;
        };

        std::array<Bit, 4> bits{};
        size_t count = 0;
        bool diagnostic_added = false;

        // Save the diagnostic Tile snapshot for this forward hop.
        // Called by TraceRouteForward::fastSearch() and TraceRouteForward::tryLocalTerminal().
        LeaseScope(fpga::Tile &tile, RouteDiagnostic *diagnostic,
                   TraceRouteForward &trace)
            : tile(tile), diagnostic(diagnostic)
        {
            if (diagnostic)
                diagnostic_added = diagnostic->remember(tile, trace);
        }

        // Reserve a node and remember whether its lease was already present.
        // Called by TraceRouteForward::fastSearch() and TraceRouteForward::tryLocalTerminal().
        void lease(NodeMask &mask, int node)
        {
            if (node < 0)
                return;
            bits[count++] = {&mask, node, mask.testBit(node)};
            mask.setBit(node);
        }

        // Suspend the bits acquired by this hop and leave inherited route leases in place.
        // Called by the destructor and by TracePathLeases at a reached sink.
        // The scope can own several nodes in different masks.
        void release()
        {
            if (!active)
                return;
            for (const auto &bit : std::span{bits}.first(count))
                if (!bit.was_set)
                    bit.mask->clearBit(bit.node);
            active = false;
        }

        // Resume the hop only while its nodes still have the occupancy it observed.
        // Called by TracePathLeases after a rejected sink move.
        // Each node's prior state and reacquisition belong to its own mask.
        bool reacquire()
        {
            for (const auto &bit : std::span{bits}.first(count))
                if (bit.mask->testBit(bit.node) != bit.was_set)
                    return false;
            if (diagnostic_added)
                diagnostic->saved[diagnostic->saved_index.at(&tile)].second = tile.cb;
            for (const auto &bit : std::span{bits}.first(count))
                bit.mask->setBit(bit.node);
            active = true;
            return true;
        }

        // Release temporary hop leases and remove this hop's diagnostic snapshot.
        // Called on scope exit in TraceRouteForward::fastSearch() and TraceRouteForward::tryLocalTerminal().
        ~LeaseScope()
        {
            release();
            if (diagnostic)
                diagnostic->forget(tile, diagnostic_added);
        }

        bool active = true;

    };

    static constexpr int offsets[] = {0, -1, 1, -2, 2, -3, 3, 4};

    // The caller owns sink decisions for the lifetime of one forward trace.
    const RouteEndpoints *docking = nullptr;
    RouteSearchEngine engine = RouteSearchEngine::trace_forward;
    RouteDiagnostic *diagnostic = nullptr;
    size_t max_expansions = 1000000;
    size_t max_hops = std::numeric_limits<size_t>::max();
    bool extend_first_jump_work = false;
    RouteOvershoot overshoot;
    fpga::Tile *join_tile = nullptr;
    int join_dst = -1;
    BackwardResolveIndex *join_incoming = nullptr;
    bool join_component_checked = false;
    const TakeoffPathAccept *accept_join = nullptr;
    // Optional check after the first JUMP of a suffix from an occupied Takeoff.
    const TakeoffPathAccept *accept_first_jump = nullptr;
    // Report paired leases to the caller without changing occupancy during fastSearch.
    using BlockedJump = absl::FunctionRef<void(fpga::Tile &, int, fpga::Tile &, int)>;
    const BlockedJump *blocked_jump = nullptr;
    bool allow_interior_return = false;
    NodeMask root_exclusions;
    NodeMask root_tried;
    std::vector<fpga::Wire> *partial_prefix = nullptr;
    fpga::Coord partial_anchor{-1, -1};
    int partial_dst = -1;
    size_t partial_distance = std::numeric_limits<size_t>::max();
    // The deepest fully exhausted hop is reported independently of any
    // prefix that is long enough to retain for a later routing task.
    struct ExhaustedHop
    {
        fpga::Coord coord;
        fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
        int node = -1;
        size_t depth = 0;
    } exhausted_hop;
    size_t expansions_used = 0;
    bool success = false;
    bool cancelled = false;
    bool budget_exhausted = false;
    // A search root can expire while the caller can still try another anchor.
    bool timed_out = false;
    size_t anchor = 0;
    size_t expanded = 0;
    size_t edge_checks = 0;
    size_t failed_states = 0;
    size_t failure_cache_hits = 0;
    size_t tile_visit_rejects = 0;
    size_t snapshot_lookup_checks = 0;
    // The recursive path becomes the returned route on success.
    std::vector<fpga::Wire> fragments;

    // Run one angle-led trace from the start of a Tile/CB.
    // Called by routeForwardToPlacement(), traceFixedConnection() and traceMovingConnection(), with calls in fanout_gap_replay.cpp.
    bool run(fpga::Tile *tile, fpga::CBNodeNameType type, int node,
             fpga::Coord aim, size_t prefix_size = 0, bool share_arrival_visit = false,
             size_t first_jump_work = 0, const fpga::Coord *forward_origin = nullptr,
             TakeoffLandingBudget *takeoff_landing = nullptr,
             bool *hop_cutoff = nullptr);

    // Record the deepest exhausted hop for failure reporting.
    // Called by TraceRouteForward::fastSearch().
    void rememberExhaustion(fpga::Coord coord, fpga::CBNodeNameType type,
                            int node, size_t depth);

    // Map a coordinate delta to the octant used for LOCAL link priority.
    // Called by CrossbarTraversal::backwardHopChoices() and straightenAnchoredTrees().
    static int direction(fpga::Coord delta)
    {
        const int x = (delta.x > 0) - (delta.x < 0);
        const int y = (delta.y > 0) - (delta.y < 0);
        static constexpr int octants[3][3] = {{7, 6, 5}, {0, -1, 4}, {1, 2, 3}};
        return octants[y + 1][x + 1];
    }

    // Select the mutable lease mask for a typed node.
    // Called by TraceRouteForward::fastSearch() and TraceRouteForward::tryLocalTerminal().
    static NodeMask &node_mask(fpga::Tile &tile, fpga::CBNodeNameType type)
    {
        return type == fpga::CB_NODE_LOCAL   ? tile.cb.local_busy.nodes
               : type == fpga::CB_NODE_JOINT ? tile.cb.joint_busy.nodes
               : type == fpga::CB_NODE_SRC   ? tile.cb.src_busy.nodes
                                             : tile.cb.dst_busy.nodes;
    }

    // Check a learned dead end while allowing a jump that reaches the destination Tile.
    // Called by RouteDesign::repairTaskGapsImpl(), RouteDesign::routeOutTry(),
    // RouteRepair::RepairSuccessorSearch::sourceAvailable(),
    // RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors(),
    // RouteRepair::repairFromSource() and extendTree(), with calls in fanout_gap_replay.cpp.
    // Each physical anchor can have a different Tile and dead-end state.
    //
    // Filter SRC choices; a jump directly into the destination may terminate.
    static bool isDeadend(fpga::Tile &tile, int src, fpga::Coord destination);

    // Mark the SRC as a dead end after exhausting the eligible continuations at every anchor.
    // Called by TraceRouteForward::recordDeadend(), with calls in fanout_gap_replay.cpp.
    // Each physical anchor has its own destination Tile and node to mark or inspect.
    //
    // Mark an incoming SRC only after all successor SRCs are persistently dead. Used only by this trace after a
    // failed continuation.
    static bool markDeadend(fpga::Tile &tile, int src);

    // A marked exit remains a candidate only for an eligible next-hop endpoint.
    // Called by TraceRouteForward::fastSearch().
    // A jump may reach different Tiles and only one may admit the requested terminal.
    bool canFinishJump(fpga::Tile &tile, int src, fpga::Coord aim,
                       RouteSearchBudget *placement_budget) const;

    // Failure replay can read the marks that were visible to the original walk.
    // Called by TraceRouteForward::fastSearch().
    bool markedForTransit(fpga::Tile &tile, int src) const;
    // Report a newly learned mark without deriving it from failed placement probes.
    // Called by TraceRouteForward::fastSearch().
    void recordDeadend(fpga::Tile &tile, int src, size_t depth, size_t cursor);

    // Report an occupied node without changing deadend proof.
    // Called by TraceRouteForward::fastSearch().
    void
    blocked(fpga::Tile &tile, const char *reason,
            std::initializer_list<std::pair<fpga::CBNodeNameType, int>> nodes);

    // Add a typed graph edge to the route under construction.
    // Called by TraceRouteForward::fastSearch() and TraceRouteForward::tryLocalTerminal().
    static void append_arc(std::vector<fpga::Wire> &path, fpga::Coord from,
                           fpga::CBNodeNameType from_type, int from_node,
                           fpga::Coord to, fpga::CBNodeNameType to_type,
                           int to_node)
    {
        fpga::Wire arc;
        arc.type = fpga::Wire::WIRE_ROUTE_EDGE;
        arc.from = from;
        arc.to = to;
        arc.from_node_type = from_type;
        arc.from_node = from_node;
        arc.to_node_type = to_type;
        arc.to_node = to_node;
        path.push_back(arc);
    }

    // Check one selected LOCAL terminal without a same-Tile recursive call.
    // Called by TraceRouteForward::fastSearch().
    bool tryLocalTerminal(fpga::Tile &tile, fpga::CBNodeNameType arrival_type,
                          int arrival, int local, bool terminal_only,
                          size_t cursor, RouteSearchBudget *budget, LocalSearchDepth depth);

    // Ask the caller for bounded Landing from a reached endpoint-window candidate.
    // Called by TraceRouteForward::fastSearch().
    RouteEndpoints::ApproachResult finishApproach(
        fpga::Tile &tile, fpga::CBNodeNameType type, int node,
        bool terminal_only, size_t cursor, RouteSearchBudget *budget);

    using ReentryCounts = absl::flat_hash_map<const fpga::Tile *, size_t>;
    struct TakeoffPruning;
    struct FirstJumpWork;
    // Trace one physical hop through an available LOCAL or JOINT chain.
    // Called by TraceRouteForward::fastSearch() and TraceRouteForward::run().
    bool fastSearch(fpga::Coord start, fpga::Coord aim, fpga::Coord destination,
              size_t &queued, ReentryCounts &reentries,
              fpga::Tile &tile, int node, fpga::CBNodeNameType type,
              long long parent, size_t depth, size_t same_tile_depth,
              RouteSearchBudget *net_budget, size_t depth_limit, size_t expansion_end,
              bool &cutoff, bool terminal_only = false, FirstJumpWork *first_jump_work = nullptr,
              const RoutePlacementBounds *placement_bounds = nullptr,
              TakeoffPruning *pruning = nullptr,
              bool share_direct_work = false,
              const TracePathLeases *trace_leases = nullptr,
              bool *landing_depends_on_departure = nullptr);
};

bool searchFreeTakeoffAnchor(fpga::Tile &driver_tile, const NodeMask &output_locals,
    fpga::Tile &anchor_tile, int anchor_dst, std::vector<fpga::Wire> &prefix,
    size_t &expansions_left, const BackwardTakeoffCancel *cancel,
    const TakeoffPathAccept &accept_prefix, BackwardResolveIndex *incoming, RouteOvershoot overshoot,
    size_t max_hops, const TakeoffPathAccept &finish_prefix, bool *hop_cutoff,
    bool component_checked = false);
// Trace a free Takeoff and reuse a predecessor check made under the same leases.
// Called by fastSearchToTakeoffAnchor(), fastSearchToDirectTakeoffAnchor() and MovedSourceTrunks::planReconnections().

// Trace candidate starts within one expansion allowance and a per-path hop limit.
// Called by RouteDesign::sinkMoving() and traceMovingConnection(), with calls in
// 2.3_trace_forward_moving_destination.cpp, 7.0_moving_destination_find_branch.cpp,
// 7.1_moving_destination_find_place.cpp, backwards_resolve.cpp and moving_test.cpp.
TraceRouteForward routeForwardToPlacement(
    const RouteStartNodes &starts, const RouteEndpoints &docking,
    size_t max_expansions = 0, std::ostream *decisions = nullptr,
    const RouteDiagnostic::Observer &observe = {},
    fpga::Coord aim = {-1, -1}, std::ostream *audit = nullptr,
    RouteDiagnostic::DeadendReplay *deadend_replay = nullptr,
    const std::function<size_t(size_t)> &prefix_size = {},
    RouteSearchEngine engine = RouteSearchEngine::trace_forward,
    size_t max_hops = std::numeric_limits<size_t>::max(),
    bool share_expansions = false, size_t first_jump_work = 0,
    const std::function<size_t(size_t, size_t)> &prepare_anchor = {},
    TakeoffLandingBudget *takeoff_landing = nullptr,
    bool extend_first_jump_work = false,
    const TraceRouteForward::BlockedJump *blocked_jump = nullptr, bool held_endpoints = false);

} // namespace pnr
