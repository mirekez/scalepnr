#pragma once

#include "RoutePreemption.h"

#include <absl/functional/function_ref.h>
#include <array>
#include <chrono>
#include <cstdint>
#include <map>
#include <set>
#include <string_view>

namespace pnr
{
struct BackwardResolveIndex;
}

namespace fpga
{
// Opt-in observations only: counters and numeric expansion identities never
// participate in routing decisions or survive as a routing cache.
enum class RepairCounter : unsigned
{
    gap_calls,
    source_calls,
    two_ended_calls,
    gap_success,
    source_success,
    cancelled,
    gap_expanded,
    source_expanded,
    gap_unique,
    source_unique,
    gap_reexpanded,
    source_reexpanded,
    gap_source_overlap,
    source_cross_call_repeat,
    gap_edges,
    source_edges,
    gap_seen,
    source_seen,
    gap_limit,
    source_limit,
    gap_tile_path_steps,
    source_parent_steps,
    shared_edge_checks,
    owner_checks,
    gap_busy_src,
    gap_busy_dst,
    gap_labels,
    source_labels,
    reused_frontiers,
    stale_source_labels,
    shared_binding_visits,
    shared_source_checks,
    shared_fragment_checks,
    source_probe_expanded,
    source_probe_edges,
    source_probe_parent_steps,
    count
};

inline constexpr std::array<std::string_view, unsigned(RepairCounter::count)>
    repairCounterNames{"gap_calls",
                       "source_calls",
                       "two_ended_calls",
                       "gap_success",
                       "source_success",
                       "cancelled",
                       "gap_expanded",
                       "source_expanded",
                       "gap_unique",
                       "source_unique",
                       "gap_reexpanded",
                       "source_reexpanded",
                       "gap_source_overlap",
                       "source_cross_call_repeat",
                       "gap_edges",
                       "source_edges",
                       "gap_seen",
                       "source_seen",
                       "gap_limit",
                       "source_limit",
                       "gap_tile_path_steps",
                       "source_parent_steps",
                       "shared_edge_checks",
                       "owner_checks",
                       "gap_busy_src",
                       "gap_busy_dst",
                       "gap_labels",
                       "source_labels",
                       "reused_frontiers",
                       "stale_source_labels",
                       "shared_binding_visits",
                       "shared_source_checks",
                       "shared_fragment_checks",
                       "source_probe_expanded",
                       "source_probe_edges",
                       "source_probe_parent_steps"};
inline constexpr std::array<std::string_view, 10> repairPhaseNames{
    "exact_gap_search", "source_fallback", "exact_gap_commit", "source_setup",
    "source_reverse_angle", "source_free_search", "source_short_completion",
    "source_full_completion", "source_takeoff_completion", "source_commit"};

// Phase seconds are exclusive of nested repair calls; totals are cumulative
// in this thread. Differences between reports describe each reporting interval.
struct RepairStatistics
{
    std::array<uint64_t, unsigned(RepairCounter::count)> counters{};
    std::array<double, repairPhaseNames.size()> seconds{};

    // Read the count for a particular repair statistic.
    // Used in basic_grounding_detour.cpp, destination_direct_move.cpp, fanout_complete_input.cpp,
    // fanout_gap_replay.cpp, moving_local_gap_routing.cpp, moving_test.cpp, recursive_moving.cpp and
    // route_region_replay.cpp.
    uint64_t operator[](RepairCounter counter) const
    {
        return counters[unsigned(counter)];
    }

};

// Return the accumulated repair counters and phase timings.
// Used in basic_grounding_detour.cpp, destination_direct_move.cpp, fanout_complete_input.cpp,
// fanout_gap_replay.cpp, moving_local_gap_routing.cpp, moving_test.cpp, recursive_moving.cpp and
// route_region_replay.cpp.
const RepairStatistics &repairStatistics();
// Reset accumulated route-repair counters and phase timings.
// Used in basic_grounding_detour.cpp, destination_direct_move.cpp, fanout_complete_input.cpp,
// fanout_gap_replay.cpp, moving_local_gap_routing.cpp, moving_test.cpp, recursive_moving.cpp and
// route_region_replay.cpp.
void resetRepairStatistics(); // Only between searches, chiefly for regressions.
// Print accumulated repair statistics when repair profiling is enabled.
// Called by RouteDesign::failRouting(), RouteDesign::resetRouteProgressWatchdog() and RouteDesign::routeDesign(), with calls in fanout_gap_replay.cpp.
// Each counter and phase duration has a distinct label and numeric value to print.
void printRepairStatistics(std::ostream &out, std::string_view context);
} // namespace fpga

namespace fpga
{

// Router-owned atomic Grounding preemption: preview returns the complete
// release footprint; commit repeats validation, cuts and schedules victims.
using RepairGroundingPreemption =
    std::function<bool(Tile &sink, int local,
                       const pnr::GroundingTerminalPath &entry, bool commit,
                       std::vector<RouteCutNode> &released)>;
using RepairIncomingSourceVisitor =
    std::function<void(Coord, CBNodeNameType, int)>;
// Physical jump and resolved LOCAL predecessors; no live ownership is cached.
using RepairIncomingSources = std::function<void(
    Coord, CBNodeNameType, int, const RepairIncomingSourceVisitor &)>;

// A first jump checked by RoutePreemption before repair traces its suffix.
struct RepairTakeoff
{
    const Wire &wire;
    const std::vector<RouteCutNode> &released;
    const std::function<bool()> &cut;
    size_t &remaining_states;
};

// Repair one physical binding while preserving its retained route and leases.
struct RouteRepair
{
    // Bind a repair search to its net, binding, cancellation callback and search limits.
    // Called by repairNetRouteGaps().
    //
    // The caller keeps the callbacks alive for the duration of run().
    RouteRepair(rtl::Net &net, size_t binding_index,
                const std::function<bool()> &cancel, size_t max_states,
                int max_hops, const std::function<void(Tile &)> &audit_failure,
                const RepairGroundingPreemption &grounding_preemption,
                const RepairIncomingSources &incoming_sources);

    bool run(pnr::BackwardResolveIndex *reverse_index = nullptr);

    // Trace free jumps from a source-connected prefix to the retained entry or input at any distance.
    // Used by repairFromRetainedFork() before it installs a replacement bridge.
    bool traceFromPrefixLanding(Tile &start, int dst, Tile &target, CBNodeNameType kind,
                                  int node, const NodeMask &reserved, size_t &budget,
                                  std::vector<Wire> &bridge);


    // Shared source-tree search for GAP fallback, initial routing, and audits.
    // Called by RouteDesign::repairTaskGapsImpl(), RouteRepair::run(), auditRouteCompletion(),
    // completeNetRouteFromSource(), previewUnboundNetRoute() and routeUnboundWithPolicies().
    static bool repairFromSource(
        rtl::Net &net, size_t index, const std::function<bool()> &cancel,
        size_t max_states, int max_hops,
        const fpga::RepairGroundingPreemption &grounding_preemption,
        const rtl::NetRouteBinding *unbound = nullptr,
        const std::vector<Wire> *endpoints = nullptr,
        bool existing_takeoff_only = false, bool diagnostic_only = false,
        int cost_scale = 1, std::ostream *diagnostic_log = nullptr,
        bool diagnostic_frontier = false, bool fast_free_probe = true,
        const RepairIncomingSources &incoming_sources = {},
        bool *budget_limited = nullptr,
        bool preview_relocated_source = false,
        const RepairTakeoff *takeoff = nullptr,
        pnr::BackwardResolveIndex *reverse_index = nullptr);

  private:
    using RepairNode = std::tuple<int, int, int, int>;

    struct RepairNodeHash
    {
        // Hash the exact CB node during source repair.
        // Used by the repair frontier, local-exit cache and expansion counters keyed by RepairNode.
        // Each hash step mixes the preceding value with the next coordinate or typed-node field.
        size_t operator()(const RepairNode &node) const noexcept;
    };

    struct RepairSuccessorSearch
    {
        Device &device;
        RepairNode source;
        RepairNode sink;
        Coord aim;
        const std::set<RepairNode> &protected_nodes;
        const std::set<RepairNode> &detached;
        std::ostream *diagnostic = nullptr;
        bool repairing = false;

        // Visit numeric local arcs and physical jump landings until accepted.
        // Called by RouteRepair::RepairSuccessorSearch::collectLocalExits(),
        // RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors() and RouteRepair::repairFromSource().
        // Physical SRC landings are separate device records visited through a cursor.
        bool visitSuccessors(
            const RepairNode &node,
            absl::FunctionRef<bool(const RepairNode &)> visit,
            bool landings_first = false) const;
        // Stream candidates in terminal, angle, and physical fallback order.
        // Called by RouteRepair::repairFromSource().
        // Find a direct physical landing which feeds the retained SRC.
        // Used by visitOrderedSuccessors() for a nearby bound repair.
        std::optional<RepairNode> directRetainedJoin(
            Tile &tile, CBNodeNameType kind, int id, const RepairNode &retained_exit) const;
        bool visitOrderedSuccessors(
            const RepairNode &node, int selected_src, const RepairNode *retained_exit,
            absl::FunctionRef<bool(const RepairNode &, int)> visit);

        // Check live occupancy and persistent deadends for one source-repair goal.
        // Called by RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors().
        bool sourceAvailable(Tile &tile, int src) const;
        // Read or build the topology-only SRC mask for a successor in this Tile.
        // Called by RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors().
        const NodeMask &localExits(const RepairNode &node, Coord origin);
        // Accumulate reachable SRCs through arcs inside one Tile/CB.
        // Called by RouteRepair::RepairSuccessorSearch::collectLocalExits() and RouteRepair::RepairSuccessorSearch::localExits().
        // A reachable exit can lie several typed arcs away, and each successor has its own connectivity.
        void collectLocalExits(
            const RepairNode &node, Coord origin,
            std::array<NodeMask, CB_NODE_DST + 1> &visited,
            NodeMask &exits) const;

        // Existing per-search LOCAL/JOINT reachability masks; never store
        // ownership.
        std::unordered_map<RepairNode, NodeMask, RepairNodeHash> local_exits;
    };

    struct RepairStep
    {
        RepairNode node;
        int parent, hops, cost, goal;

        // Identify this repair step by its node and goal.
        // Called by RouteRepair::repairFromSource().
        std::pair<RepairNode, int> label() const
        {
            return {node, goal};
        }
    };

    struct RepairNodeLease
    {
        NodeMask &mask;
        int node;
        bool was_leased;
        std::set<RepairNode> *reusable_nodes;
        std::set<RepairNode>::node_type reusable_node;
        // Select the mutable lease mask corresponding to a typed repair node.
        // Called by RouteRepair::RepairNodeLease::RepairNodeLease().
        static NodeMask &nodeMask(CBState &state, int kind);
        // Reserve a typed repair node for the current search branch.
        // Called by RouteRepair::repairFromSource().
        RepairNodeLease(Tile &tile, const RepairNode &at,
                        std::set<RepairNode> &protected_nodes,
                        std::set<RepairNode> &detached);
        // Prevent copying the active RepairNodeLease scope.
        // A deleted overload has no call sites.
        RepairNodeLease(const RepairNodeLease &) = delete;
        // Prevent assignment of the active RepairNodeLease scope.
        // A deleted overload has no call sites.
        RepairNodeLease &operator=(const RepairNodeLease &) = delete;
        // Restore the node's prior lease and return its detached reuse entry.
        // Called on scope exit in RouteRepair::repairFromSource().
        ~RepairNodeLease();
    };

    struct SourceEdit
    {
        rtl::Net *net;
        size_t index;
        std::vector<Wire> *route;
        std::vector<Wire> next;
    };

    struct SharedRepairEdge
    {
        Coord to;
        int dst = -1;
        int joint = -1;
        int joint2 = -1;
    };

    struct RepairPhaseTimer
    {
        static thread_local RepairPhaseTimer *current;
        static thread_local uint64_t sequence;
        bool enabled;
        const rtl::Net &net;
        size_t binding;
        const char *phase;
        bool gap, success = false, cancelled = false;
        RepairPhaseTimer *parent = nullptr;
        uint64_t id = 0, revision = 0, route_id = 0;
        std::string route_name;
        RepairStatistics stats;
        std::unordered_map<RepairNode, uint8_t, RepairNodeHash> expanded_nodes;
        std::chrono::steady_clock::time_point start, began;

        // Start timing a repair phase and select the binding for profiling.
        // Called by RouteRepair::repairFromSource() and RouteRepair::run().
        RepairPhaseTimer(const rtl::Net &net, size_t binding, const char *phase,
                         const rtl::NetRouteBinding *unbound = nullptr,
                         bool observe = true);
        // Finish phase accounting and record the final repair outcome.
        // Called on scope exit in RouteRepair::repairFromSource() and RouteRepair::run().
        // Per-phase and per-counter differences must be accumulated under their respective indices.
        ~RepairPhaseTimer();
        // Add a count to the selected repair statistic when profiling is active.
        // Called by RouteRepair::RepairPhaseTimer::RepairPhaseTimer(), RouteRepair::RepairPhaseTimer::expand(),
        // RouteRepair::RepairPhaseTimer::~RepairPhaseTimer(), RouteRepair::collectSharedRepairEdges(),
        // RouteRepair::next(), RouteRepair::repairFromSource() and RouteRepair::run().
        void add(RepairCounter counter, uint64_t amount = 1);
        // Record a search expansion and track which repair nodes were expanded.
        // Called by RouteRepair::next(), RouteRepair::repairFromSource() and RouteRepair::traceNearbyGapBackward().
        void expand(const RepairNode &node);
        // Accumulate elapsed time for the active repair phase.
        // Called by RouteRepair::RepairPhaseTimer::RepairPhaseTimer(), RouteRepair::RepairPhaseTimer::next() and RouteRepair::RepairPhaseTimer::~RepairPhaseTimer().
        void pause(std::chrono::steady_clock::time_point now);
        // End the previous profiling interval and start the named repair phase.
        // Called by RouteRepair::repairFromSource() and RouteRepair::run().
        void next(const char *phase);
    };

    // A cut binding's fixed driver, shared search allowance and eligibility checks.
    struct RetainedSourceTrace
    {
        const RepairNode &source;
        pnr::BackwardResolveIndex &index;
        const std::function<bool()> &cancel;
        absl::FunctionRef<bool(const RepairNode &, const RepairNode &)> allowed;
        RepairPhaseTimer &timer;
        size_t remaining;

        bool connect(std::span<const RepairNode> suffix, const std::set<RepairNode> &detached,
                     int max_hops, std::vector<RepairNode> &path);
        bool next(Tile &tile, int src, int hops_left, bool takeoff_only,
                  std::vector<RepairNode> &path, int retained_dst = -1);
        bool fromLanding(Tile &tile, int dst, int hops_left, std::vector<RepairNode> &path,
                         bool driver_only = false);
    };

    struct GapStep
    {
        Tile *tile;
        int dst, parent, depth;
        Wire edge;
        int local_relay = -1;
    };

    struct GapEdit
    {
        rtl::Net *net;
        std::vector<Wire> *route;
        std::vector<Wire> next;
    };

    using SharedRepairEdges = std::array<SharedRepairEdge, CB_MAX_NODES>;

    // One missing segment. The label history serves the search budget, path
    // reconstruction and diagnostics. A recursive call owns its own cursor.
    struct GapSearch
    {
        const Wire &gap;
        Tile &finish;
        const rtl::NetRouteBinding &binding;
        RepairPhaseTimer &timer;
        RouteOwnerQueries &owner_queries;
        const std::function<bool()> &cancelled;
        NodeMask reserved_terminal_joints;
        bool terminal_tail;
        bool new_start;
        bool debug_repair;
        size_t label_limit;
        bool angle_from_fork = false;
        std::vector<GapStep> steps;
        // Active DSTs grouped by Tile. A nonzero value identifies the
        // child label that records this DST's outgoing hop.
        std::map<std::tuple<int, int, int>, size_t> path_departures;
        int reached = -1;
        Wire grounding;

        // Read the selected jumps in driver-to-sink order.
        // Used by run() and traceFromPrefixLanding() once next() reaches the boundary.
        void buildBridge(std::vector<Wire> &bridge) const;

        // Reused only for the last expanded incoming DST.
        SharedRepairEdges shared_edges{};
        NodeMask shared_sources;
        Tile *shared_tile = nullptr;
        int shared_dst = -1;
    };

    // One physical jump and its optional LOCAL bridge in a retained-DST proof.
    struct GapHop
    {
        int src;
        Tile &landing;
        int dst;
        const GapHop *suffix;
        int local_relay = -1;
    };

    // Trace from the retained DST to the landing where the forward path entered its repair window.
    // Called by RouteRepair::next().
    void traceNearbyGapBackward(GapSearch &search, size_t anchor_index);
    // Search forward from the current repair DST to the retained boundary.
    // Called by RouteRepair::next(), RouteRepair::run() and RouteRepair::traceNearbyGapBackward().
    bool next(GapSearch &search, size_t i, const GapHop *hop = nullptr,
              bool replaying = false);

    // Build a typed repair-node key from Tile coordinates and a node number.
    // Called by RouteRepair::RepairSuccessorSearch::sourceAvailable(), RouteRepair::next(),
    // RouteRepair::repairFromSource(), RouteRepair::run() and RouteRepair::traceNearbyGapBackward().
    static RepairNode repairNode(Coord at, int type, int node);
    // Extract the Tile coordinates from a repair-node key.
    // Called by RouteRepair::RepairSuccessorSearch::localExits(),
    // RouteRepair::RepairSuccessorSearch::sourceAvailable(),
    // RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors() and RouteRepair::repairFromSource().
    static Coord repairCoord(const RepairNode &node);
    // Numeric expansion needs one lease bit, not a copy of the 4096-bit mask.
    // Called by RouteRepair::repairFromSource() and RouteRepair::run().
    static bool repairNodeLeased(const CBState &state, int kind, int id);
    // Read the active trace at each decision so a deadline window can start Write selected repair decisions and their live Tile snapshots.
    // Called by RouteRepair::next(), RouteRepair::repairFromSource() and RouteRepair::run().
    // Each reported endpoint has its own typed node and coordinate.
    static void traceRepairDecision(std::string_view phase,
                                    const RepairNode &from,
                                    const RepairNode &to,
                                    std::string_view result);
    // Find the exact departures already carried by the physical source at this DST.
    // Called by RouteRepair::next().
    static void collectSharedRepairEdges(Tile &tile, int dst,
                                         const rtl::NetRouteBinding &source,
                                         NodeMask &found, SharedRepairEdges &edges);

    rtl::Net &net;
    size_t binding_index;
    const std::function<bool()> &cancel;
    size_t max_states;
    int max_hops;
    const std::function<void(Tile &)> &audit_failure;
    const RepairGroundingPreemption &grounding_preemption;
    const RepairIncomingSources &incoming_sources;

    static thread_local RepairStatistics statistics;
    // Return the accumulated repair counters and phase timings.
    // Used in basic_grounding_detour.cpp, destination_direct_move.cpp, fanout_complete_input.cpp,
    // fanout_gap_replay.cpp, moving_local_gap_routing.cpp, moving_test.cpp, recursive_moving.cpp and
    // route_region_replay.cpp.
    friend const RepairStatistics &repairStatistics();
    // Reset accumulated route-repair counters and phase timings.
    // Used in basic_grounding_detour.cpp, destination_direct_move.cpp, fanout_complete_input.cpp,
    // fanout_gap_replay.cpp, moving_local_gap_routing.cpp, moving_test.cpp, recursive_moving.cpp and
    // route_region_replay.cpp.
    friend void resetRepairStatistics();
    // Print accumulated repair statistics when repair profiling is enabled.
    // Called by RouteDesign::failRouting(), RouteDesign::resetRouteProgressWatchdog() and RouteDesign::routeDesign(), with calls in fanout_gap_replay.cpp.
    // Each counter and phase duration has a distinct label and numeric value to print.
    friend void printRepairStatistics(std::ostream &out, std::string_view context);
};

// Reconnect retained islands with ordinary angle-priority tracing. Optional
// preemption applies ONLY to terminal Grounding on a fully validated
// source-to-sink path. Optional incoming_sources must enumerate ALL physical
// predecessors, allowing a proven foreign-owned DST ingress cut to bypass an
// impossible free gap search.
inline constexpr size_t DEFAULT_ROUTE_REPAIR_STATES = 262144;
// Run gap repair for the requested binding under the caller's limits and preemption policy.
// Called by RouteDesign::repairTaskGapsImpl(), with calls in 5.2_join_retained_fragment.cpp,
// 6.1_close_nearby_gap.cpp, 6.2_finish_source_restart_preemption.cpp, basic_grounding_detour.cpp,
// fanout_complete_input.cpp, fanout_docking_owner.cpp, fanout_gap_replay.cpp, fanout_shared_terminal_gap.cpp,
// fanout_source_priority.cpp, moving_test.cpp, partial_preemption.cpp and source_fallback_precedence.cpp.
bool repairNetRouteGaps(
    rtl::Net &net, size_t binding_index,
    const std::function<bool()> &cancelled = {},
    size_t max_states = DEFAULT_ROUTE_REPAIR_STATES, int max_hops = 200,
    const std::function<void(Tile &)> &audit_failure = {},
    const RepairGroundingPreemption &grounding_preemption = {},
    const RepairIncomingSources &incoming_sources = {});
// Preliminary Moving completion from the actual source of a retained GAP.
// Called by RouteDesign::repairTaskGapsImpl(), with calls in 6.2_finish_source_restart_preemption.cpp, fanout_gap_replay.cpp and moving_test.cpp.
//
// Free angle-led tracing precedes validated terminal preemption; failed tracing preserves leases and bindings
// but may mark exhausted SRCs as deadends. Physical predecessor information must not select a different fabric
// engine. Only bounded Grounding/Takeoff completion may use combinatorial search.
bool completeNetRouteFromSource(
    rtl::Net &net, size_t binding_index, const std::function<bool()> &cancelled,
    size_t max_states, int max_hops,
    const RepairGroundingPreemption &preemption,
    const RepairIncomingSources &incoming_sources = {});
// Read-only whole-source diagnostic.
// Called by RouteDesign::failRouting() and RouteRepair::run(), with calls in fanout_gap_replay.cpp,
// fanout_shared_input_repair.cpp, fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp,
// moving_local_gap_routing.cpp and source_boundary_restarts.cpp.
//
// Reports paths to retained gap ends and the sink using loaded topology; never preempts foreign owners. When
// true, preserve_inputs forbids a second input into any retained same-source node. Returns whether the sink is
// reached, not whether a route was committed.
bool auditNetRouteReachability(rtl::Net &net, size_t binding_index,
                               std::ostream &out, bool preserve_inputs = true,
                               size_t max_states = 1000000);
// Same read-only search for a task which has no stored route yet.
// Called by RouteDesign::failRouting() and auditMovingInputFailure(), with calls in basic_detour.cpp,
// basic_free_detour.cpp, basic_grounding_detour.cpp, basic_local_templates.cpp, basic_search_budget.cpp,
// basic_transit_local.cpp, fanout_gap_replay.cpp, fanout_search_budget.cpp, fanout_transit_local.cpp,
// moving_test.cpp, moving_tile_reentry.cpp and source_candidate_inputs.cpp.
//
// The two WIRE_TILE_PIN endpoints and source identity are inspected, never registered.
bool auditUnroutedReachability(rtl::Net &net,
                               const rtl::NetRouteBinding &endpoints,
                               const Wire &source, const Wire &sink,
                               std::ostream &out, size_t max_states = 1000000);
// Read-only replay at the ACTUAL failure snapshot, without a net-name filter.
// Called by RouteDesign::failRouting(), with calls in basic_detour.cpp, fanout_gap_replay.cpp and source_candidate_inputs.cpp.
//
// Records a bounded frontier and, if needed, a larger preview-only completion. A true result is a witness,
// never a committed route or victim cut. Existing bindings retain their private-tail ownership and gap context.
bool auditRouteCompletion(rtl::Net &net, const rtl::NetRouteBinding &endpoints,
                          const Wire &source, const Wire &sink,
                          std::ostream &out,
                          const RepairGroundingPreemption &preemption = {},
                          size_t frontier_states = 65536,
                          size_t probe_states = 4000000, int max_hops = 200,
                          bool capture_probe_frontier = false);
// Last-resort completion of an unbound task through arbitrary numeric CB
// edges (including internal LOCAL bridges). Reuses angle-priority source
// tracing; Tries free paths first; optional bounded Grounding/Takeoff
// preemption uses the same complete-path validation as repairs. Never a
// placeholder binding.
inline constexpr std::array<size_t, 4> UNBOUND_ROUTE_STATE_BUDGETS{
    32768, 65536, 131072, 524288};
// Route an unbound sink from its physical source under the selected search policies.
// Used in basic_detour.cpp, basic_free_detour.cpp, basic_grounding_detour.cpp, basic_local_templates.cpp,
// basic_search_budget.cpp, fanout_gap_replay.cpp, fanout_numeric_grounding.cpp, fanout_numeric_seed.cpp,
// fanout_search_budget.cpp, fanout_transit_local.cpp, moving_test.cpp, moving_tile_reentry.cpp,
// repair_trace_snapshots.cpp, source_candidate_inputs.cpp and source_fallback_precedence.cpp.
//
// Supplying incoming_sources does not change angle priority or start a second reverse frontier. Combinatorial
// tracing is restricted to endpoint docking. Optional budget_limited reports whether any production frontier
// rejected a state for lack of space. A non-cancelled false result without that flag is exhausted at this
// topology/occupancy, persistent deadends and hop limit, not a reason to raise budgets.
bool routeUnboundNetFromSource(
    rtl::Net &net, const rtl::NetRouteBinding &endpoints, const Wire &source,
    const Wire &sink, const std::function<bool()> &cancelled = {},
    size_t max_states = 32768, int max_hops = 200,
    const RepairGroundingPreemption &grounding_preemption = {},
    const RepairIncomingSources &incoming_sources = {},
    bool *budget_limited = nullptr);

// Read-only complete-path probe for a proposed SOURCE relocation, whose old source tree will be invalidated on commit.
// Used in destination_output_island.cpp.
//
// Its same-source owned nodes may be reused/repointed. No leases, bindings or victims are changed. A limited
// negative is unknown, not proof that the placement is impossible. Preemption callbacks are preview-only.
bool previewUnboundNetRoute(rtl::Net &net,
                            const rtl::NetRouteBinding &endpoints,
                            const Wire &source, const Wire &sink,
                            const std::function<bool()> &cancelled,
                            size_t max_states, int max_hops,
                            const RepairGroundingPreemption &preemption,
                            bool *budget_limited);
} // namespace fpga

namespace pnr
{

// Numeric route nodes used by the scheduler's routing diagnostics.
// Called by RouteDesign::routeTaskBatch(), RouteDesign::unrouteSourceTree() and logMalformedRouteTrees().
// Node order comes from the sequence of route fragments.
std::vector<std::string> routeTreeNodes(const std::vector<fpga::Wire> &route);

} // namespace pnr
