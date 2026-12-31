#pragma once

#include <cstdlib>

#include <algorithm>
#include <array>
#include <absl/container/inlined_vector.h>

#include "FastSearch.h"
#include "LocalSearch.h"
#include "RoutePreemption.h"

#include "NodeMask.h"
#include "Device.h"
#include "Wire.h"

#include <functional>
#include <limits>
#include <map>
#include <iosfwd>
#include <optional>
#include <span>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace fpga
{
struct Device;
}

namespace pnr
{

// Bound duplicate suppression, not routing depth.
// Called by reverseFastSearchToAnchor(), with calls in endpoint_search.cpp.
//
// Older duplicates may remain; they must never cause a distinct frontier position or bridge to be discarded.
template <typename Entry>
std::span<Entry> recentSearchEntries(std::vector<Entry> &entries)
{
    constexpr size_t lookback = 16;
    return std::span<Entry>(entries).last(
        entries.size() < lookback ? entries.size() : lookback);
}

struct BackwardResolveKey
{
    int x = 0;
    int y = 0;
    int dst = -1;

    // Order reverse arrivals by Tile coordinates and DST.
    // No in-tree callers.
    bool operator<(const BackwardResolveKey &other) const
    {
        if (x != other.x)
        {
            return x < other.x;
        }

        if (y != other.y)
        {
            return y < other.y;
        }

        return dst < other.dst;
    }

    // Test whether two keys identify the same Tile and DST.
    // Used for key equality in the backward arrival indexes and anchor sets.
    bool operator==(const BackwardResolveKey &other) const
    {
        return x == other.x && y == other.y && dst == other.dst;
    }

};

struct BackwardResolveKeyHash
{
    // Hash a Tile coordinate and DST for reverse-arrival lookup.
    // Used by the backward arrival indexes and anchor sets keyed by BackwardResolveKey.
    size_t operator()(const BackwardResolveKey &key) const
    {
        size_t hash = static_cast<size_t>(static_cast<uint32_t>(key.x));
        hash = hash * 0x9e3779b1U + static_cast<uint32_t>(key.y);
        return hash * 0x9e3779b1U + static_cast<uint32_t>(key.dst);
    }

};

using fpga::BackwardLocalKey;
using fpga::BackwardLocalKeyHash;
using fpga::BackwardLocalSource;
using fpga::BackwardLocalSources;

// Read-only direction masks and direct Crossbar arcs shared by angle traces.
// Constructed by RouteEndpoints outside the recursive search stack.
struct BackwardTraceIndex
{
    bool prepared = false;
    bool complete_local_topology = false;
    std::unordered_map<const fpga::CBType *, BackwardCrossbarMasks> crossbars;
    std::unordered_map<const fpga::Tile *,
                       fpga::CBType::StateTable>
        dst_directions;
};

struct BackwardResolveIndex
{
    BackwardTraceIndex trace;
    BackwardLocalSources local_incoming;
    std::unordered_map<BackwardResolveKey, std::vector<BackwardResolveSource>,
                       BackwardResolveKeyHash>
        sources;
    int mapping_scan_count = 0;
    int mapping_reaches_count = 0;
    fpga::Coord center;
    int radius = 0;
    fpga::Device *device = nullptr;
    bool filter_indexed_sources = false;
    bool allow_external_sources = true;

    bool completeTopology() const { return (device && allow_external_sources) || trace.complete_local_topology; }
    bool jumpsStayOnRoutingTiles() const { return device && device->jumps_stay_on_routing_tiles; }
    const BackwardLocalSources &incomingLocals() const
    {
        if (device) return device->incoming_local_sources;
        return local_incoming;
    }
    const DirectionMasks *incomingDirections(const fpga::Tile &tile) const
    {
        if (device)
        {
            if (!tile.cb_type || tile.cb_type->incoming_dsts_by_direction.values.empty())
                return nullptr;
            return &tile.cb_type->incoming_dsts_by_direction;
        }
        const auto &directions = trace.dst_directions;
        const auto found = directions.find(&tile);
        return found == directions.end() ? nullptr : &found->second;
    }
    const BackwardCrossbarMasks *reverseMasks(const fpga::CBType &type) const
    {
        if (device) return type.backward_masks.get();
        const auto &crossbars = trace.crossbars;
        const auto found = crossbars.find(&type);
        return found == crossbars.end() ? nullptr : &found->second;
    }
};

// Resolve every numeric SRC mapping in a bounded grid region and index it by the destination tile and DST node reached by that source.
// Called by RouteDesign::backwardResolveIndex(), visitLanding() and routeBackwardToTakeoff(), with calls in
// 1.1_start_from_local_also_preemption.cpp, 1.2_trace_backward.cpp, 4.1_fixed_driver_takeoff.cpp,
// backwards_resolve.cpp, endpoint_search.cpp, fanout_gap_replay.cpp, source_candidate_inputs.cpp and
// subtype_test.cpp.
BackwardResolveIndex buildBackwardResolveIndex(
    fpga::Device &device, fpga::Coord center, int radius,
    const std::function<bool(const fpga::Coord &)> &include_source = {});

// Borrow incoming JUMPs in their indexed physical order.
// Called by TraceRouteBackward::incomingJumps(), canPlaceAtReverseAnchor() and recordBackwardDstBlock().
std::span<const BackwardResolveSource> indexedBackwardSources(
    const BackwardResolveIndex &index, const BackwardResolveKey &key);

// Incoming JUMPs for one DST, borrowed from a fixture index or decoded into the caller's frame.
struct BackwardSources
{
    std::span<const BackwardResolveSource> indexed;
    absl::InlinedVector<BackwardResolveSource, 4> decoded;

    std::span<const BackwardResolveSource> operator*() const
    {
        return decoded.empty() ? indexed : std::span<const BackwardResolveSource>(decoded);
    }
    explicit operator bool() const { return !(**this).empty(); }
    const BackwardSources *operator->() const { return this; }
    size_t size() const { return (**this).size(); }
    bool empty() const { return (**this).empty(); }
    const BackwardResolveSource &front() const { return (**this).front(); }
    auto begin() const { return (**this).begin(); }
    auto end() const { return (**this).end(); }
};

// Resolve one arrival's incoming JUMPs and optionally filter them by the search bounds.
// Called by Landing, Takeoff, Moving, preemption and backward-route diagnostics.
BackwardSources resolveBackwardSources(const BackwardResolveIndex &index,
                                       const BackwardResolveKey &key,
                                       bool include_external_sources = false);

struct BackwardJoinAttempt
{
    int target_dst = -1;
    std::string result;
    std::vector<fpga::Wire> fragments;
};

// Diagnostic anchor associated with a terminal seed or occupied boundary.
struct ReverseJoinFrontierNode
{
    fpga::Coord coord;
    int dst = -1;
    int depth = 0;
};

// One occupied Takeoff jump with a proven free suffix.
struct BlockedTakeoff
{
    bool valid = false;
    bool joins_frontiers = false;
    // Diagnostic frontier from a blocked terminal is not a one-cut route proof.
    bool blocked_terminal = false;
    fpga::Coord tile;
    int dst = -1;
    int src = -1;
    int joint = -1;
    int joint2 = -1;
    fpga::Coord anchor_tile;
    int anchor_dst = -1;
    bool dst_busy = false;
    bool src_busy = false;
    bool joint_busy = false;
    bool joint2_busy = false;
    std::vector<fpga::Wire> forward_prefix;
    std::vector<fpga::Wire> backward_suffix;
};

struct ReverseJoinResult
{
    bool success = false;
    std::vector<fpga::Wire> fragments;
    bool blocked_terminal_reachable = false;
    // Complete geometric path to the blocked terminal, for full replacement
    // validation before any of its transit owners are cut.
    std::vector<fpga::Wire> blocked_terminal_fragments;
    int blocked_dst = -1;
    int blocked_pin = -1;
    int blocked_joint = -1;
    int blocked_joint2 = -1;
    int target_seed_count = 0;
    int target_entry_count = 0;
    int target_busy_count = 0;
    int forward_push_count = 0;
    int backward_push_count = 0;
    int forward_pop_count = 0;
    int backward_pop_count = 0;
    int backward_mapping_scan_count = 0;
    int backward_mapping_reaches_count = 0;
    int backward_missing_prev_dst_count = 0;
    int backward_topology_reject_count = 0;
    int backward_busy_reject_count = 0;
    int backward_seen_reject_count = 0;
    int backward_deadend_count = 0;
    int backward_deadend_reject_count = 0;
    size_t tile_visit_reject_count = 0;
    std::vector<ReverseJoinFrontierNode> forward_frontier;
    std::vector<ReverseJoinFrontierNode> backward_frontier;
    std::vector<BlockedTakeoff> blocked_bridges;
    std::vector<BackwardJoinAttempt> backward_attempts;
};

// One source-local takeoff selected by a route-guided placement probe.
struct BackwardTakeoffChoice
{
    int local = -1;
    int joint = -1;
    int joint2 = -1;
    // False means the callback had no physical placement candidate at this
    // numeric frontier, so the visit must not consume the expensive-probe
    // budget.
    bool counts_toward_probe_limit = true;
    // Exact local arcs for a Takeoff that has no compact wire representation.
    std::vector<fpga::Wire> local_edges;
};

// The route-vector offset of each retained numeric DST.
using RouteAnchorOffsets = std::map<std::pair<fpga::Tile *, int>, size_t>;

// A complete free route discovered from a destination pin back to a source
// tile whose local resource placement was accepted by the caller.
struct BackwardTakeoffRoute
{
    bool success = false;
    // A fully free typed chain from the mapped input reaches a physically
    // arriving DST. This includes ordinary DST->LOCAL terminals, even if the
    // later SRC trace fails; it is not an ingress-relocation diagnosis.
    bool free_terminal_ingress = false;
    // A caller released an exact transit boundary; restart with fresh leases.
    bool completed_from_anchor = false;
    // The mapped sink has no free ingress under this occupancy and index radius.
    bool free_terminal_ingress_disconnected = false;
    size_t anchor_id = 0;
    fpga::Tile *source_tile = nullptr;
    int source_src = -1;
    BackwardTakeoffChoice takeoff;
    // Driver-originated RouteEndpoints completed the route at the fixed placement.
    bool used_fixed_takeoff = false;
    bool takeoff_needs_preemption = false;
    std::vector<fpga::Wire> fragments;
    // Unleased attempted path from the last blocked hop (or deepest free
    // frontier when no occupied hop was seen) to the target.
    std::vector<fpga::Wire> diagnostic_fragments;
    size_t expanded = 0;
    size_t expansions_used = 0;
    size_t incoming_edges = 0;
    size_t failed_states = 0;
    size_t failure_cache_hits = 0;
    size_t source_neighborhood_edges = 0;
    size_t probe_calls = 0;
    size_t probe_candidates_scanned = 0;
    size_t takeoff_candidates = 0;
    size_t anchor_candidates = 0;
    size_t tile_visit_reject_count = 0;
    size_t probe_offset_used = 0;
    size_t blocked_reverse_edges = 0;
    // First blocked numeric alternative, for reverse trace diagnostics.
    std::vector<fpga::RouteCutNode> blocked_reverse_cut;
    bool expansion_limit_reached = false;
    size_t remaining_frontier = 0;
    size_t diagnostic_incoming_sources = 0;
    size_t diagnostic_all_sources = 0;
    size_t diagnostic_window_sources = 0;
    bool diagnostic_uses_loaded_topology = false;
    int diagnostic_depth = -1;
    bool diagnostic_depth_limit_reached = false;
    size_t diagnostic_previous_dsts = 0;
    size_t diagnostic_free_previous_dsts = 0;
    size_t diagnostic_children = 0;
    // Last blocked reverse hop, falling back to the deepest explored frontier.
    fpga::Tile *failure_tile = nullptr;
    int failure_dst = -1;
};

// Count physical entrances to each Crossbar on the active path and reject the fourth.
// Called by reverseFastSearchToAnchor(), materializeBlockedTakeoff() and routeBackwardToTakeoff(), with calls in endpoint_search.cpp.
// Visit counts depend on where one ordered fragment crosses into the next Tile.
bool combinatorialRouteVisitsValid(const std::vector<fpga::Wire> &route,
                                   unsigned max_visits = COMBINATORIAL_TILE_VISIT_LIMIT);

using BackwardTakeoffProbe =
    std::function<bool(fpga::Tile &, int, BackwardTakeoffChoice &)>;
using BackwardBlockedTakeoffProbe =
    std::function<bool(fpga::Tile &, int, fpga::Tile &, int,
                       BackwardTakeoffChoice &)>;
// Check transit ownership on the exact driver Takeoff during the reverse trace.
// The traced anchor already has a lease from the active backward suffix.
using FixedTakeoffPreemptionProbe = std::function<bool(const fpga::Wire &, bool traced_anchor)>;
using TakeoffPathAccept = std::function<bool(std::span<const fpga::Wire>)>;
// Materialize the proposed trunk only after cheap placement/takeoff checks.
// The returned path is local to this probe; changing the choice updates
// takeoff.
using BackwardTakeoffPath = std::function<const std::vector<fpga::Wire> &(
    const BackwardTakeoffChoice &)>;
using BackwardTakeoffPathProbe = std::function<bool(
    fpga::Tile &, int, BackwardTakeoffChoice &, const BackwardTakeoffPath &)>;
using BackwardTakeoffCancel = std::function<bool()>;
using BackwardTakeoffStateView =
    std::unordered_map<fpga::Tile *, fpga::CBState>;

// Link the temporary leases of one active forward or backward branch.
struct TracePathLeases
{
    const TracePathLeases *parent;
    absl::FunctionRef<void()> release;
    absl::FunctionRef<bool()> reacquire;
    mutable bool available = true;

    // Suspend trace leases before a real placement attempt and recover the rejected suffix if still free.
    // Called by both directional traces and recursively by each active hop.
    bool withLiveLeases(absl::FunctionRef<bool()> visit) const
    {
        release();
        const bool accepted = parent ? parent->withLiveLeases(visit) : visit();
        if (!accepted)
            available = (!parent || parent->available) && reacquire();
        return accepted;
    }
};

// Own endpoint decisions for forward sink docking and backward driver takeoff.
// The trace retains route traversal, leases, and deadend proof.
// Carry terminal nodes and the fixed suffix into the reverse source walk.
// Encode one directed arc in the common typed route representation.
// Called by appendRouteEdge() and typedEndpointEdge().
inline fpga::Wire makeRouteEdge(fpga::Coord from, fpga::CBNodeNameType from_type, int from_node,
                                fpga::Coord to, fpga::CBNodeNameType to_type, int to_node)
{
    fpga::Wire edge;
    edge.type = fpga::Wire::WIRE_ROUTE_EDGE;
    edge.from = from;
    edge.to = to;
    edge.from_node_type = from_type;
    edge.from_node = from_node;
    edge.to_node_type = to_type;
    edge.to_node = to_node;
    return edge;
}

// Append one typed arc in the traversal order of the caller.
// Called by fastForwardSearch(), tryLocalTerminal() and fastBackwardSearch().
inline void appendRouteEdge(std::vector<fpga::Wire> &path,
                            fpga::Coord from, fpga::CBNodeNameType from_type, int from_node,
                            fpga::Coord to, fpga::CBNodeNameType to_type, int to_node)
{
    path.push_back(makeRouteEdge(from, from_type, from_node, to, to_type, to_node));
}

struct BackwardTerminalIngress
{
    fpga::Tile *tile;
    int dst;
    int pin;
    std::vector<LocalSearchNode> nodes;
    std::vector<fpga::Wire> suffix;
    const TracePathLeases *trace_leases = nullptr;
};


struct RouteEndpoints
{
    // Preserve the compact wire representation for paths through zero to two JOINTs.
    // Called by RouteDesign::sinkMoving() and RouteDesign::routeOutTry().
    static std::optional<LocalPath> compactEndpointPath(const LocalNodePath &path);
    // Emit the exact internal arcs in physical route order.
    // Called by traceMovingConnection(), RouteDesign::sinkMoving(), RouteDesign::routeOutTry() and appendLocalEndpointEdges().
    static void appendLocalEndpointEdges(const LocalNodePath &path,
                                         LocalSearchDirection direction,
                                         std::vector<fpga::Wire> &edges);
    // A reverse mark can be bypassed only for a legal next-hop driver placement.
    // Called by TraceRouteBackward::fastBackwardSearch().
    bool canPlaceAtReverseAnchor(fpga::Tile &tile, int dst,
                                  const BackwardResolveIndex &index) const;

    // Retain eligible occupied endpoints for the caller's preemption pass.
    // Called by TraceRouteBackward::fastBackwardSearch().
    void recordBackwardSourceBlock(BackwardTakeoffRoute &result,
                                   fpga::Tile &tile, int src) const;
    // A blocked reverse DST matters only if its next Tile can host the driver.
    // Called by TraceRouteBackward::fastBackwardSearch().
    void recordBackwardDstBlock(BackwardTakeoffRoute &result, fpga::Tile &tile,
                                int dst, BackwardResolveIndex &index) const;

    // Follow a longer typed chain until it reaches a source-connected DST.
    struct TerminalSearch
    {
        const RouteEndpoints *docking = nullptr;
        const std::function<bool(const BackwardTerminalIngress &)> &visitor;
        size_t &remaining_expansions;
        const NodeMask &reserved_terminal_joints;
        const std::array<NodeMask, fpga::CB_NODE_DST + 1> &reachable_from_ingress;

        // Append terminal nodes from the root through the selected entry.
        // Called by TerminalSearch::enter() and recursively by appendNodes().
        static void appendNodes(const LocalNodePath &path,
                                std::vector<LocalSearchNode> &nodes);
        // Materialize the directed terminal suffix and its mapped input pin.
        // Called by TerminalSearch::enter() and retainTypedDiagnostic().
        static void appendSuffix(const LocalNodePath &path,
                                 fpga::Tile &target, int pin,
                                 std::vector<fpga::Wire> &suffix);
        // Keep the longest diagnostic fragment sequence reached by this search.
        // Called by TerminalSearch::run() and its predecessor callback.
        static void retainTypedDiagnostic(
            const LocalNodePath &path, const LocalSearchNode *blocked,
            fpga::Tile &target, int pin, BackwardTakeoffRoute &result);
        // Match a typed ingress against the already tried compact paths.
        // Called by TerminalSearch::run().
        static bool triedCompactPath(int dst, const LocalNodePath &path,
                                     fpga::Tile &target, int pin);
        // Check live occupancy and packed-input reservations on a predecessor.
        // Called by TerminalSearch::run().
        bool available(const LocalSearchNode &node, fpga::Tile &target,
                       int pin) const;
        // Find the minimum typed Landing length from each reachable node to a DST.
        // Called by landing_detail::visitFreeLanding() before the first fixed-driver typed pass.
        void buildDepthBounds(fpga::Tile &target, const NodeMask &pins,
                              BackwardResolveIndex &index, const RouteOvershoot *overshoot,
                              fpga::Coord corridor_target, BackwardRouteDepth &depth) const;
        // Offer a physical DST entry to the reverse trace and charge the search budget.
        // Called by TerminalSearch::run().
        SearchStep enter(const LocalNodePath &path, fpga::Tile &target,
                         BackwardResolveIndex &index, std::ostream *decisions,
                         BackwardTakeoffRoute &result, bool &stopped, int pin,
                         BackwardRouteDepth *depth) const;
        // Hand the mapped input to bounded combinational Landing search.
        // Called by landing_detail::visitFreeLanding().
        bool run(fpga::Tile &target, BackwardResolveIndex &index,
                 std::ostream *decisions, BackwardTakeoffRoute &result,
                 bool &stopped, int pin, fpga::Coord corridor_target,
                 const RouteOvershoot *overshoot, const NodeMask &physical_joints,
                 absl::FunctionRef<bool()> external_ingress_possible,
                 BackwardRouteDepth *depth) const;
        // Log the Tile and typed node at a backward ingress.
        // Called by RouteEndpoints::TerminalSearch::enter().
        static void debug_ingress(std::ostream *out, fpga::Tile &tile,
                                  fpga::CBNodeNameType type, int node);
    };

    // Retain the first nonempty cut reported by backward RouteEndpoints.
    // Called by RouteEndpoints::recordBackwardDstBlock() and RouteEndpoints::recordBackwardSourceBlock().
    static void
    retainBackwardBlocked(BackwardTakeoffRoute &result,
                          const std::vector<fpga::RouteCutNode> &cuts);

    // Own terminal-search vectors and lease only this selected ingress.
    // Called by RouteEndpoints::TerminalSearch::enter(), landing_detail::visitFreeLanding() and TraceRouteBackward::run().
    // Each ingress node has its own lease mask and must be checked before the branch is claimed.
    bool visitLeasedIngress(
        const BackwardTerminalIngress &ingress, fpga::Tile &target,
        const std::function<bool(const BackwardTerminalIngress &)> &visitor)
        const;
    // Describe one compact DST-to-LOCAL connection and the nodes it must lease.
    // Called by landing_detail::visitFreeLanding() and visitTrunkLanding().
    static BackwardTerminalIngress compactIngress(
        fpga::Tile &tile, int pin, const fpga::CBType::TerminalEntry &entry);

    struct DriverStateScope
    {
        struct Snapshot
        {
            fpga::Tile *tile;
            fpga::CBState live;
            std::array<NodeMask, 4> released;
        };
        std::vector<Snapshot> saved;
        bool active = true;
        // Present the caller's explicit driver view only at the RouteEndpoints boundary.
        // Called by RouteEndpoints::visitLeasedIngress().
        // Every saved state belongs to a different Tile whose leases must be installed.
        explicit DriverStateScope(const RouteEndpoints &docking);
        // Restore the saved driver Tile leases in reverse order.
        // Called on scope exit in RouteEndpoints::visitLeasedIngress().
        // Restore operations follow the reverse order of the saved Tile states.
        ~DriverStateScope();

        void release();
        void reapply();
    };

    struct TerminalLeaseScope
    {
        std::span<const LocalSearchNode> nodes;
        bool leased = false;
        // Release the terminal nodes claimed by this scope.
        // Called on scope exit in RouteEndpoints::visitLeasedIngress().
        // Each lease refers to a specific Tile, node type and bit.
        ~TerminalLeaseScope();
        void release();
    };

    // Access the exact typed occupancy bit used by an ingress path.
    // Called by RouteEndpoints::TerminalLeaseScope::~TerminalLeaseScope(), RouteEndpoints::visitLeasedIngress() and withEndpointPathLeases().
    static NodeMask &terminalMask(fpga::Tile &tile, fpga::CBNodeNameType type);
    // Access a typed node mask in a caller-supplied occupancy view.
    // Called by terminalMask() and RouteDesign::routeOutTry().
    static NodeMask &terminalMask(fpga::CBState &state, fpga::CBNodeNameType type);

    // Build inverse connectivity and angle-order indexes before tracing.
    // Called by TraceRouteBackward::run(), routeFanoutConnection(), fastSearchCanReachStart(), visitLanding(), routeBackwardToInput() and Landing tests.
    // Each indexed arrival has its own source Tile and node to register.
    static void prepareBackwardTrace(BackwardResolveIndex &index);

    // RouteEndpoints owns access to vector enumeration; repair uses these entrypoints.
    // Called by RouteDesign::routeFanoutConnection(),
    // RouteDiagnostic::enter(), countAvailableForkExits(), dumpContinuationOptionsLog() and
    // hasRoutableExitFromDst(), with calls in conn_names_test.cpp, fanout_gap_replay.cpp,
    // moving_incident_retry.cpp, moving_test.cpp, routing_test.cpp and source_order_collision.cpp.
    static const std::vector<uint16_t> *srcNodes(const fpga::CBType &type,
                                                 fpga::CBNodeNameType from_type,
                                                 int from_value)
    {
        return CrossbarTraversal::srcNodes(type, from_type, from_value);
    }

    // Export and diagnostics read loaded aliases through RouteEndpoints's full view.
    // Called by fromWireName() and srcWireName(), with calls in cb_names_test.cpp, cb_sharing_test.cpp and conn_names_test.cpp.
    static const fpga::CBConnName *
    connName(const fpga::CBType &type, fpga::CBNodeNameType from_type,
             int from_value, fpga::CBNodeNameType to_type, int to_value)
    {
        return CrossbarTraversal::connName(type, from_type, from_value, to_type,
                                    to_value);
    }

    // Retrieve physical connection names for a typed Crossbar arc.
    // Called by Tech.cpp:selectConcreteConn() and selectConcreteConn(), with calls in conn_names_test.cpp.
    static const std::vector<fpga::CBConnName> *
    connNames(const fpga::CBType &type, fpga::CBNodeNameType from_type,
              int from_value, fpga::CBNodeNameType to_type, int to_value)
    {
        return CrossbarTraversal::connNames(type, from_type, from_value, to_type,
                                     to_value);
    }

    // A reached DST can complete a movable sink or a partial route suffix.
    using SinkProbe =
        std::function<bool(fpga::Tile &, int, bool, std::vector<fpga::Wire> &)>;
    // A reached LOCAL can complete an already placed sink pin.
    using LocalTerminalProbe =
        std::function<bool(fpga::Tile &, int, std::vector<fpga::Wire> &)>;
    // A blocked DST may be retained for a later targeted cut; this callback
    // must not change leases during the trace.
    using BlockedArrivalProbe = std::function<void(fpga::Tile &, int)>;

    SinkProbe sink;
    LocalTerminalProbe local_terminal;
    BlockedArrivalProbe blocked_arrival;
    enum class ApproachResult
    {
        continue_trace,
        connected,
        failed,
        failed_without_departure,
        anchor_budget_exhausted,
        budget_exhausted,
    };
    // An eligible fixed arrival hands the rest of the trace to RouteEndpoints.
    std::function<ApproachResult(fpga::Tile &, fpga::CBNodeNameType, int,
                       std::vector<fpga::Wire> &)> approach;
    // Backward relocation borrows these for the duration of one trace.
    const BackwardTakeoffProbe *driver_probe = nullptr;
    BackwardBlockedTakeoffProbe blocked_driver_probe;
    FixedTakeoffPreemptionProbe fixed_takeoff_preemption;
    // Forward and backward traces borrow the stage cancellation check from their caller.
    const std::function<bool()> *search_cancel = nullptr;
    const BackwardTakeoffStateView *driver_state = nullptr;
    // Fixed-endpoint callers borrow their mapped sink Tiles during tracing.
    // An empty view leaves placement selection unrestricted.
    std::span<fpga::Tile *const> terminal_tiles;
    // Direct Landing at the hop limit requires a anchor in terminal_tiles.
    bool require_mapped_last_anchor = false;

    // Moving supplies placement eligibility independently of route completion.
    using PlacementAllowed = std::function<bool(fpga::Tile &)>;
    PlacementAllowed placement_allowed;
    // Closed Crossbar coordinate ranges containing the usable packing resources.
    std::optional<fpga::Rect> placement_extent;
    // Start a retried Moving search at a deeper pass with the same search limits.
    size_t initial_moving_depth = 0;
    // A reached sink path can finish its whole move before the Forward search unwinds.
    std::function<bool(std::span<const fpga::Wire>, size_t)> commit_reached_sink;
    bool commit_reached_driver = false;
    // The Moving reporter classifies every reached candidate and checks
    // placement eligibility before trying to pack it.
    bool inspect_ineligible_arrivals = false;
    // Mapped Landing tries direct connections on the sink Crossbars and
    // starts the reverse trace only inside their direction-switch distance.
    enum class SinkProbeMode : uint8_t { simple, nested, mapped_landing };
    SinkProbeMode sink_probe_mode = SinkProbeMode::simple;
    bool allow_long_takeoff = false;
    // The placed sink position when several Crossbars can reach its LOCALs.
    std::optional<fpga::Coord> fixed_sink_position;

    // Moving may cross an ineligible Tile without attempting cell placement.
    // Called by RouteEndpoints::canPlaceAtReverseAnchor(), RouteEndpoints::canProbeSink(),
    // RouteEndpoints::recordBackwardDstBlock(), RouteDesign::sinkMoving(),
    // TraceRouteBackward::fastBackwardSearch(), TraceRouteBackward::tryBlockedTakeoff(), TraceRouteForward::canFinishJump()
    // and TraceRouteForward::fastForwardSearch().
    bool canPlaceIn(fpga::Tile &tile, RouteSearchBudget *parent_budget = nullptr) const;

    // Decide whether a sink probe may inspect this arrival Tile.
    // Called by landing_detail::appendReachedLanding() and TraceRouteForward::fastForwardSearch().
    bool canProbeSink(fpga::Tile &tile, RouteSearchBudget *parent_budget = nullptr) const;
    // Check whether the forward trace has a mapped terminal or a physical exit.
    // Called by TraceRouteForward::fastForwardSearch().
    bool canContinueIn(const fpga::Tile &tile) const;
    // A reserved input LOCAL may be visited only when this docking attempt can accept it as its own terminal.
    // Called by TraceRouteForward::fastForwardSearch() and TraceRouteForward::tryLocalTerminal().
    bool hasLocalTerminal() const;
    // Protect an input LOCAL from use as an intermediate transit node.
    // Called by TraceRouteForward::fastForwardSearch().
    bool blocksReservedTransit(fpga::Tile &tile, int node, bool root) const;
    // Preserve a blocked anchor for the caller's later targeted cut attempt.
    // Called by TraceRouteForward::fastForwardSearch().
    void recordBlockedArrival(fpga::Tile &tile, int dst) const;
    // Check whether the caller supplied a free driver placement probe.
    // Called by TraceRouteBackward::run() and TraceRouteBackward::fastBackwardSearch().
    bool hasDriver() const;
    // Check the caller's cancellation callback during forward or backward routing.
    // Called by RouteEndpoints::TerminalSearch::enter(), TraceRouteBackward::fastBackwardSearch(), TraceRouteBackward::tryBlockedTakeoff() and TraceRouteForward::fastForwardSearch().
    bool searchStopped() const;
    // Look up the saved Crossbar state for this driver placement probe.
    // Called by RouteEndpoints::driverState().
    const fpga::CBState *driverStateOverride(fpga::Tile &tile) const;
    // Read the driver's saved Crossbar state when present, otherwise the live Tile state.
    // Called by RouteEndpoints::TerminalSearch::consider(), RouteEndpoints::recordBackwardDstBlock() and landing_detail::visitFreeLanding().
    const fpga::CBState &driverState(fpga::Tile &tile) const;
    // Borrow the current pass only while the sink placement callback runs.
    LocalSearchDepth *sink_depth = nullptr;

};

// Moving Trunks probes eligible anchors as it reaches them.
// Called by visitLanding() and routeBackwardToInput(), with calls in endpoint_search.cpp, fanout_gap_replay.cpp and moving_test.cpp.
//
// It requests a transit cut only after exhausting free continuations and placement probes. Budgets and
// cancellation never permit a cut. Search destination-to-source through the numeric reverse jump index. Zero
// depth or expansion limits leave the stage deadline as the only search bound. A rejected driver placement does
// not exhaust the SRC's forward paths. Full reverse Takeoff reads DST deadends and never writes either mask.
BackwardTakeoffRoute routeBackwardToTakeoff(
    fpga::Tile &target_tile, NodeMask pin_nodes, fpga::Coord source_hint,
    int max_depth, int radius, int source_radius,
    const BackwardTakeoffProbe &probe,
    BackwardResolveIndex *backward_index = nullptr,
    const BackwardTakeoffCancel &cancel = {}, size_t max_expansions = 32768,
    size_t probe_offset = 0, size_t max_probes = 64,
    BackwardTakeoffStateView *state_view = nullptr,
    const RouteAnchorOffsets *anchors = nullptr,
    const BackwardTakeoffProbe &preferred_probe = {},
    const BackwardTakeoffPathProbe &path_probe = {},
    const NodeMask &reserved_terminal_joints = {});

// Prove an input using its fixed driver or retained tree, with an optional hop-depth limit and caller cancellation, but no expansion/probe count limit.
// Used in endpoint_search.cpp, moving_test.cpp and source_candidate_inputs.cpp.
BackwardTakeoffRoute routeBackwardToInput(
    fpga::Tile &target_tile, NodeMask pin_nodes, fpga::Coord source_hint,
    int radius, const BackwardTakeoffProbe &source_probe,
    BackwardResolveIndex *backward_index, const BackwardTakeoffCancel &cancel,
    BackwardTakeoffStateView *state_view,
    const RouteAnchorOffsets *anchors, int max_depth = 0);

// Join the already-proven free forward and backward paths through one exact bridge after its transit owners have been removed.
// Called by traceFixedConnection(), with calls in 3.3_endpoint_preemption_proof.cpp and endpoint_search.cpp.
bool materializeBlockedTakeoff(const BlockedTakeoff &bridge,
                              ReverseJoinResult &result);

// Convert a search radius to the corresponding hop allowance.
// Called by landing_detail::visitFreeLanding(), routeFanoutConnection() and traceMovingConnectionImpl().
constexpr int searchHopLimit(int radius)
{
    return 2 * radius;
}

// Report whether a complete Landing examined the previous Forward Crossbar.
// Passed by the fixed Forward approach to visitLanding().
struct LandingDepartureCheck
{
    fpga::Coord coord;
    bool inspected = false;
    bool interrupted = false;
};

// A mapped input and any JOINTs reserved for the other packed inputs.
struct LandingTarget
{
    fpga::Tile &tile;
    NodeMask pins;
    NodeMask reserved_terminal_joints{};
};

// An exact Forward arrival. The wire name is borrowed for this call only.
struct LandingAnchor
{
    fpga::Tile &tile;
    int node;
    const std::string &wire = {};
    bool source_local = false;
};

// Direct probes borrow the resolver and the speculative path; rejection leaves the path untouched.
struct LandingDestination
{
    const RouteEndpoints &endpoints;
    std::vector<fpga::Wire> &path;
};

struct LandingArrival
{
    fpga::Tile &tile;
    fpga::CBNodeNameType type;
    int node;
    bool root_dst = false;
    bool terminal_only = false;
};

struct DirectLandingLimits
{
    RouteSearchBudget *budget = nullptr;
    LocalSearchDepth depth{};
};

// The visitor runs synchronously with the ingress leased, before the next candidate is examined.
struct FreeLandingIngress
{
    const RouteEndpoints &endpoints;
    fpga::Coord source_hint;
    BackwardResolveIndex &index;
    const std::function<bool(const BackwardTerminalIngress &)> &visit;
};

struct IngressLandingLimits
{
    BackwardTakeoffRoute &result;
    bool &stopped;
    size_t &remaining_expansions;
    std::ostream *decisions = nullptr;
    const RouteOvershoot *overshoot = nullptr;
    std::optional<fpga::Coord> fixed_driver_position{};
    BackwardRouteDepth *depth = nullptr;
};

struct LandingJoinLimits
{
    int max_depth = -1; // Negative means unlimited; zero permits no additional depth.
    int radius = fpga::ROUTE_DIAGNOSTIC_RADIUS;
    BackwardResolveIndex *index = nullptr;
    size_t *expansions_left = nullptr;
    bool compact_pass = false;
    bool trace_backward_attempts = false;
    bool allow_takeoff_preemption = false;
    const fpga::Coord *forward_origin = nullptr;
    LandingDepartureCheck *departure_check = nullptr;
};

struct RetainedLandingLimits
{
    int max_depth;
    int radius;
    BackwardResolveIndex *index = nullptr;
    const BackwardTakeoffCancel &cancel = {};
    size_t max_expansions = 32768;
};

namespace landing_detail
{
// Validate a reached LOCAL or DST and append its suffix only after all checks pass.
// Called by visitLanding() for a LandingArrival.
bool appendReachedLanding(const LandingDestination &destination, const LandingArrival &arrival,
                          const DirectLandingLimits &limits);

// Lend each available ingress to its continuation while the suffix is leased.
// Called by visitLanding() for a FreeLandingIngress.
void visitFreeLanding(const LandingTarget &destination, const FreeLandingIngress &start,
                      const IngressLandingLimits &limits);

// Prove the suffix from one exact Forward arrival, keeping occupied evidence separate.
// Called by visitLanding() for a LandingAnchor.
ReverseJoinResult proveExactLanding(const LandingTarget &target, const LandingAnchor &start,
                                    const LandingJoinLimits &limits);

// Match a retained Tile/DST and return its prefix identity without attaching it.
// Called by visitLanding() for RouteAnchorOffsets.
BackwardTakeoffRoute matchRetainedLanding(const LandingTarget &target, const RouteAnchorOffsets &starts,
                                          const RetainedLandingLimits &limits);

// Only the start is deduced. This lets callers use braced targets and named
// limits without constructing a runtime variant or copying an anchor map.
template <typename Start>
struct Contract;

template <>
struct Contract<LandingArrival>
{
    using Target = LandingDestination;
    using Limits = DirectLandingLimits;
    static constexpr Limits defaults{};
    static constexpr auto resolve = appendReachedLanding;
};

template <>
struct Contract<FreeLandingIngress>
{
    using Target = LandingTarget;
    using Limits = IngressLandingLimits;
    static constexpr auto resolve = visitFreeLanding;
};

template <>
struct Contract<LandingAnchor>
{
    using Target = LandingTarget;
    using Limits = LandingJoinLimits;
    static constexpr Limits defaults{};
    static constexpr auto resolve = proveExactLanding;
};

template <>
struct Contract<RouteAnchorOffsets>
{
    using Target = LandingTarget;
    using Limits = RetainedLandingLimits;
    static constexpr auto resolve = matchRetainedLanding;
};
} // namespace landing_detail

// Resolve a suffix toward the input under the supplied starting constraint.
// Called by TraceRouteForward, TraceRouteBackward::run(), traceFixedConnection(), traceMovingConnection(),
// RouteDesign::routeFanoutConnection(), RouteDesign::tryCompleteMovingSourcePrefix() and Landing tests.
template <typename Start>
auto visitLanding(const typename landing_detail::Contract<Start>::Target &target, const Start &start,
                  const typename landing_detail::Contract<Start>::Limits &limits = landing_detail::Contract<Start>::defaults)
{
    return landing_detail::Contract<Start>::resolve(target, start, limits);
}

// A reverse trace has already found the physical SRC. Placement supplies the missing local path.
struct TakeoffPlacement
{
    fpga::Tile &tile;
    int src;
    BackwardTakeoffChoice &choice;
    const BackwardTakeoffProbe *probe;
};

// A placement may need to inspect the proposed complete route before accepting its output.
struct TakeoffPathPlacement
{
    fpga::Tile &tile;
    int src;
    BackwardTakeoffChoice &choice;
    const BackwardTakeoffPathProbe &probe;
    const BackwardTakeoffPath &materialize;
};

// An occupied departure needs an explicit arrival to prove replacement of this particular JUMP.
struct TakeoffBlockedPlacement
{
    fpga::Tile &tile;
    int src;
    fpga::Tile &arrival_tile;
    int arrival_dst;
    BackwardTakeoffChoice &choice;
    const BackwardBlockedTakeoffProbe &probe;
};

// Visit typed output paths with the placement's projected resource availability.
struct TakeoffMappedPath
{
    fpga::Tile &tile;
    int local;
    absl::FunctionRef<bool(const LocalSearchNode &)> available;
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit;
    LocalSearchDepth depth{};
};

// Inspect physical arrivals from free SRCs directly connected to a mapped LOCAL.
// The caller determines output ownership, arrival eligibility and corridor limits.
struct TakeoffDirectArrivals
{
    const fpga::Tile &tile;
    int local;
    fpga::Coord angle;
    absl::FunctionRef<bool(int, const fpga::TileJumpTarget &)> visit;
    absl::FunctionRef<bool()> stopped = +[] { return false; };
};

// Select a compact departure to a required SRC or visit alternatives by relative angle.
struct TakeoffSources
{
    LocalSearchNode from;
    fpga::Coord angle;
    const NodeMask &excluded;
    int required_src;
    absl::FunctionRef<bool()> stopped;
    absl::FunctionRef<TakeoffDecision(int, LocalPath)> visit;
    const NodeMask *reserved_joints = nullptr;
};

// Resolve first JUMPs toward an absolute aim from a mapped output or a retained DST.
struct TakeoffJump
{
    LocalSearchNode from;
    fpga::Coord aim;
    absl::FunctionRef<bool()> stopped;
    absl::FunctionRef<TakeoffDecision(const fpga::Wire &, fpga::Tile &)> visit;
    const NodeMask &reserved_joints = {};
    int overshoot_tiles = route_overshoot_tiles;
};

// Append a prefix to the exact traced DST on success. All mapped outputs share the work left.
struct TakeoffAnchor
{
    fpga::Tile &driver_tile;
    const NodeMask &output_locals;
    fpga::Tile &anchor_tile;
    int anchor_dst;
    std::vector<fpga::Wire> &prefix;
    size_t &expansions_left;
};

// Use the caller's remaining depth. A supplied occupancy probe selects an occupied-only pass.
struct TakeoffNearby
{
    TakeoffAnchor anchor;
    const BackwardTakeoffCancel *cancel = nullptr;
    const FixedTakeoffPreemptionProbe &occupied_takeoff = {};
    const TakeoffPathAccept &accept_prefix = {};
    BackwardResolveIndex *incoming = nullptr;
    RouteOvershoot overshoot = {};
    size_t max_hops = std::numeric_limits<size_t>::max();
    const TakeoffPathAccept &finish_prefix = {};
    bool *hop_cutoff = nullptr;
};

// Require one free JUMP to the exact DST, counting local relays against the caller's depth.
struct TakeoffDirect
{
    TakeoffAnchor anchor;
    BackwardResolveIndex &incoming;
    const BackwardTakeoffCancel *cancel = nullptr;
    const TakeoffPathAccept &accept_prefix = {};
    RouteOvershoot overshoot = {};
    const TakeoffPathAccept &finish_prefix = {};
    size_t max_hops = std::numeric_limits<size_t>::max();
    bool *hop_cutoff = nullptr;
};

// A retained trunk can reuse a component proof only while its leases are unchanged.
struct TakeoffFree
{
    TakeoffAnchor anchor;
    size_t max_hops;
    const BackwardTakeoffCancel *cancel = nullptr;
    const TakeoffPathAccept &accept_prefix = {};
    BackwardResolveIndex *incoming = nullptr;
    RouteOvershoot overshoot = {};
    const TakeoffPathAccept &finish_prefix = {};
    bool *hop_cutoff = nullptr;
    bool component_checked = false;
};

namespace takeoff_detail
{
// Ask whether this placement can drive the reached SRC.
// Called by visitTakeoff() for TakeoffPlacement.
bool probePlacement(const TakeoffPlacement &request);

// Offer the complete path only if the placement callback asks for it.
// Called by visitTakeoff() for TakeoffPathPlacement.
bool probePathPlacement(const TakeoffPathPlacement &request);

// Check an occupied departure against its exact physical arrival.
// Called by visitTakeoff() for TakeoffBlockedPlacement.
bool probeBlockedPlacement(const TakeoffBlockedPlacement &request);

// Resolve a typed output path under projected occupancy.
// Called by visitTakeoff() for TakeoffMappedPath.
bool visitMappedPaths(const TakeoffMappedPath &request);

// Enumerate direct free departures without introducing intermediate JOINTs.
// Called by visitTakeoff() for TakeoffDirectArrivals.
bool visitDirectArrivals(const TakeoffDirectArrivals &request);

// Offer compact paths under one source selection budget.
// Called by visitTakeoff() for TakeoffSources.
bool selectSources(const TakeoffSources &request);

// Offer resolved first arrivals under the same budget as their source scan.
// Called by visitTakeoff() for TakeoffJump.
bool visitFirstJumps(const TakeoffJump &request);

// Try the exact join with the caller's remaining depth and work.
// Called by visitTakeoff() for TakeoffNearby.
bool joinNearby(const TakeoffNearby &request);

// Require one free JUMP to the exact distant anchor.
// Called by visitTakeoff() for TakeoffDirect.
bool joinDirect(const TakeoffDirect &request);

// Resolve a free prefix under the supplied hop limit and component proof.
// Called by visitTakeoff() for TakeoffFree and by joinNearby().
bool joinFree(const TakeoffFree &request);

template <typename Request>
struct Contract;

template <>
struct Contract<TakeoffPlacement>
{
    static constexpr auto resolve = probePlacement;
};

template <>
struct Contract<TakeoffPathPlacement>
{
    static constexpr auto resolve = probePathPlacement;
};

template <>
struct Contract<TakeoffBlockedPlacement>
{
    static constexpr auto resolve = probeBlockedPlacement;
};

template <>
struct Contract<TakeoffNearby>
{
    static constexpr auto resolve = joinNearby;
};

template <>
struct Contract<TakeoffDirect>
{
    static constexpr auto resolve = joinDirect;
};

template <>
struct Contract<TakeoffFree>
{
    static constexpr auto resolve = joinFree;
};

template <>
struct Contract<TakeoffMappedPath>
{
    static constexpr auto resolve = visitMappedPaths;
};

template <>
struct Contract<TakeoffDirectArrivals>
{
    static constexpr auto resolve = visitDirectArrivals;
};

template <>
struct Contract<TakeoffSources>
{
    static constexpr auto resolve = selectSources;
};

template <>
struct Contract<TakeoffJump>
{
    static constexpr auto resolve = visitFirstJumps;
};
} // namespace takeoff_detail

// Resolve a driver departure synchronously while the caller's resources and callbacks are live.
// Called by Backward, Moving, Fanouts, retained trunk reconnection and Takeoff regressions.
template <typename Request>
bool visitTakeoff(const Request &request)
{
    return takeoff_detail::Contract<Request>::resolve(request);
}

using VisitIncomingSource = std::function<void(fpga::Coord, fpga::CBNodeNameType, int)>;

// Visit the exact JUMP or LOCAL predecessors of an endpoint at its grid coordinates.
// Called by searchBackwardComponent(), traceMovingConnectionImpl() and backwards_resolve.cpp.
void visitBackwardPhysicalSources(
    BackwardResolveIndex &index, fpga::Coord at, fpga::CBNodeNameType type,
    int node, const VisitIncomingSource &visit);


// RouteEndpoints uses a square coordinate window, matching the bounded search in RouteEndpoints.cpp.
// Called by traceFixedConnection(), with calls in moving_input_crossbar_replay.cpp and routing_test.cpp.
inline int routeSquareDistance(const fpga::Coord &from, const fpga::Coord &to)
{
    return std::max(std::abs(from.x - to.x), std::abs(from.y - to.y));
}

// Select an exact blocked terminal path only when no physically incoming path to the requested local has every required DST and joint resource free.
// Called by RouteDesign::preemptLandingTerminal() and landingPreemptionPath(), with calls in landing_preemption.cpp.
//
// Test each terminal because entries can use different JOINTs even with the same DST.
template <typename IsPreemptible>
LandingTerminalPath landingPreemptionPath(fpga::CBType &type,
                                              const fpga::CBState &state,
                                              int local, NodeMask incoming_dsts,
                                              NodeMask unavailable_joints,
                                              IsPreemptible &&is_preemptible)
{
    LandingTerminalPath none;
    if (local < 0 || local >= CB_MAX_NODES)
    {
        return none;
    }

    const std::vector<fpga::CBType::TerminalEntry> &entries =
        pnr::localSearchEntries(type, local);
    auto leased = [&](const fpga::CBType::TerminalEntry &entry)
    {
        return state.dst_busy.nodes.testBit(entry.dst) ||
               (entry.joint >= 0 &&
                (state.joint_busy.nodes.testBit(entry.joint) ||
                 unavailable_joints.testBit(entry.joint))) ||
               (entry.joint2 >= 0 &&
                (state.joint_busy.nodes.testBit(entry.joint2) ||
                 unavailable_joints.testBit(entry.joint2)));
    };

    for (const fpga::CBType::TerminalEntry &entry : entries)
    {
        if (incoming_dsts.testBit(entry.dst) &&
            terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2,
                                              state.joint_dst_deadend.nodes) && !leased(entry))
        {
            return none;
        }

    }

    for (const fpga::CBType::TerminalEntry &entry : entries)
    {
        if (!incoming_dsts.testBit(entry.dst) ||
            !terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2,
                                               state.joint_dst_deadend.nodes) || !leased(entry))
        {
            continue;
        }

        LandingTerminalPath path{entry.dst, entry.joint, entry.joint2};
        if (is_preemptible(path))
        {
            return path;
        }

    }

    return none;
}

// Search for a preemptible Landing entry with no extra JOINT reservations.
// Used in landing_preemption.cpp.
template <typename IsPreemptible>
LandingTerminalPath landingPreemptionPath(fpga::CBType &type,
                                              const fpga::CBState &state,
                                              int local, NodeMask incoming_dsts,
                                              IsPreemptible &&is_preemptible)
{
    return landingPreemptionPath(type, state, local, incoming_dsts,
                                   NodeMask{},
                                   std::forward<IsPreemptible>(is_preemptible));
}

} // namespace pnr
