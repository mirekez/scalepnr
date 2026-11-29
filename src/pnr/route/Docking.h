#pragma once

#include <cstdlib>

#include <algorithm>

#include "RouteRepair.h"
#include "FullSearch.h"
#include "LocalSearch.h"
#include "RoutePreemption.h"

#include "NodeMask.h"
#include "Tile.h"
#include "Wire.h"

#include <functional>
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
// Called by dockGroundingFromSink(), with calls in docking_test.cpp.
//
// Older duplicates may remain; they must never cause a distinct frontier position or bridge to be discarded.
template <typename Entry>
std::span<Entry> recentDockingEntries(std::vector<Entry> &entries)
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
    // Used for key equality in the backward arrival indexes and landing sets.
    bool operator==(const BackwardResolveKey &other) const
    {
        return x == other.x && y == other.y && dst == other.dst;
    }

};

struct BackwardResolveKeyHash
{
    // Hash a Tile coordinate and DST for reverse-arrival lookup.
    // Used by the backward arrival indexes and landing sets keyed by BackwardResolveKey.
    size_t operator()(const BackwardResolveKey &key) const
    {
        size_t hash = static_cast<size_t>(static_cast<uint32_t>(key.x));
        hash = hash * 0x9e3779b1U + static_cast<uint32_t>(key.y);
        return hash * 0x9e3779b1U + static_cast<uint32_t>(key.dst);
    }

};

// Dedicated LOCAL transitions can land on any node kind. Keep the kind in
// the key: a LOCAL and a SRC with the same numeric id are different resources.
struct BackwardLocalKey
{
    int x = 0, y = 0;
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int node = -1;
    // Compare the coordinates, node namespace and number of two reverse LOCAL keys.
    // Used for key equality in the backward local-source index.
    bool operator==(const BackwardLocalKey &) const = default;
};

struct BackwardLocalKeyHash
{
    // Hash the coordinates and typed node for a reverse LOCAL lookup.
    // Used by the backward local-source index keyed by BackwardLocalKey.
    // Each multiplication mixes the preceding hash with the next coordinate or node field.
    size_t operator()(const BackwardLocalKey &key) const
    {
        size_t hash = static_cast<uint32_t>(key.x);
        for (int value : {key.y, int(key.type), key.node})
            hash = hash * 0x9e3779b1U + static_cast<uint32_t>(value);
        return hash;
    }

};

struct BackwardLocalSource
{
    fpga::Tile *tile = nullptr;
    int local = -1;
};

using BackwardLocalSources =
    std::unordered_map<BackwardLocalKey, std::vector<BackwardLocalSource>,
                       BackwardLocalKeyHash>;

struct BackwardResolveSourceKey
{
    const fpga::CBType *type = nullptr;
    int src = -1;

    // Match a reverse source by Crossbar type and SRC number.
    // Used for key equality in the SRC-to-landing lookup.
    bool operator==(const BackwardResolveSourceKey &other) const
    {
        return type == other.type && src == other.src;
    }

};

struct BackwardResolveSourceKeyHash
{
    // Hash the Crossbar type and SRC number for reverse-source lookup.
    // Used by the physical landing index keyed by Crossbar type and SRC.
    size_t operator()(const BackwardResolveSourceKey &key) const
    {
        return (reinterpret_cast<size_t>(key.type) >> 4) ^
               (static_cast<size_t>(key.src) << 1);
    }

};

struct BackwardResolveArc
{
    fpga::Coord delta;
    int dst = -1;
    int route_jump = -1;
};

// Read-only hop groups and direct reverse masks shared by angle traces.
// Constructed by Docking outside the recursive search stack.
struct BackwardTraceIndex
{
    bool prepared = false;
    std::unordered_map<BackwardResolveKey, BackwardHopChoices,
                       BackwardResolveKeyHash>
        hops;
    std::unordered_map<const fpga::CBType *, BackwardCrossbarMasks> crossbars;
    std::unordered_map<const fpga::Tile *,
                       fpga::CBType::StateTable<fpga::CBJumpState>>
        dst_directions;
};

struct BackwardResolveCache
{
    BackwardTraceIndex trace;
    BackwardLocalSources local_incoming;
    std::unordered_set<fpga::Tile *> processed_local_tiles;
    std::unordered_map<BackwardResolveSourceKey,
                       std::vector<BackwardResolveArc>,
                       BackwardResolveSourceKeyHash>
        arcs;
    std::unordered_map<BackwardResolveKey, std::vector<BackwardResolveSource>,
                       BackwardResolveKeyHash>
        incoming;
    std::unordered_set<fpga::Tile *> processed_tiles;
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
    BackwardResolveCache *shared_cache = nullptr;
    std::unordered_set<BackwardResolveKey, BackwardResolveKeyHash>
        resolved_keys;
};

// Resolve every numeric SRC mapping in a bounded grid region and index it by the destination tile and DST node reached by that source.
// Called by RouteDesign::backwardDockingIndex(), dockGrounding() and routeBackwardToTakeoff(), with calls in
// 1.1_start_from_local_also_preemption.cpp, 1.2_trace_backward.cpp, 4.1_fixed_driver_takeoff.cpp,
// backwards_resolve.cpp, docking_test.cpp, fanout_gap_replay.cpp, source_candidate_inputs.cpp and
// subtype_test.cpp.
BackwardResolveIndex buildBackwardResolveIndex(
    fpga::Device &device, fpga::Coord center, int radius,
    const std::function<bool(const fpga::Coord &)> &include_source = {},
    BackwardResolveCache *shared_cache = nullptr);

// Materialize one numeric destination's incoming sources from a shared cache into its bounded reverse-index view and return the resulting source list.
// Called by Docking::TerminalSearch::trace(), Docking::visitBackwardTerminals(), dockGroundingFromSink(),
// dumpBackwardTerminalReport(), routeBackwardToTakeoff() and visitBackwardPhysicalSources(), with calls in
// backwards_resolve.cpp, docking_test.cpp, moving_test.cpp and subtype_test.cpp.
// Each resolved source has its own physical coordinates and node identity.
//
// Grounding may request the complete incoming list instead: the origin of a long wire can lie outside the
// window even when its destination is inside. This mode borrows the shared topology directly without changing
// bounded lookups. A non-shared index must already contain the required topology.
const std::vector<BackwardResolveSource> *
resolveBackwardSources(BackwardResolveIndex &index,
                       const BackwardResolveKey &key,
                       bool include_external_sources = false);

struct DockingBackwardAttempt
{
    int target_dst = -1;
    std::string result;
    std::vector<fpga::Wire> fragments;
};

// Diagnostic landing associated with a terminal seed or occupied boundary.
struct DockingFrontierNode
{
    fpga::Coord coord;
    int dst = -1;
    int depth = 0;
};

// One occupied Takeoff jump with a proven free suffix.
struct DockingBridgeBlocker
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
    fpga::Coord landing_tile;
    int landing_dst = -1;
    bool dst_busy = false;
    bool src_busy = false;
    bool joint_busy = false;
    bool joint2_busy = false;
    std::vector<fpga::Wire> forward_prefix;
    std::vector<fpga::Wire> backward_suffix;
};

struct DockingResult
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
    std::vector<DockingFrontierNode> forward_frontier;
    std::vector<DockingFrontierNode> backward_frontier;
    std::vector<DockingBridgeBlocker> blocked_bridges;
    std::vector<DockingBackwardAttempt> backward_attempts;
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
};

// The route-vector offset of each retained numeric DST.
using RouteLandingOffsets = std::map<std::pair<fpga::Tile *, int>, size_t>;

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
    size_t anchor_id = 0;
    fpga::Tile *source_tile = nullptr;
    int source_src = -1;
    BackwardTakeoffChoice takeoff;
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
    size_t diagnostic_cached_sources = 0;
    size_t diagnostic_window_sources = 0;
    bool diagnostic_key_was_resolved = false;
    int diagnostic_depth = -1;
    bool diagnostic_depth_limit_reached = false;
    size_t diagnostic_previous_dsts = 0;
    size_t diagnostic_free_previous_dsts = 0;
    size_t diagnostic_children = 0;
    // Last blocked reverse hop, falling back to the deepest explored frontier.
    fpga::Tile *failure_tile = nullptr;
    int failure_dst = -1;
};

// Combinatorial route candidates may pass one crossbar once or twice, but a third visit indicates unproductive local circulation and is rejected.
// Called by dockGroundingFromSink(), materializeDockingBridge() and routeBackwardToTakeoff(), with calls in docking_test.cpp.
// Visit counts depend on where one ordered fragment crosses into the next Tile.
bool combinatorialRouteVisitsValid(const std::vector<fpga::Wire> &route,
                                   unsigned max_visits = 2);

struct DockingLocalNode
{
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int value = -1;
};

// Search one crossbar's numeric LOCAL/JOINT graph from its declared roots.
// Called by findDistributedLocalPath() and proveConstCanUseOtherWay().
//
// The path-local node index rejects repeats; the search never changes Tile.
std::vector<DockingLocalNode> searchDockingLocalPath(
    fpga::Tile &tile, int target_local, const NodeMask &root_nodes,
    const std::function<bool(const DockingLocalNode &)> &available,
    size_t *root_count = nullptr, size_t *visited_count = nullptr);

using BackwardTakeoffProbe =
    std::function<bool(fpga::Tile &, int, BackwardTakeoffChoice &)>;
using BackwardBlockedTakeoffProbe =
    std::function<bool(fpga::Tile &, int, fpga::Tile &, int,
                       BackwardTakeoffChoice &)>;
// Check transit ownership on the exact driver Takeoff during the reverse trace.
// The traced landing already has a lease from the active backward suffix.
using FixedTakeoffPreemptionProbe = std::function<bool(const fpga::Wire &, bool traced_landing)>;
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

// Own endpoint decisions for forward sink docking and backward driver takeoff.
// The trace retains route traversal, leases, and deadend proof.
// Name one typed node in a candidate input ingress chain.
struct BackwardTerminalNode
{
    fpga::Tile *tile;
    fpga::CBNodeNameType type;
    int node;
};

// Carry terminal nodes and the fixed suffix into the reverse source walk.
struct BackwardTerminalIngress
{
    fpga::Tile *tile;
    int dst;
    int pin;
    std::vector<BackwardTerminalNode> nodes;
    std::vector<fpga::Wire> suffix;
};

struct Docking
{
    // A reverse mark can be bypassed only for a legal next-hop driver placement.
    // Called by TraceRouteBackward::next().
    bool canPlaceAtReverseLanding(fpga::Tile &tile, int dst,
                                  const BackwardResolveIndex &index) const;

    // Retain eligible occupied endpoints for the caller's preemption pass.
    // Called by TraceRouteBackward::next().
    void recordBackwardSourceBlock(BackwardTakeoffRoute &result,
                                   fpga::Tile &tile, int src) const;
    // A blocked reverse DST matters only if its next Tile can host the driver.
    // Called by TraceRouteBackward::next().
    void recordBackwardDstBlock(BackwardTakeoffRoute &result, fpga::Tile &tile,
                                int dst, BackwardResolveIndex &index) const;

    // Follow a longer typed chain until it reaches a source-connected DST.
    struct TerminalSearch
    {
        const Docking *docking = nullptr;
        const std::function<bool(const BackwardTerminalIngress &)> &visitor;
        size_t &remaining_expansions;
        size_t remaining_ingress_expansions;
        const NodeMask &reserved_terminal_joints;

        // Sort one call's free predecessors by direction and hop length.
        struct Candidate
        {
            BackwardTerminalNode node;
            uint16_t angle;
            int distance;

            // Rank terminal candidates by angle and then by distance.
            // Used by std::stable_sort() in Docking::TerminalSearch::trace().
            bool operator<(const Candidate &other) const
            {
                return angle != other.angle ? angle < other.angle
                                            : distance < other.distance;
            }

            // Identify candidates that end at the same typed node in the same Tile.
            // Used by std::unique() in Docking::TerminalSearch::trace().
            bool operator==(const Candidate &other) const
            {
                return node.tile == other.node.tile &&
                       node.type == other.node.type &&
                       node.node == other.node.node;
            }

        };

        // Represent one step of the typed ingress chain in route order.
        // Called by Docking::TerminalSearch::Frame::appendSuffix() and Docking::TerminalSearch::retain_typed_diagnostic().
        static fpga::Wire typed_edge(const BackwardTerminalNode &from,
                                     const BackwardTerminalNode &to)
        {
            fpga::Wire edge;
            edge.type = fpga::Wire::WIRE_ROUTE_EDGE;
            edge.from = from.tile->coord;
            edge.to = to.tile->coord;
            edge.from_node_type = from.type;
            edge.from_node = from.node;
            edge.to_node_type = to.type;
            edge.to_node = to.node;
            return edge;
        }

        // One typed terminal node held by its active recursive call.
        struct Frame
        {
            BackwardTerminalNode node;
            const Frame *parent;
            size_t size = parent ? parent->size + 1 : 1;

            // Detect a repeated typed node on the active terminal search path.
            // Called by Docking::TerminalSearch::Frame::contains() and Docking::TerminalSearch::consider().
            // Cycle detection compares the full typed node against each ancestor frame.
            bool contains(const BackwardTerminalNode &candidate) const;
            // Count entries into this Tile along the active terminal search path.
            // Called by Docking::TerminalSearch::Frame::tileVisits(), Docking::TerminalSearch::consider() and Docking::TerminalSearch::tried_compact_path().
            // Tile entrances depend on transitions between neighboring frames along this path.
            unsigned tileVisits(const fpga::Tile &tile) const;
            // Append terminal search nodes from the root through the current frame.
            // Called by Docking::TerminalSearch::Frame::appendNodes(), Docking::TerminalSearch::trace() and endpointNodes().
            // Each parent supplies a different node that must precede the child in the output.
            void appendNodes(std::vector<BackwardTerminalNode> &nodes) const;
            // Append typed edges from this terminal frame back to the root in suffix order.
            // Called by Docking::TerminalSearch::Frame::appendSuffix(), Docking::TerminalSearch::retain_typed_diagnostic() and Docking::TerminalSearch::trace().
            // Each frame contributes the directed edge to its parent in suffix order.
            void appendSuffix(std::vector<fpga::Wire> &suffix) const;
        };

        // Keep the longest diagnostic fragment sequence reached by this terminal search.
        // Called by Docking::TerminalSearch::trace().
        static void retain_typed_diagnostic(
            const Frame &frame, const BackwardTerminalNode *blocked,
            fpga::Tile &target, int pin, BackwardTakeoffRoute &result);
        // Match a typed ingress against the already tried compact paths.
        // Called by Docking::TerminalSearch::consider().
        static bool tried_compact_path(int dst, const Frame &frame,
                                       fpga::Tile &target, int pin);

        // Collect a predecessor for this recursive call's ordered cursor.
        // Called by Docking::TerminalSearch::PhysicalSourceVisitor::operator() and Docking::TerminalSearch::trace().
        void consider(const Frame &current, fpga::Tile *tile,
                      fpga::CBNodeNameType type, int node,
                      std::vector<Candidate> &choices,
                      BackwardTerminalNode &blocked, int &blocked_angle,
                      int &blocked_distance, fpga::Tile &target,
                      fpga::Coord source_hint, int pin);

        // Feed physical LOCAL predecessors into the same ranked choice.
        struct PhysicalSourceVisitor
        {
            TerminalSearch &trace;
            const Frame &current;
            std::vector<Candidate> &choices;
            BackwardTerminalNode &blocked;
            int &blocked_angle;
            int &blocked_distance;
            fpga::Tile &target;
            fpga::Coord source_hint;
            int pin;

            // Feed a resolved physical source node back into the terminal search.
            // Passed by Docking::TerminalSearch::trace() to the physical-source visitor.
            void operator()(fpga::Coord at, fpga::CBNodeNameType type,
                            int node) const;
        };

        // Each recursive call retains only its node and its untried choices.
        // Called by Docking::TerminalSearch::run() and Docking::TerminalSearch::trace().
        bool trace(fpga::Tile &target, fpga::Coord source_hint,
                   BackwardResolveIndex &index, std::ostream *decisions,
                   BackwardTakeoffRoute &result, bool &stopped, int pin,
                   const Frame &current);
        // Advance one typed predecessor at a time for this input pin.
        // Called by Docking::visitBackwardTerminals().
        bool run(fpga::Tile &target, fpga::Coord source_hint,
                 BackwardResolveIndex &index, std::ostream *decisions,
                 BackwardTakeoffRoute &result, bool &stopped, int pin);
        // Log the Tile and typed node at a backward ingress.
        // Called by Docking::TerminalSearch::trace().
        static void debug_ingress(std::ostream *out, fpga::Tile &tile,
                                  fpga::CBNodeNameType type, int node);
    };

    // Retain the first nonempty cut reported by backward Docking.
    // Called by Docking::recordBackwardDstBlock() and Docking::recordBackwardSourceBlock().
    static void
    retainBackwardBlocked(BackwardTakeoffRoute &result,
                          const std::vector<fpga::RouteCutNode> &cuts);

    // Own terminal-search vectors and lease only this selected ingress.
    // Called by Docking::TerminalSearch::trace(), Docking::visitBackwardTerminals() and TraceRouteBackward::run().
    // Each ingress node has its own lease mask and must be checked before the branch is claimed.
    bool visitLeasedIngress(
        const BackwardTerminalIngress &ingress, fpga::Tile &target,
        const std::function<bool(const BackwardTerminalIngress &)> &visitor)
        const;
    // Enumerate bounded terminal ingress paths that preserve other packed inputs.
    // Called by TraceRouteBackward::run() and moveTrunkSink().
    void visitBackwardTerminals(
        fpga::Tile &target, NodeMask pins, fpga::Coord source_hint,
        BackwardResolveIndex &index, std::ostream *decisions,
        BackwardTakeoffRoute &result, bool &stopped,
        size_t &remaining_expansions, const NodeMask &reserved_terminal_joints,
        const std::function<bool(const BackwardTerminalIngress &)> &visitor)
        const;

    // Describe one compact DST-to-LOCAL connection and the nodes it must lease.
    // Called by Docking::visitBackwardTerminals() and visitTrunkGrounding().
    static BackwardTerminalIngress compactIngress(
        fpga::Tile &tile, int pin, const fpga::CBType::TerminalEntry &entry);

    struct DriverStateScope
    {
        std::vector<std::pair<fpga::Tile *, fpga::CBState>> saved;
        // Present the caller's explicit driver view only at the Docking boundary.
        // Called by Docking::visitLeasedIngress().
        // Every saved state belongs to a different Tile whose leases must be installed.
        explicit DriverStateScope(const Docking &docking);
        // Restore the saved driver Tile leases in reverse order.
        // Called on scope exit in Docking::visitLeasedIngress().
        // Restore operations follow the reverse order of the saved Tile states.
        ~DriverStateScope();
    };

    struct TerminalLeaseScope
    {
        std::span<const BackwardTerminalNode> nodes;
        bool leased = false;
        // Release the terminal nodes claimed by this scope.
        // Called on scope exit in Docking::visitLeasedIngress().
        // Each lease refers to a specific Tile, node type and bit.
        ~TerminalLeaseScope();
    };

    // Access the exact typed occupancy bit used by an ingress path.
    // Called by Docking::TerminalLeaseScope::~TerminalLeaseScope(), Docking::visitLeasedIngress() and DriverDockingSearch::next().
    static NodeMask &terminalMask(fpga::Tile &tile, fpga::CBNodeNameType type);

    // Build inverse connectivity and angle-order indexes before tracing.
    // Called by TraceRouteBackward::isDeadend(), TraceRouteBackward::run() and moveTrunkSink().
    // Each indexed arrival has its own source Tile and node to register.
    static void prepareBackwardTrace(BackwardResolveIndex &index);

    // Docking owns access to vector enumeration; repair uses these entrypoints.
    // Called by RouteDesign::routeFanoutConnection(), RouteDesign::visitTakeoffJumps(),
    // RouteDiagnostic::enter(), countAvailableForkExits(), dumpContinuationOptionsLog() and
    // hasRoutableExitFromDst(), with calls in conn_names_test.cpp, fanout_gap_replay.cpp,
    // moving_incident_retry.cpp, moving_test.cpp, routing_test.cpp and source_order_collision.cpp.
    static const std::vector<uint16_t> *srcNodes(const fpga::CBType &type,
                                                 fpga::CBNodeNameType from_type,
                                                 int from_value)
    {
        return FullSearch::srcNodes(type, from_type, from_value);
    }

    // Retrieve SRCs ordered by the requested departure angle.
    // Used in angle_priority.cpp and source_order_collision.cpp.
    static const std::vector<uint16_t> &orderedSrcNodes(fpga::CBType &type,
                                                        fpga::Coord angle)
    {
        return FullSearch::orderedSrcNodes(type, angle);
    }

    // Retrieve SRCs reachable from the typed node in departure-angle order.
    // Called by RouteDiagnostic::audit_candidates(), with calls in angle_priority.cpp, dst_by_src_test.cpp,
    // fanout_gap_replay.cpp, fanout_search_budget.cpp, moving_test.cpp and source_order_collision.cpp.
    static const std::vector<uint16_t> &
    orderedSrcNodes(fpga::CBType &type, fpga::CBNodeNameType from_type,
                    int from_value, fpga::Coord angle)
    {
        return FullSearch::orderedSrcNodes(type, from_type, from_value, angle);
    }

    // Export and diagnostics read loaded aliases through Docking's full view.
    // Called by fromWireName() and srcWireName(), with calls in cb_names_test.cpp, cb_sharing_test.cpp and conn_names_test.cpp.
    static const fpga::CBConnName *
    connName(const fpga::CBType &type, fpga::CBNodeNameType from_type,
             int from_value, fpga::CBNodeNameType to_type, int to_value)
    {
        return FullSearch::connName(type, from_type, from_value, to_type,
                                    to_value);
    }

    // Retrieve physical connection names for a typed Crossbar arc.
    // Called by Tech.cpp:selectConcreteConn() and selectConcreteConn(), with calls in conn_names_test.cpp.
    static const std::vector<fpga::CBConnName> *
    connNames(const fpga::CBType &type, fpga::CBNodeNameType from_type,
              int from_value, fpga::CBNodeNameType to_type, int to_value)
    {
        return FullSearch::connNames(type, from_type, from_value, to_type,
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
    // A fixed endpoint can ask for full Docking after its available fast hops.
    std::function<bool(fpga::Tile &, fpga::CBNodeNameType, int,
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

    // Moving supplies placement eligibility independently of route completion.
    using PlacementAllowed = std::function<bool(fpga::Tile &)>;
    PlacementAllowed placement_allowed;
    // The Moving reporter classifies every reached candidate and checks
    // placement eligibility before trying to pack it.
    bool inspect_ineligible_arrivals = false;

    // Moving may cross an ineligible Tile without attempting cell placement.
    // Called by Docking::canPlaceAtReverseLanding(), Docking::canProbeSink(),
    // Docking::recordBackwardDstBlock(), Docking::tryDriver(), RouteDesign::moveUnfinishedCellImpl(),
    // TraceRouteBackward::next(), TraceRouteBackward::tryBlockedTakeoff(), TraceRouteForward::canFinishJump()
    // and TraceRouteForward::next().
    bool canPlaceIn(fpga::Tile &tile) const;

    // Decide whether a sink probe may inspect this arrival Tile.
    // Called by Docking::tryTerminal() and TraceRouteForward::next().
    bool canProbeSink(fpga::Tile &tile) const;
    // Check whether the forward trace has a mapped terminal or a physical exit.
    // Called by TraceRouteForward::next().
    bool canContinueIn(const fpga::Tile &tile) const;
    // A reserved input LOCAL may be visited only when this docking attempt can accept it as its own terminal.
    // Called by Docking::canEnterReservedLocal(), TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
    bool hasLocalTerminal() const;
    // Allow a reserved input LOCAL only when Docking has a local terminal to test.
    // No in-tree callers.
    bool canEnterReservedLocal(fpga::Tile &tile, int node) const;
    // Protect an input LOCAL from use as an intermediate transit node.
    // Called by TraceRouteForward::next().
    bool blocksReservedTransit(fpga::Tile &tile, int node, bool root) const;
    // Accept a reached terminal from the correct node perspective.
    // Called by Docking::appendTerminal().
    bool tryTerminal(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
                     bool root_dst, std::vector<fpga::Wire> &terminal) const;
    // Append a completed terminal to the caller-owned path, without a trace-local vector.
    // Called by TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
    // The terminal wires must be appended individually in their existing order.
    bool appendTerminal(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
                        bool root_dst, bool terminal_only,
                        std::vector<fpga::Wire> &path) const;

    // Preserve a blocked landing for the caller's later targeted cut attempt.
    // Called by TraceRouteForward::next().
    void recordBlockedArrival(fpga::Tile &tile, int dst) const;
    // Check a candidate source placement while its speculative path is leased.
    // Called by Docking::tryDriver() and TraceRouteBackward::run().
    bool hasDriver() const;
    // Try the driver placement callback for an eligible Tile and SRC.
    // Called by TraceRouteBackward::next().
    bool tryDriver(fpga::Tile &tile, int src,
                   BackwardTakeoffChoice &choice) const;
    // Check the caller's cancellation callback during forward or backward routing.
    // Called by Docking::TerminalSearch::trace(), TraceRouteBackward::next(), TraceRouteBackward::tryBlockedTakeoff() and TraceRouteForward::next().
    bool searchStopped() const;
    // Look up the saved Crossbar state for this driver placement probe.
    // Called by Docking::driverState().
    const fpga::CBState *driverStateOverride(fpga::Tile &tile) const;
    // Read the driver's saved Crossbar state when present, otherwise the live Tile state.
    // Called by Docking::TerminalSearch::consider(), Docking::recordBackwardDstBlock() and Docking::visitBackwardTerminals().
    const fpga::CBState &driverState(fpga::Tile &tile) const;
};

// Moving Trunks probes eligible landings as it reaches them.
// Called by routeBackwardToAnchors() and routeBackwardToInput(), with calls in docking_test.cpp, fanout_gap_replay.cpp and moving_test.cpp.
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
    const BackwardTakeoffStateView *state_view = nullptr,
    const RouteLandingOffsets *anchors = nullptr,
    const BackwardTakeoffProbe &preferred_probe = {},
    const BackwardTakeoffPathProbe &path_probe = {});

// Prove an input using its fixed driver or retained tree, with an optional hop-depth limit and caller cancellation, but no expansion/probe count limit.
// Used in docking_test.cpp, moving_test.cpp and source_candidate_inputs.cpp.
BackwardTakeoffRoute routeBackwardToInput(
    fpga::Tile &target_tile, NodeMask pin_nodes, fpga::Coord source_hint,
    int radius, const BackwardTakeoffProbe &source_probe,
    BackwardResolveIndex *backward_index, const BackwardTakeoffCancel &cancel,
    const BackwardTakeoffStateView *state_view,
    const RouteLandingOffsets *anchors, int max_depth = 0);

// Search destination-to-source until a free suffix reaches an existing partial-route landing; no placement or source-local probe is performed.
// Used in docking_test.cpp.
BackwardTakeoffRoute routeBackwardToAnchor(
    fpga::Tile &target_tile, NodeMask pin_nodes,
    fpga::Tile &landing_tile, int dst, int max_depth, int radius,
    BackwardResolveIndex *backward_index = nullptr,
    const BackwardTakeoffCancel &cancel = {}, size_t max_expansions = 32768);

// Search in breadth-first hop order for a reachable retained prefix landing.
// Called by RouteDesign::tryCompleteMovingSourcePrefix() and routeBackwardToAnchor(), with calls in docking_test.cpp and moving_test.cpp.
//
// For duplicate numeric anchors, keep the first (newest) prefix entry.
BackwardTakeoffRoute routeBackwardToAnchors(
    fpga::Tile &target_tile, NodeMask pin_nodes,
    const RouteLandingOffsets &anchors, int max_depth, int radius,
    BackwardResolveIndex *backward_index = nullptr,
    const BackwardTakeoffCancel &cancel = {}, size_t max_expansions = 32768);

// Join the already-proven free forward and backward paths through one exact bridge after its transit owners have been removed.
// Called by traceFixedConnection(), with calls in 3.3_endpoint_preemption_proof.cpp and docking_test.cpp.
bool materializeDockingBridge(const DockingBridgeBlocker &bridge,
                              DockingResult &result);

// Bidirectional grounding fallback: connect a routed forward frontier to one destination-entry rail by exploring only loaded crossbar masks and jump deltas.
// Called by Docking::visitBackwardTerminals(), DriverDockingSearch::next(),
// RouteDesign::routeFanoutConnection(), RouteRepair::traceNearbyGapBackward(),
// TraceRouteBackward::tryFixedDriverDocking(), dockGrounding(), dockIOB(), dockRetainedBoundary(),
// traceFixedConnection() and traceMovingConnection().
//
// The default hop budget is twice the radius for each search direction. An explicit max_depth is retained for
// bounded diagnostic probes.
constexpr int dockingHopLimit(int radius)
{
    return 2 * radius;
}

// Find a free approach or a complete path with an occupied final entry.
// Called by RouteDesign::routeDesign(), dockIOB(), traceFixedConnection() and traceMovingConnection(), with
// calls in 3.1_start_grounding_within_five.cpp, 3.3_endpoint_preemption_proof.cpp and docking_test.cpp.
//
// An explicit Takeoff start may also report its occupied first hop. Docking does not change owners or write
// deadends.
DockingResult dockGrounding(
    fpga::Tile &forward_tile, int forward_dst,
    const std::string &forward_dst_wire, fpga::Tile &target_tile,
    NodeMask pin_nodes, int max_depth = -1, int radius = fpga::GROUNDING_RADIUS,
    bool trace_backward_attempts = false,
    NodeMask reserved_terminal_joints = {},
    BackwardResolveIndex *backward_index = nullptr, bool source_local = false,
    bool allow_takeoff_preemption = false,
    size_t *expansions_left = nullptr);

// Dock a source-connected fork to the cut binding's retained DST or private input.
// Called by repairFromRetainedFork().
DockingResult dockRetainedBoundary(fpga::Tile &anchor, int dst, fpga::Tile &target,
                                fpga::CBNodeNameType kind, int node, NodeMask reserved_joints,
                                const NodeMask &private_joints, BackwardResolveIndex &index,
                                bool allow_takeoff, size_t &budget);

// Search forward from a mapped driver LOCAL to the exact DST in a traced suffix.
// Called by TraceRouteBackward::tryFixedDriverDocking(), with calls in backwards_resolve.cpp.
bool dockTakeoffFromDriver(fpga::Tile &driver_tile, const NodeMask &output_locals,
                           fpga::Tile &anchor_tile, int anchor_dst,
                           std::vector<fpga::Wire> &prefix, size_t &expansions_left,
                           const BackwardTakeoffCancel *cancel = nullptr,
                           const FixedTakeoffPreemptionProbe &occupied_takeoff = {});

// I/O endpoint docking uses the same bounded full search with a wider window.
// Called by traceFixedConnection() and traceMovingConnection(), with calls in 3.4_io_grounding.cpp and docking_test.cpp.
DockingResult dockIOB(fpga::Tile &forward_tile, int forward_dst,
                      const std::string &forward_dst_wire,
                      fpga::Tile &target_tile, NodeMask pin_nodes,
                      bool trace_backward_attempts = false,
                      NodeMask reserved_terminal_joints = {},
                      size_t *expansions_left = nullptr);

// Exact physical predecessors for the numeric reverse trace.
// Called by Docking::TerminalSearch::trace() and RouteDesign::repairTaskGapsImpl(), with calls in
// 6.1_close_nearby_gap.cpp, backwards_resolve.cpp and source_candidate_inputs.cpp.
//
// LOCAL links retain their literal grid coordinates.
void visitBackwardPhysicalSources(
    BackwardResolveIndex &index, fpga::Coord at, fpga::CBNodeNameType type,
    int node, const fpga::RepairIncomingSourceVisitor &visit);


// Keep the normal incremental search depth inside the docking window.
// Called by traceFixedConnection(), with calls in routing_test.cpp.
//
// The newest accepted in-window node is selected as the docking anchor afterward.
inline int suffixDepthBeforeDocking(int start_distance, int docking_radius,
                                    int normal_depth)
{
    (void)start_distance;
    (void)docking_radius;
    return normal_depth;
}

// Try Docking on arrival, before ordinary expansion can leave its window.
// Used in arena_test.cpp and routing_test.cpp.
//
// A nearby source LOCAL can complete through reverse Grounding including Takeoff.
inline bool shouldTryDocking(int depth, int distance, int docking_radius)
{
    return depth >= 0 && distance <= docking_radius;
}

// Docking uses a square coordinate window, matching the bounded search in Docking.cpp.
// Called by traceFixedConnection(), with calls in moving_input_crossbar_replay.cpp and routing_test.cpp.
inline int dockingWindowDistance(const fpga::Coord &from, const fpga::Coord &to)
{
    return std::max(std::abs(from.x - to.x), std::abs(from.y - to.y));
}

// Select an exact blocked terminal path only when no physically incoming path to the requested local has every required DST and joint resource free.
// Called by RouteDesign::preemptGroundingTerminal() and groundingPreemptionPath(), with calls in grounding_preemption.cpp.
//
// Test each terminal because entries can use different JOINTs even with the same DST.
template <typename IsPreemptible>
GroundingTerminalPath groundingPreemptionPath(fpga::CBType &type,
                                              const fpga::CBState &state,
                                              int local, NodeMask incoming_dsts,
                                              NodeMask unavailable_joints,
                                              IsPreemptible &&is_preemptible)
{
    GroundingTerminalPath none;
    if (local < 0 || local >= CB_MAX_NODES)
    {
        return none;
    }

    const std::vector<fpga::CBType::TerminalEntry> &entries =
        pnr::localSearchEntries(type, local);
    auto leased = [&](const fpga::CBType::TerminalEntry &entry)
    {
        return state.dst_busy.jump.testBit(entry.dst) ||
               (entry.joint >= 0 &&
                (state.joint_busy.jump.testBit(entry.joint) ||
                 unavailable_joints.testBit(entry.joint))) ||
               (entry.joint2 >= 0 &&
                (state.joint_busy.jump.testBit(entry.joint2) ||
                 unavailable_joints.testBit(entry.joint2)));
    };

    for (const fpga::CBType::TerminalEntry &entry : entries)
    {
        if (incoming_dsts.testBit(entry.dst) && !leased(entry))
        {
            return none;
        }

    }

    for (const fpga::CBType::TerminalEntry &entry : entries)
    {
        if (!incoming_dsts.testBit(entry.dst) || !leased(entry))
        {
            continue;
        }

        GroundingTerminalPath path{entry.dst, entry.joint, entry.joint2};
        if (is_preemptible(path))
        {
            return path;
        }

    }

    return none;
}

// Search for a preemptible Grounding entry with no extra JOINT reservations.
// Used in grounding_preemption.cpp.
template <typename IsPreemptible>
GroundingTerminalPath groundingPreemptionPath(fpga::CBType &type,
                                              const fpga::CBState &state,
                                              int local, NodeMask incoming_dsts,
                                              IsPreemptible &&is_preemptible)
{
    return groundingPreemptionPath(type, state, local, incoming_dsts,
                                   NodeMask{},
                                   std::forward<IsPreemptible>(is_preemptible));
}

} // namespace pnr
