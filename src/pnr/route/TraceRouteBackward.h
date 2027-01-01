#pragma once

#include <absl/container/flat_hash_map.h>
#include "RouteLanding.h"
#include "Device.h"
#include "RouteEndpoints.h"
#include "FastSearch.h"
#include "RouteDiagnostic.h"
#include "TraceRouteCommon.h"

#include <array>
#include <functional>
#include <variant>
#include <limits>
#include <optional>
#include <ostream>
#include <span>
#include <vector>

namespace pnr
{

struct BackwardComponent;
struct RouteSearchBudget;

struct FixedDriverTakeoff
{
    fpga::Tile *tile;
    NodeMask output_locals;
};

// A view of the current recursive frame. The trace owns both route buffers.
struct BackwardArrival
{
    fpga::Tile *tile;
    int dst;
    size_t depth;
    const std::vector<fpga::Wire> &reverse_edges;
    const BackwardTerminalIngress &ingress;

    // Materialize a route only for an accepted endpoint or a diagnostic.
    // Called by visitAllFastPathsToAnchor() and visitBackwardToTakeoff().
    std::vector<fpga::Wire> suffix() const;
};

// Endpoint policy supplied by the owner of a Landing or Takeoff proof.
struct BackwardEndpoint
{
    absl::FunctionRef<SearchStep(const BackwardArrival &)> enter;
    absl::FunctionRef<bool(const BackwardArrival &, const BackwardResolveSource &)> admit;
    absl::FunctionRef<bool(const BackwardArrival &, const BackwardResolveSource &)> probe;
    absl::FunctionRef<SearchStep(const BackwardArrival &, bool)> predecessor;
    // Reverse Landing must still take one JUMP from this Tile after each transit.
    const fpga::Tile *departure = nullptr;
    // A physical approach can order direct transit but cannot establish a connection.
    const fpga::Tile *preferred_tile = nullptr;
    int preferred_dst = -1;
};

// Reverse angle-guided routing: one recursive invocation per Tile/CB hop.
struct TraceRouteBackward
{
    using TerminalIngress = BackwardTerminalIngress;
    using RetainedCandidate = absl::FunctionRef<bool(size_t, const std::vector<fpga::Wire> &)>;
    using ReachedDriver = absl::FunctionRef<bool(const BackwardTakeoffRoute &)>;
    static constexpr int ROUTE_POS_TRANSIT = 1;
    const RouteEndpoints *docking = nullptr;
    std::span<const FixedDriverTakeoff> fixed_driver_tiles;
    std::optional<fpga::Coord> fixed_driver_position;
    bool fixed_driver_retrace = false;
    RouteOvershoot overshoot;
    const RouteAnchorOffsets *retained_anchors = nullptr;
    const TakeoffPathAccept *accept_route = nullptr;
    const RetainedCandidate *accept_retained_candidate = nullptr;
    const ReachedDriver *try_reached_driver = nullptr;
    size_t *moving_work_left = nullptr;
    RouteSearchEngine engine = RouteSearchEngine::trace_backward;
    size_t max_expansions = 32768;

    // Reverse jumps may terminate in the source Tile without another DST.
    // Used in fanout_gap_replay.cpp.
    static bool isDeadend(fpga::Tile &tile, int dst, fpga::Coord destination,
                          const BackwardResolveIndex &index);
    // Propagate only persistent reverse DST marks; occupancy may later change.
    // Called by TraceRouteBackward::visitAllFastBackward(), with calls in fanout_gap_replay.cpp.
    static bool markDeadend(fpga::Tile &tile, int dst,
                            const BackwardResolveIndex &index);
    // Log the backward trace Tile, DST and target coordinates.
    // Called by TraceRouteBackward::visitAllFastBackward().
    static void debug_trace(std::ostream *out, fpga::Tile &tile, int dst,
                            fpga::Coord source_hint);
    // Log the result of probing a candidate Takeoff SRC.
    // Called by TraceRouteBackward::visitAllFastBackward().
    static void debug_probe(std::ostream *out, fpga::Tile &tile, int src,
                            bool accepted);
    // Report the exact DST where the branch reached the current depth limit.
    // Called by TraceRouteBackward::visitAllFastBackward().
    static void debug_depth_limit(std::ostream *out, fpga::Tile &tile,
                                  int dst, size_t depth);

    // One route buffer belongs to the attempt, never to a recursive frame.
    std::vector<fpga::Wire> reverse_edges;

    // Release exactly the nodes leased by this physical hop on return.
    struct HopLeases
    {
        struct Bit
        {
            NodeMask *mask;
            int node;
        };

        std::array<Bit, 4> bits{};
        size_t count = 0;
        bool leased = true;

        // Reserve an available node bit and remember which mask this hop changed.
        // Called by TraceRouteBackward::visitAllFastBackward().
        void lease(NodeMask &mask, int node)
        {
            if (node >= 0 && !mask.testBit(node))
            {
                mask.setBit(node);
                bits[count++] = {&mask, node};
            }

        }

        // Clear the node leases that this backward hop acquired.
        // Called on scope exit in TraceRouteBackward::visitAllFastBackward().
        // The recorded bits can belong to different masks and must be cleared on their owning Tiles.
        ~HopLeases()
        {
            release();
        }

        void release();
        bool reacquire();
    };

    // Write the one accepted or diagnostic route into its caller-owned buffer.
    // Called by TraceRouteBackward::visitAllFastBackward(), TraceRouteBackward::retain_failure() and TraceRouteBackward::tryBlockedTakeoff().
    static void writeSuffix(std::vector<fpga::Wire> &path,
                            const std::vector<fpga::Wire> &reverse_edges,
                            const TerminalIngress &ingress)
    {
        path.assign(reverse_edges.rbegin(), reverse_edges.rend());
        path.insert(path.end(), ingress.suffix.begin(), ingress.suffix.end());
    }

    // Retain the longest failed suffix for diagnostics and cancellation.
    // Called by TraceRouteBackward::visitAllFastBackward().
    static void retain_failure(BackwardTakeoffRoute &result, fpga::Tile &tile,
                               int dst,
                               const std::vector<fpga::Wire> &reverse_edges,
                               const TerminalIngress &ingress);

    // Build one physical jump with the chosen takeoff or transit endpoint.
    struct EdgeBuilder
    {
        fpga::Tile &arrival_tile;
        int arrival_dst;
        const BackwardResolveSource &source;

        // Build the reverse trace edge using the selected LOCAL, JOINTs and Takeoff status.
        // Called by TraceRouteBackward::visitAllFastBackward() and TraceRouteBackward::tryBlockedTakeoff().
        fpga::Wire operator()(int local, int joint, int joint2,
                              bool takeoff_edge = false) const
        {
            auto &tile = *source.tile;
            fpga::Wire wire;
            wire.from = tile.coord;
            wire.to = arrival_tile.coord;
            wire.local = local;
            wire.jump = source.src;
            wire.route_jump = source.route_jump;
            wire.dst = arrival_dst;
            wire.joint = joint;
            wire.joint2 = joint2;
            wire.pos = takeoff_edge ? 0 : ROUTE_POS_TRANSIT;
            const auto type =
                takeoff_edge ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST;
            wire.from_wire_name =
                fromWireName(tile, type, local, source.src, joint, {});
            wire.src_wire_name =
                srcWireName(tile, type, local, source.src, joint, {});
            if (const auto *name = arrival_tile.cb_type->nodeName(
                    fpga::CB_NODE_DST, arrival_dst))
                wire.dst_wire_name = *name;
            return wire;
        }

    };

    // Prepend the exact typed Takeoff arcs and physical first jump to a traced suffix.
    // Called by TraceRouteBackward::visitAllFastBackward() and TraceRouteBackward::tryBlockedTakeoff().
    static void prependTakeoff(std::vector<fpga::Wire> &path, const EdgeBuilder &edge,
                               const BackwardTakeoffChoice &takeoff);

    // Read the immutable direction views prepared for a reverse hop.
    // Called by TraceRouteBackward::visitAllFastBackward().
    static const DirectionMasks *backwardDirections(
        const BackwardResolveIndex &index, const fpga::Tile &tile);
    // Borrow the incoming JUMPs for one Tile and DST.
    // Called by isDeadend(), markDeadend(), visitAllFastBackward(), tryBlockedTakeoff(), endpoint joins and replacement search.
    static BackwardIncoming incomingJumps(const BackwardResolveIndex &index,
                                                 const fpga::Tile &arrival, int dst);
    // Read direct inverse masks already prepared for this immutable CB type.
    // Called by TraceRouteBackward::visitAllFastBackward().
    static const BackwardCrossbarMasks *
    reverseMasks(const BackwardResolveIndex &index, const fpga::CBType &type);

    // A nearby fixed driver can complete at the anchor without reverse transit.
    // Called by TraceRouteBackward::visitAllFastBackward().
    // A fixed resource can expose its output on more than one routing Tile.
    bool nearFixedDriver(const fpga::Tile &anchor) const;
    // Keep separate free and occupied Takeoff work for the current DST.
    struct BridgeTakeoffWork
    {
        size_t free;
        size_t occupied;
    };

    // Charge a fixed Takeoff to both the connection and the current bridged approach.
    // Called by TraceRouteBackward::visitAllFastBackward() at an exact direction switch.
    bool tryForwardJoin(fpga::Tile &anchor, int dst,
                        BackwardTakeoffRoute &result, const TerminalIngress &ingress,
                        size_t &remaining_expansions, size_t *takeoff_work_left,
                        RouteSearchBudget *root_budget, BackwardResolveIndex &index,
                        size_t nearby_takeoff_limit, size_t takeoff_hops,
                        BridgeTakeoffWork *bridge_work, const TracePathLeases *trace_leases,
                        bool *hop_cutoff = nullptr);

    struct RetainedBounds
    {
        fpga::Coord lowest;
        fpga::Coord highest;

        bool narrow(fpga::Coord reached, fpga::Coord sink, int overshoot_tiles);
        bool contains(fpga::Coord anchor) const;
    };

    struct BackwardPass
    {
        BackwardResolveIndex &index;
        BackwardTakeoffRoute &result;
        const TerminalIngress &ingress;
        RouteSearchBudget *root_budget;
        size_t depth_limit, root_hop_limit;
        bool &cutoff;
        std::ostream *decisions = nullptr;
        size_t *takeoff_work_left = nullptr;
        size_t nearby_takeoff_limit = 0;
        BackwardTakeoffStateView *path_states = nullptr;
        BackwardRouteDepth *route_depth = nullptr;
        const BackwardEndpoint *endpoint = nullptr;
        size_t landing_depth = 0;
    };

    struct BackwardStep
    {
        fpga::Coord source_hint;
        bool &stopped;
        size_t &remaining_expansions;
        size_t depth = 0;
        bool entering_tile = false;
        const RetainedBounds *retained_bounds = nullptr;
        const RoutePlacementBounds *placement_bounds = nullptr;
        bool retained_branch_has_work_share = false;
        BridgeTakeoffWork *bridge_work = nullptr;
        const TracePathLeases *leases = nullptr;
    };

    struct BackwardRoute
    {
        const BackwardPass &pass;
        fpga::Tile &tile;
        int dst;
        const BackwardStep &step;
    };
    struct IncomingJumps
    {
        const BackwardResolveIndex &index;
        const fpga::Tile &tile;
        int dst;
        fpga::Coord angle;
        absl::FunctionRef<bool(const BackwardResolveSource &, CrossbarTransit)> visit;
        absl::FunctionRef<bool()> stopped;
    };
    using BackwardRequest = std::variant<BackwardRoute, IncomingJumps,
        std::reference_wrapper<const BackwardComponent>>;
    bool visitAllFastBackward(const BackwardRequest &request);

    bool acceptReachedDriver(const BackwardTakeoffRoute &route, RouteSearchBudget *budget,
                             const TracePathLeases *trace_leases);

    // Finish only at the driver on an occupied first jump.
    // Called by TraceRouteBackward::visitAllFastBackward().
    // Each occupied Takeoff candidate needs an independent physical proof and cancellation check.
    bool tryBlockedTakeoff(fpga::Tile &arrival_tile, int arrival_dst,
                           fpga::Coord source_hint, BackwardResolveIndex &index,
                           BackwardTakeoffRoute &result,
                           const TerminalIngress &ingress,
                           RouteSearchBudget *probe_parent_budget,
                           const RoutePlacementBounds *placement_bounds,
                           const BackwardResolveSource *known_source = nullptr,
                           const TracePathLeases *trace_leases = nullptr,
                           LocalSearchDepth depth = {});

    // One depth attempt on a leased suffix. A placement probe may spend only a
    // share of the root budget, so its remaining states are borrowed separately.
    struct LandingDepth
    {
        RouteSearchBudget &budget;
        size_t &work;
        size_t limit;
        size_t root_limit;
        bool &cutoff;
        size_t landing_depth;
        bool entering_tile = false;
        const RetainedBounds *retained_bounds = nullptr;
        const RoutePlacementBounds *placement_bounds = nullptr;
        const BackwardEndpoint *endpoint = nullptr;
    };

    // Bind the caller's endpoint resolution and search state, independent of
    // the number of edges in the retained prefix.
    struct IngressVisitor
    {
        TraceRouteBackward &trace;
        fpga::Coord source_hint;
        BackwardResolveIndex &index;
        std::ostream *decisions = nullptr;
        BackwardTakeoffRoute &result;
        bool &stopped;
        size_t *takeoff_work_left = nullptr;
        size_t hop_limit = std::numeric_limits<size_t>::max();
        size_t nearby_takeoff_limit = 0;
        BackwardTakeoffStateView *path_states = nullptr;
        bool prefer_shallow_placement = false;
        BackwardRouteDepth *route_depth = nullptr;

        // A STEP owns one allowance per external DST across all its suffixes.
        struct StepWork
        {
            const fpga::Tile &target;
            size_t &remaining;
            absl::flat_hash_map<std::pair<const fpga::Tile *, int>, size_t> &by_dst;
            bool &limit_reached;
            size_t checkpoint = remaining;
        };

        // A physical endpoint borrows the live search budget, including work
        // already spent screening arrivals. It is not a prefix-length flag.
        struct EndpointBudget
        {
            RouteSearchBudget &budget;
            bool &cutoff;
            const BackwardEndpoint &endpoint;
        };
        const EndpointBudget *endpoint_budget = nullptr;

        void chargeLanding(StepWork &step) const;
        bool visitIngress(const BackwardTerminalIngress &ingress, size_t depth,
                          StepWork *step) const;

        // The admission policy holds the terminal leases throughout this call.
        // Neither the caller nor an admission adapter binds a reverse search.
        template<class Admission>
        void visitLanding(const landing_detail::LandingEntryPass &pass,
                          const Admission &admission, StepWork *step = nullptr) const
        {
            const auto visit = [&](const BackwardTerminalIngress &ingress, size_t depth)
            {
                return visitIngress(ingress, depth, step);
            };
            landing_detail::visitAllLeasedIngresses(pass, admission, visit);
            if (step)
                chargeLanding(*step);
        }

        // Run the same reverse search while the caller still holds the suffix.
        bool visitAtDepth(const BackwardTerminalIngress &ingress, const LandingDepth &depth) const;

        // Schedule depth attempts when resolving the driver during the search.
        bool visitScheduledIngress(const BackwardTerminalIngress &ingress, size_t landing_depth,
                                   size_t *shared_ingress_work = nullptr) const;
    };

    // Establish one attempt context with the sink's packing reservations.
    // Called by visitBackwardTraceToTakeoff().
    BackwardTakeoffRoute visitBackward(fpga::Tile &target, NodeMask pins,
                             fpga::Coord source_hint,
                             BackwardResolveIndex &index,
                             std::ostream *decisions,
                             const BackwardTerminalIngress *landing,
                             const NodeMask &reserved_terminal_joints,
                             size_t *takeoff_work_left,
                             size_t hop_limit = std::numeric_limits<size_t>::max(),
                             size_t nearby_takeoff_limit = route_detail::full_search_states_per_hop,
                             bool prefer_shallow_placement = false);
};

// Trace back from a sink while preserving the JOINTs reserved for other packed inputs.
// Called by RouteDesign::driverMoving(), with calls in 1.1_start_from_local_also_preemption.cpp,
// 1.2_trace_backward.cpp, 1.4_trace_docking_5x5.cpp, 4.1_fixed_driver_takeoff.cpp, backwards_resolve.cpp,
// fanout_gap_replay.cpp, source_boundary_restarts.cpp and source_local_output.cpp.
//
// Recursive ingress attempts share one explicit expansion allowance.
BackwardTakeoffRoute visitBackwardTraceToTakeoff(
    fpga::Tile &target, NodeMask pins, fpga::Coord source_hint,
    BackwardResolveIndex &index, const BackwardTakeoffProbe &probe,
    const BackwardTakeoffCancel &cancel = {},
    const BackwardTakeoffStateView *state_view = nullptr,
    std::ostream *decisions = nullptr, size_t max_expansions = 32768,
    const RouteEndpoints::PlacementAllowed &placement_allowed = {},
    RouteSearchEngine engine = RouteSearchEngine::trace_backward,
    BackwardBlockedTakeoffProbe blocked_driver_probe = {},
    std::span<const FixedDriverTakeoff> fixed_driver_tiles = {},
    FixedTakeoffPreemptionProbe fixed_takeoff_preemption = {},
    const BackwardTerminalIngress *landing = nullptr,
    const NodeMask &reserved_terminal_joints = {},
    size_t *takeoff_work_left = nullptr,
    const TakeoffPathAccept &accept_route = {}, size_t *moving_work_left = nullptr,
    std::optional<fpga::Coord> fixed_driver_position = std::nullopt,
    RouteOvershoot overshoot = {},
    size_t nearby_takeoff_limit = route_detail::full_search_states_per_hop,
    size_t hop_limit = std::numeric_limits<size_t>::max(),
    bool prefer_shallow_placement = false, size_t initial_moving_depth = 0,
    const TraceRouteBackward::ReachedDriver *try_reached_driver = nullptr,
    bool fixed_driver_retrace = false);

} // namespace pnr
