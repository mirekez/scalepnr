#include "RouteEndpoints.h"
#include "FastSearch.h"
#include "RouteDiagnostic.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "InputRepairBudget.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "RoutePreemption.h"
#include "RouteSource.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "Tile.h"
#include "TraceRouteBackward.h"
#include "TraceRouteCommon.h"
#include "TraceRouteForward.h"
#include "Wire.h"

#include <absl/container/flat_hash_map.h>
#include <absl/container/flat_hash_set.h>
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <map>
#include <memory>
#include <ostream>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>

namespace pnr
{
namespace
{

constexpr int ROUTE_POS_SOURCE = 0;
constexpr int ROUTE_POS_TRANSIT = 1;
constexpr int ROUTE_POS_FORK = 2;

// One node or edge owned by its recursive call. Build a vector only when
// reporting a path through the existing public interfaces.
template <class T>
struct EndpointPathLink
{
    T value;
    const EndpointPathLink *parent;
    size_t size = parent ? parent->size + 1 : 1;

    // Append the parent chain first so the emitted wires follow route order.
    // Called by EndpointPathLink::appendInOrder(), ForwardJoinSearch::next().
    // Each parent supplies the preceding fragment, so emission must follow the ordered chain.
    void appendInOrder(std::vector<T> &path) const
    {
        if (parent)
            parent->appendInOrder(path);
        path.push_back(value);
    }
};

using Key = BackwardResolveKey;

using BackwardSource = BackwardResolveSource;

struct ReverseJoinOptions
{
    int max_depth = 5;
    int radius = fpga::ROUTE_DIAGNOSTIC_RADIUS;
    bool trace_backward_attempts = false;
    NodeMask reserved_terminal_joints{};
    BackwardResolveIndex *prebuilt_backward_index = nullptr;
    bool source_local = false;
    bool allow_takeoff_preemption = false;
    size_t *expansions_left = nullptr;
    RouteSearchBudget *net_budget = nullptr;
    bool compact_pass = false;
    const fpga::Coord *forward_origin = nullptr;
    GroundingDepartureCheck *departure_check = nullptr;
    mutable RouteSearchBudget::ProbeTimer probe_timer{};

    // Record when Grounding can observe leases from the previous Forward hop.
    // Called by visitTypedGroundingEntries() and reverseFastSearchToAnchor().
    void inspect(fpga::Coord tile) const
    {
        if (departure_check && departure_check->coord == tile)
            departure_check->inspected = true;
    }

    bool respectsForwardBounds(fpga::Coord from, fpga::Coord to, fpga::Coord sink) const
    {
        return !forward_origin ||
            (!jumpOvershootsTarget(*forward_origin, from, sink) &&
             !jumpOvershootsTarget(*forward_origin, to, sink) &&
             !jumpOvershootsTarget(from, to, sink));
    }
    // Apply the forward trace's original corridor and per-JUMP limit to a reverse proof.
    // Called by visitTypedGroundingEntries(), admit_from() and mark_short_arrivals().

    bool stopped() const
    {
        return (expansions_left && *expansions_left == 0) ||
               InputRepairBudget::stopped() || probe_timer.expired(net_budget);
    }
    // Check work limits on every probe and sample the clock between expansions.
    // Called by expand(), reverseFastSearchToAnchor(), visitTypedGroundingEntries() and fastSearchToGroundingAnchor().

    // Charge one RouteEndpoints expansion against the active repair and search budgets.
    // Called by reverseFastSearchToAnchor() and visitTypedGroundingEntries().
    bool expand() const
    {
        if (stopped() || !RouteSearchBudget::enterSearch(net_budget) || !InputRepairBudget::expand())
            return false;
        if (expansions_left)
            --*expansions_left;
        return true;
    }
};

// Lease one typed node while its outgoing edges are being searched.
// Used by driver RouteEndpoints and the typed Grounding walk to exclude its active path.
struct EndpointNodeLease
{
    NodeMask &occupied;
    int node;
    bool was_busy;
    bool active = true;

    // Claim the node while preserving the existing owner of an approved occupied Takeoff.
    // Called by ForwardJoinSearch::next(), ForwardJoinSearch::visitBlockedJumps() and visitTypedGroundingEntries().
    EndpointNodeLease(NodeMask &occupied, int node)
        : occupied(occupied), node(node), was_busy(occupied.testBit(node))
    {
        occupied.setBit(node);
    }

    void release()
    {
        if (active && !was_busy)
            occupied.clearBit(node);
        active = false;
    }
    // Expose the original occupancy while the caller validates a real route.
    // Called by the destructor and by ForwardJoinSearch() at a reached endpoint.

    bool available() const
    {
        return occupied.testBit(node) == was_busy;
    }
    // Verify that a rejected fold left this lease in its original state.
    // Called by ForwardJoinSearch() before resuming one or several node leases.

    void restore()
    {
        occupied.setBit(node);
        active = true;
    }
    // Restore the lease after all bits in the group have been checked.
    // Called by ForwardJoinSearch() when its active path can continue.

    ~EndpointNodeLease()
    {
        release();
    }
    // Release only the lease added by this branch.
    // Called on scope exit in ForwardJoinSearch and visitTypedGroundingEntries().

};

fpga::Wire typedEndpointEdge(const BackwardTerminalNode &from,
                            const BackwardTerminalNode &to);

// One landing and the edge toward the sink, owned by the current call.
struct ReverseTraceHop
{
    fpga::Tile *tile;
    int dst;
    fpga::InternedString dst_wire;
    const ReverseTraceHop *toward_terminal = nullptr;
    fpga::Wire edge_to_terminal;
    std::span<const fpga::Wire> internal_edges;
    int depth = 0;
    const TypedGroundingPath *terminal_chain = nullptr;

    // Emit the accepted CB hops and the exact arcs into the mapped sink pin.
    // Called by ReverseTraceHop::suffix() and routeBackwardToTakeoff().
    // Each link describes a distinct programmable arc in route order.
    void appendSuffix(std::vector<fpga::Wire> &path) const
    {
        for (auto *hop = this; hop; hop = hop->toward_terminal)
        {
            for (auto *link = hop->terminal_chain; link && link->parent; link = link->parent)
                path.push_back(typedEndpointEdge(link->node, link->parent->node));
            path.insert(path.end(), hop->internal_edges.begin(), hop->internal_edges.end());
            if (!hop->toward_terminal)
                break;
            auto &edge = path.emplace_back(hop->edge_to_terminal);
            if (edge.type == fpga::Wire::WIRE_CROSSBAR && edge.jump >= 0)
                edge.src_wire_name = srcWireName(
                    *hop->tile, edge.pos == ROUTE_POS_SOURCE ? fpga::CB_NODE_LOCAL
                                                            : fpga::CB_NODE_DST,
                    edge.local, edge.jump, edge.joint, edge.from_wire_name);
        }
    }

    // Materialize the RouteEndpoints suffix and mark its physical arrivals.
    // Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
    std::vector<fpga::Wire> suffix() const
    {
        std::vector<fpga::Wire> path;
        appendSuffix(path);
        markGraphArrivals(path);
        return path;
    }
};

// Index the stack-owned node masks for Tiles on one backward RouteEndpoints path.
// Used by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
class ActiveReversePath
{
    using Banks = std::array<__uint128_t *, 2>;
    using Node = std::tuple<const fpga::Tile *, fpga::CBNodeNameType, int>;

    absl::flat_hash_map<const fpga::Tile *, Banks> active;
    // Captured CBs can supply sparse IDs without entries in the dense banks.
    absl::flat_hash_set<Node> unmapped;

    // Find the active bit word for a typed node with a bank number.
    // Called by contains() and NodeMark().
    static __uint128_t &word(Banks banks, fpga::CBNodeNameType kind, int index)
    {
        const bool jump = kind == fpga::CB_NODE_SRC || kind == fpga::CB_NODE_DST;
        return banks[jump][index / 128];
    }

public:
    // Check one exact typed node on the active path.
    // Called by the backward RouteEndpoints anchor, nearby, and physical hop searches.
    bool contains(const fpga::Tile &tile, fpga::CBNodeNameType kind, int node) const
    {
        const auto found = active.find(&tile);
        if (found == active.end())
            return false;
        const int index = tile.cb_type->bankNodeNumber(kind, node);
        if (index < 0)
            return unmapped.contains({&tile, kind, node});
        return word(found->second, kind, index) & (__uint128_t{1} << (index % 128));
    }

    class TileScope
    {
        ActiveReversePath &path;
        fpga::Tile &tile;
        std::variant<std::monostate, std::array<NodeMask256, 2>,
                     std::array<NodeMask1024, 2>> masks;

        // Register the two stack masks while this Tile's first frame is active.
        // Called by TileScope() with the width selected by CBType.
        template <typename Mask>
        void registerMasks()
        {
            auto &storage = masks.emplace<std::array<Mask, 2>>();
            path.active.emplace(&tile, Banks{storage[0].words.data(), storage[1].words.data()});
        }

    public:
        // Keep the first active frame's masks available on a Tile revisit.
        // Called at backward RouteEndpoints roots, compact transits, and typed bridge entries.
        TileScope(ActiveReversePath &path, fpga::Tile &tile) : path(path), tile(tile)
        {
            if (path.active.contains(&tile))
                return;
            if (!tile.cb_type->node_banks_valid)
                tile.cb_type->rebuildNodeBanks();
            if (tile.cb_type->size == 0)
                registerMasks<NodeMask256>();
            else
                registerMasks<NodeMask1024>();
        }

        TileScope(const TileScope &) = delete;
        TileScope &operator=(const TileScope &) = delete;

        // Remove the registry entry before the stack masks go out of scope.
        // Called when a backward RouteEndpoints TileScope leaves its recursive frame.
        ~TileScope()
        {
            if (masks.index() != 0)
                path.active.erase(&tile);
        }
    };

    class NodeMark
    {
        ActiveReversePath &path;
        Node key;
        __uint128_t *bits = nullptr;
        __uint128_t bit = 0;
        bool marked;

    public:
        // Mark a typed node in its Tile's existing scope, rejecting repeats.
        // Called at backward RouteEndpoints roots, compact transits, and typed bridge steps.
        NodeMark(ActiveReversePath &path, fpga::Tile &tile,
                 fpga::CBNodeNameType kind, int node) : path(path), key(&tile, kind, node)
        {
            const int index = tile.cb_type->bankNodeNumber(kind, node);
            if (index < 0)
            {
                marked = path.unmapped.insert(key).second;
                return;
            }

            bits = &word(path.active.find(&tile)->second, kind, index);
            bit = __uint128_t{1} << (index % 128);
            marked = (*bits & bit) == 0;
            *bits |= bit;
        }

        NodeMark(const NodeMark &) = delete;
        NodeMark &operator=(const NodeMark &) = delete;

        // Tell the search whether this step added a new node.
        // Called by the typed backward RouteEndpoints bridge search.
        explicit operator bool() const { return marked; }

        // Remove only the bit inserted by this frame, so sibling paths can use it.
        // Called when a backward RouteEndpoints NodeMark leaves its recursive frame.
        ~NodeMark()
        {
            if (!marked)
                return;
            if (bits)
                *bits &= ~bit;
            else
                path.unmapped.erase(key);
        }
    };
};

// Build the Crossbar and pin fragments for a mapped terminal entry.
// Called by RouteEndpoints::compactIngress(), reverseFastSearchToAnchor() and routeBackwardToTakeoff().
std::array<fpga::Wire, 2> terminalWires(
    const fpga::Tile &tile, int pin, const fpga::CBType::TerminalEntry &entry)
{
    fpga::Wire enter;
    enter.from = enter.to = tile.coord;
    enter.local = entry.dst;
    enter.joint = entry.joint;
    enter.joint2 = entry.joint2;
    enter.pos = ROUTE_POS_TRANSIT;
    enter.dst_wire_name = dstName(tile, entry.dst);
    fpga::Wire endpoint;
    endpoint.type = fpga::Wire::WIRE_TILE_PIN;
    endpoint.from = endpoint.to = tile.coord;
    endpoint.local = pin;
    endpoint.pos = ROUTE_POS_TRANSIT;
    return {enter, endpoint};
}

// Encode a directed transition between two typed RouteEndpoints nodes as a wire.
// Called by ForwardJoinSearch::next(), ForwardJoinSearch::visitJumps(), routeBackwardToTakeoff() and visitTypedGroundingEntries().
fpga::Wire typedEndpointEdge(const BackwardTerminalNode &from,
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

// Build the numeric hop needed to walk a backward RouteEndpoints path.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
fpga::Wire reverseTraceEdge(const BackwardSource &source, const ReverseTraceHop &landing,
                       int node, int joint, int joint2, int position,
                       const fpga::InternedString &node_wire)
{
    fpga::Wire edge;
    edge.from = source.tile->coord;
    edge.to = landing.tile->coord;
    edge.local = node;
    edge.jump = source.src;
    edge.route_jump = source.route_jump;
    edge.dst = landing.dst;
    edge.joint = joint;
    edge.joint2 = joint2;
    edge.pos = position;
    edge.from_wire_name = node_wire;
    edge.dst_wire_name = landing.dst_wire;
    return edge;
}

// Describe the occupied bridge on a RouteEndpoints edge for later preemption.
// Called by reverseFastSearchToAnchor().
BlockedTakeoff blockedTakeoffFromEdge(const fpga::Wire &edge,
                                     const fpga::CBState &state,
                                     bool allow_existing_dst)
{
    BlockedTakeoff blocker;
    blocker.valid = true;
    blocker.tile = edge.from;
    blocker.dst = edge.local;
    blocker.src = edge.jump;
    blocker.joint = edge.joint;
    blocker.joint2 = edge.joint2;
    blocker.landing_tile = edge.to;
    blocker.landing_dst = edge.dst;
    blocker.dst_busy = !allow_existing_dst && state.dst_busy.nodes.testBit(edge.local);
    blocker.src_busy = state.src_busy.nodes.testBit(edge.jump);
    blocker.joint_busy = state.joint_busy.nodes.testBit(edge.joint);
    blocker.joint2_busy = state.joint_busy.nodes.testBit(edge.joint2);
    return blocker;
}

// Select a free Grounding bridge, with an occupied bridge available for a proof or diagnostic.
// Called by reverseFastSearchToAnchor() and freeAnchorLandings().
int selectGroundingJoint(const fpga::Tile &tile, fpga::CBNodeNameType type,
                         int node, int src, int &joint2, bool allow_occupied)
{
    const int joint = selectJointToSrc(tile, type, node, src, &joint2);
    const auto &busy = tile.cb.joint_busy.nodes;
    if (joint < 0 || (!busy.testBit(joint) && !busy.testBit(joint2)))
        return joint;

    const int occupied_joint2 = joint2;
    const int alternate = selectJointToSrc(tile, type, node, src, &joint2, true);
    if (alternate != -2 || !allow_occupied)
        return alternate;

    joint2 = occupied_joint2;
    return joint;
}


int findGroundingLocalRelay(const fpga::CBType &crossbar, int src, const NodeMask &available,
                            absl::FunctionRef<bool(int)> already_used)
{
    if (available == NodeMask{})
        return -1;
    return firstSearchNode(crossbar, fpga::CB_NODE_LOCAL, available, 0, [&](int local)
    {
        return crossbar.local_src.get(local).nodes.testBit(src) && !already_used(local);
    });
}
// Find one free LOCAL connecting this Grounding departure to the exact SRC.
// Called by try_anchor() when testing a resolved incoming arc.

static NodeMask shortGroundingSources(const fpga::Tile &tile, const ForwardSearchMasks &links,
                                      const NodeMask &local_relays)
{
    const auto &crossbar = *tile.cb_type;
    NodeMask sources = links.sources;
    if (links.joints != NodeMask{})
    {
        const auto free_joints = ~tile.cb.joint_busy.nodes;
        const NodeMask first_joints = links.joints & free_joints;
        NodeMask last_joints = first_joints;
        first_joints.for_each_set_bit([&](int joint)
        {
            last_joints |= crossbar.joint_joint.get(joint).nodes;
            return false;
        });
        (last_joints & free_joints).for_each_set_bit([&](int joint)
        {
            sources |= crossbar.joint_src.get(joint).nodes;
            return false;
        });
    }
    local_relays.for_each_set_bit([&](int local)
    {
        sources |= crossbar.local_src.get(local).nodes;
        return false;
    });
    return sources & ~tile.cb.src_busy.nodes;
}
// Collect direct SRCs and exits within the compact two-JOINT or one-LOCAL Grounding path.
// Called by hasFreeDstDepartureSrc() and mark_short_arrivals().
// Each numeric LOCAL or JOINT supplies a separate adjacency mask in the same node space.

bool hasFreeDstDepartureSrc(fpga::Tile &tile, int dst)
{
    const auto &crossbar = *tile.cb_type;
    const auto links = forwardSearchMasks(crossbar, fpga::CB_NODE_DST, dst);
    if ((links.sources & ~tile.cb.src_busy.nodes) != NodeMask{})
        return true;
    const auto available_locals = links.locals == NodeMask{}
        ? NodeMask{} : links.locals & ~blockedTransitLocals(tile);
    const auto sources = shortGroundingSources(tile, links, available_locals);
    return sources.for_each_set_bit([&](int src)
    {
        return !crossbar.dst_by_src.get(src).empty();
    });
}
// Check whether a free direct, JOINT or LOCAL departure can reach a resolved SRC.
// Called by reverseFastSearchToAnchor() before starting a reverse approach.
// Each resolved SRC can accept different relays through live Crossbar nodes.

// Collect the free physical landing DSTs of the exact anchor, grouped by Tile.
// Called by reverseFastSearchToAnchor().
// SRCs can resolve to multiple Tiles and DSTs, so each physical mapping needs its own check.
bool visitWithGroundingLeases(const TypedGroundingPath &path,
                              absl::FunctionRef<bool()> visit)
{
    if (!path.parent)
        return visit();
    auto &mask = RouteEndpoints::terminalMask(*path.node.tile, path.node.type);
    const EndpointNodeLease lease{mask, path.node.node};
    return visitWithGroundingLeases(*path.parent, visit);
}

bool visitTypedGroundingEntries(fpga::Tile &tile, int pin,
                                const ReverseJoinOptions &options, int &backward_pop_count,
                                absl::FunctionRef<bool(const ReverseTraceHop &)> visit,
                                uint8_t unleased_target_visits = 0,
                                const NodeMask *exact_arrivals = nullptr)
{
    using namespace fpga;
    const auto enter = [&](const TypedGroundingPath &path)
    {
        if (options.stopped())
            return SearchStep::done;
        const auto &node = path.node;
        if (node.type == CB_NODE_DST)
        {
            const auto *first = path.parent;
            const bool compact = node.tile == &tile && path.size <= 4 && first &&
                (!first->parent || (first->node.type == CB_NODE_JOINT &&
                    (!first->parent->parent || first->parent->node.type == CB_NODE_JOINT)));
            if (exact_arrivals ? !exact_arrivals->testBit(node.node) : compact)
                return SearchStep::stop;
            Wire endpoint;
            endpoint.type = Wire::WIRE_TILE_PIN;
            endpoint.from = endpoint.to = tile.coord;
            endpoint.local = pin;
            endpoint.pos = ROUTE_POS_TRANSIT;
            endpoint.setPinDirection(TILE_PIN_INPUT);
            const ReverseTraceHop arrival{node.tile, node.node, dstName(*node.tile, node.node),
                nullptr, {}, std::span<const Wire>{&endpoint, 1}, 0, &path};
            return visitWithGroundingLeases(*first, [&] { return visit(arrival); })
                       ? SearchStep::done : SearchStep::stop;
        }

        if (path.parent)
        {
            if (!options.expand())
                return SearchStep::done;
            ++backward_pop_count;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
        }

        return SearchStep::expand;
    };
    const auto available = [&](const TypedGroundingPath &path, const BackwardTerminalNode &node)
    {
        auto &owner = *node.tile;
        if (!options.respectsForwardBounds(owner.coord, path.node.tile->coord, tile.coord))
            return false;
        options.inspect(owner.coord);
        if (node.type == CB_NODE_DST)
            return true;
        if (RouteEndpoints::terminalMask(owner, node.type).testBit(node.node))
            return false;
        if (node.type == CB_NODE_LOCAL)
            return !owner.isPinNodeLeased(node.node) && !inputLocalReserved(owner, node.node);
        if (node.type == CB_NODE_JOINT)
            return !(node.tile == &tile ? options.reserved_terminal_joints
                                       : packedInputJointReservations(owner)).testBit(node.node);
        return node.type == CB_NODE_SRC;
    };
    const auto stopped = [&] { return options.stopped(); };
    const TypedGroundingSearch search{
        .target = tile.coord,
        .radius = exact_arrivals ? 0 : options.radius,
        .incoming = options.prebuilt_backward_index,
        .enter = enter,
        .available = available,
        .exhausted = [](const TypedGroundingPath &) {},
        .count_root = false,
        .stopped = stopped,
        .root_reserved_joints = &options.reserved_terminal_joints,
        .unleased_target_visits = unleased_target_visits,
        .check_joint_deadends = exact_arrivals == nullptr,
        .interrupted = options.departure_check ? &options.departure_check->interrupted : nullptr};
    const TypedGroundingPath root{{&tile, CB_NODE_LOCAL, pin}, nullptr};
    return fastSearch(search, root);
}
// Walk live typed arcs to a Grounding entry or an exact mapped landing in the sink Crossbar.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().

ReverseJoinResult reverseFastSearchToAnchor(fpga::Tile &anchor_tile, int anchor_node,
                                const std::string &anchor_wire,
                                fpga::Tile &target_tile, NodeMask pin_nodes,
                                const ReverseJoinOptions &options)
{
    ReverseJoinResult result;
    if (!anchor_tile.cb_type || !target_tile.cb_type || anchor_node < 0 ||
        pin_nodes == NodeMask{})
        return result;

    options.inspect(anchor_tile.coord);
    options.inspect(target_tile.coord);
    const bool can_depart_by_src = options.source_local || options.allow_takeoff_preemption ||
                                   hasFreeDstDepartureSrc(anchor_tile, anchor_node);
    const bool can_ground_through_locals = &anchor_tile == &target_tile ||
                                          !anchor_tile.cb_type->local_by_local.values.empty();
    const bool shared_anchor = RouteTileVisit::visits(anchor_tile) != 0;
    const RouteTileVisit target_visit{
        shared_anchor && &anchor_tile == &target_tile ? nullptr : &target_tile};
    if (!target_visit.accepted)
    {
        ++result.tile_visit_reject_count;
        return result;
    }

    ActiveReversePath active_path;
    auto &index = *options.prebuilt_backward_index;
    const auto anchor_type = options.source_local ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST;
    constexpr int switch_distance = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
    const bool anchor_in_sink_window = withinSearchWindow(anchor_tile.coord, target_tile.coord, switch_distance);
    const auto sources_for = [&](const fpga::Tile &tile, int dst)
    {
        const auto sources = resolveBackwardSources(
            index, {tile.coord.x, tile.coord.y, dst}, true);
        result.backward_mapping_scan_count = index.mapping_scan_count;
        result.backward_mapping_reaches_count = index.mapping_reaches_count;
        return sources;
    };
    // Resolve physical predecessors and report shared index work for this DST.
    // Called by the compact, typed and recursive Grounding probes.

    const auto remember = [&](const ReverseTraceHop &node, const char *reason)
    {
        if (!options.trace_backward_attempts)
            return;
        const auto *root = &node;
        const auto seed = [&](const auto &self, const ReverseTraceHop &hop) -> int
        {
            return hop.toward_terminal ? self(self, *hop.toward_terminal) : hop.dst;
        };

        result.backward_attempts.push_back({seed(seed, *root), reason, node.suffix()});
    };

    const auto same_boundary = [](const BlockedTakeoff &a,
                                  const BlockedTakeoff &b)
    {
        return a.tile == b.tile && a.dst == b.dst && a.src == b.src &&
               a.joint == b.joint && a.joint2 == b.joint2 &&
               a.landing_tile == b.landing_tile && a.landing_dst == b.landing_dst;
    };

    const auto report_blocker = [&](BlockedTakeoff proof)
    {
        const auto recent = recentSearchEntries(result.blocked_bridges);
        const auto old = std::find_if(recent.begin(), recent.end(),
                                      [&](const auto &candidate)
                                      { return same_boundary(proof, candidate); });
        if (old == recent.end())
            result.blocked_bridges.push_back(std::move(proof));
    };

    const auto finish = [&](const ReverseTraceHop &node, bool blocked_terminal,
                            const BlockedTakeoff *blocker = nullptr)
    {
        auto path = node.suffix();
        if (!combinatorialRouteVisitsValid(path))
            return false;
        remember(node, "meet");
        if (blocker)
        {
            BlockedTakeoff proof = *blocker;
            proof.joins_frontiers = true;
            proof.backward_suffix = std::move(path);
            report_blocker(std::move(proof));
            return false;
        }

        if (blocked_terminal)
        {
            const auto &terminal = path[path.size() - 2];
            result.blocked_terminal_reachable = true;
            result.blocked_dst = terminal.local;
            result.blocked_joint = terminal.joint;
            result.blocked_joint2 = terminal.joint2;
            result.blocked_pin = path.back().local;
            result.blocked_terminal_fragments = std::move(path);
            return true;
        }

        result.fragments = std::move(path);
        result.success = true;
        return true;
    };

    const auto admit_from = [&](const ReverseTraceHop &node,
                                const BackwardSource &source)
    {
        if (!source.tile || !source.tile->cb_type)
            return false;
        if (!options.respectsForwardBounds(source.tile->coord, node.tile->coord, target_tile.coord))
            return false;
        const auto overshoots_axis = [](int from, int to, int anchor)
        {
            constexpr int allowance = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
            if (to - anchor > allowance)
                return from <= anchor || to > from;
            if (anchor - to > allowance)
                return from >= anchor || to < from;
            return false;
        };
        // Check crossings and continued outward movement on one axis.
        // Called by admit_from() for both coordinates of the reverse JUMP.
        const auto from = node.tile->coord;
        const auto to = source.tile->coord;
        const auto anchor = anchor_tile.coord;
        const bool within_anchor = !overshoots_axis(from.x, to.x, anchor.x) &&
                                   !overshoots_axis(from.y, to.y, anchor.y);
        if (!within_anchor && !(anchor_in_sink_window &&
            withinSearchWindow(from, target_tile.coord, switch_distance) &&
            withinSearchWindow(to, target_tile.coord, switch_distance)))
            return false;
        options.inspect(to);
        return true;
    };
    // Keep reverse Grounding JUMPs inside the sink window or within the anchor's overshoot allowance.
    // Called by try_anchor() and the recursive Grounding walk.

    const auto try_anchor = [&](const ReverseTraceHop &node,
                                std::span<const BackwardSource> sources,
                                bool blocked_terminal, bool busy_landing = false,
                                bool only_free = false)
    {
        const bool may_preempt = !only_free && options.allow_takeoff_preemption && !blocked_terminal;
        const auto &crossbar = *anchor_tile.cb_type;
        const auto &connected_locals = crossbar.dst_local.get(anchor_node).nodes;
        return visitSearchRange(0, sources.size(), [&](size_t index)
        {
            const auto &source = sources[index];
            if (source.tile != &anchor_tile ||
                !admit_from(node, source) || active_path.contains(anchor_tile, fpga::CB_NODE_SRC, source.src))
                return false;
            const RouteTileVisit visit{
                shared_anchor || source.tile == node.tile ? nullptr : source.tile};
            if (!visit.accepted)
            {
                ++result.tile_visit_reject_count;
                return false;
            }

            int joint2 = -1;
            const int joint = selectGroundingJoint(
                anchor_tile, anchor_type, anchor_node, source.src, joint2, may_preempt);
            if (!options.source_local &&
                active_path.contains(anchor_tile, fpga::CB_NODE_DST, anchor_node))
                return false;
            if (joint == -2)
            {
                if (options.source_local || connected_locals == NodeMask{} || busy_landing ||
                    anchor_tile.cb.src_busy.nodes.testBit(source.src))
                    return false;
                const int local = findGroundingLocalRelay(crossbar, source.src,
                    connected_locals & ~blockedTransitLocals(anchor_tile),
                    [&](int relay) { return active_path.contains(anchor_tile, fpga::CB_NODE_LOCAL, relay); });
                if (local < 0)
                    return false;
                const BackwardTerminalNode relay{&anchor_tile, fpga::CB_NODE_LOCAL, local};
                const BackwardTerminalNode departure{&anchor_tile, fpga::CB_NODE_SRC, source.src};
                const std::array internal{
                    typedEndpointEdge({&anchor_tile, anchor_type, anchor_node}, relay),
                    typedEndpointEdge(relay, departure)};
                auto jump = typedEndpointEdge(departure, {node.tile, fpga::CB_NODE_DST, node.dst});
                jump.route_jump = source.route_jump;
                jump.dst_wire_name = node.dst_wire;
                const ReverseTraceHop start{&anchor_tile, anchor_node, anchor_wire,
                    &node, jump, internal, node.depth + 1};
                return finish(start, blocked_terminal);
            }
            const int pos = options.source_local ? ROUTE_POS_SOURCE : ROUTE_POS_TRANSIT;
            const auto edge = reverseTraceEdge(source, node, anchor_node, joint, joint2,
                                          pos, anchor_wire);
            const ReverseTraceHop start{&anchor_tile, anchor_node, anchor_wire,
                                   &node, edge, {}, node.depth + 1};
            if (!busy_landing && canUsePhysicalJump(anchor_tile.cb, anchor_node, source.src,
                                                    joint, joint2, true))
                return finish(start, blocked_terminal);
            if (!may_preempt)
                return false;
            const auto cut = blockedTakeoffFromEdge(edge, anchor_tile.cb, true);
            return finish(start, false, &cut);
        });
    };
    // Attach the exact sink arrival to the anchor and prove any allowed occupied Takeoff.
    // Called by the nearby, typed, and recursive Grounding probes.

    const auto expand = [&](const ReverseTraceHop &node)
    {
        if (!options.expand())
            return false;
        ++result.backward_pop_count;
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        if (node.depth == 0)
        {
            const auto recent = recentSearchEntries(result.backward_frontier);
            if (std::none_of(recent.begin(), recent.end(), [&](const auto &item)
                { return item.coord == node.tile->coord && item.dst == node.dst; }))
                result.backward_frontier.push_back({node.tile->coord, node.dst, node.depth});
        }

        return true;
    };

    size_t hop_limit = 0;
    bool depth_cutoff = false;
    const auto walk = [&](const auto &self, const ReverseTraceHop &node,
                          bool blocked_terminal) -> bool
    {
        if (!expand(node))
            return true;
        if (node.depth == 0 && !options.source_local &&
            node.tile == &anchor_tile && node.dst == anchor_node &&
            finish(node, blocked_terminal))
            return true;
        if (static_cast<size_t>(node.depth) >= hop_limit)
        {
            depth_cutoff = true;
            remember(node, "depth_limit");
            return false;
        }

        const auto sources = sources_for(*node.tile, node.dst);
        if (!sources)
        {
            remember(node, "no_incoming");
            return false;
        }

        const bool marked = node.tile->cb.dst_deadend.nodes.testBit(node.dst);

        if (try_anchor(node, *sources, blocked_terminal))
            return true;

        if (marked)
            return false;
        if (static_cast<size_t>(node.depth + 1) == hop_limit)
        {
            // The exact anchor was tested above. Deepen only if a transit DST can feed an incoming SRC.
            depth_cutoff = depth_cutoff || std::ranges::any_of(*sources, [&](const auto &source)
            {
                if (!admit_from(node, source) || source.tile->cb.src_busy.nodes.testBit(source.src))
                    return false;
                source.tile->cb_type->ensureDerivedMasks();
                auto predecessors = source.tile->cb_type->dsts_reaching_src.get(source.src).nodes;
                if (!options.allow_takeoff_preemption || blocked_terminal)
                    predecessors &= ~source.tile->cb.dst_busy.nodes;
                return predecessors != NodeMask{};
            });
            return false;
        }
        return visitSearchRange(0, sources->size(), [&](size_t source_index)
        {
            const auto &source = (*sources)[source_index];
            if (!admit_from(node, source))
                return false;
            auto &tile = *source.tile;
            if (active_path.contains(tile, fpga::CB_NODE_SRC, source.src))
                return false;
            const RouteTileVisit entrance{node.tile == &tile ? nullptr : &tile};
            if (!entrance.accepted)
            {
                ++result.tile_visit_reject_count;
                return false;
            }

            tile.cb_type->ensureDerivedMasks();
            const auto &dsts = tile.cb_type->dsts_reaching_src.get(source.src).nodes;
            if (dsts == NodeMask{})
                ++result.backward_missing_prev_dst_count;
            const auto visit_dst = [&](int dst)
            {
                if (!options.source_local && &tile == &anchor_tile && dst == anchor_node)
                    return false;
                if (active_path.contains(tile, fpga::CB_NODE_DST, dst))
                {
                    ++result.backward_seen_reject_count;
                    return false;
                }

                int joint2 = -1;
                const int joint = selectGroundingJoint(tile, fpga::CB_NODE_DST, dst,
                    source.src, joint2, options.trace_backward_attempts);
                if (joint == -2)
                {
                    ++result.backward_busy_reject_count;
                    return false;
                }

                // With one JUMP left, only a physical departure from the anchor
                // can join this DST. Keep deeper passes eligible for other paths.
                if (static_cast<size_t>(node.depth + 2) == hop_limit)
                {
                    const auto incoming = sources_for(tile, dst);
                    if (!incoming)
                        return false;
                    if (std::ranges::none_of(*incoming, [&](const auto &candidate)
                        { return candidate.tile == &anchor_tile; }))
                    {
                        depth_cutoff |= !tile.cb.dst_deadend.nodes.testBit(dst);
                        return false;
                    }
                }

                const auto name = dstName(tile, dst);
                const auto edge = reverseTraceEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const ReverseTraceHop next{&tile, dst, name, &node, edge, {}, node.depth + 1};
                const ActiveReversePath::TileScope tile_path{active_path, tile};
                const ActiveReversePath::NodeMark path_src{active_path, tile, fpga::CB_NODE_SRC, source.src};
                const ActiveReversePath::NodeMark path_dst{active_path, tile, fpga::CB_NODE_DST, dst};

                if (!canUsePhysicalJump(tile.cb, dst, source.src, joint, joint2))
                {
                    ++result.backward_busy_reject_count;
                    remember(next, "busy_transit");
                    // Only the first Takeoff landing may use an occupied DST.
                    if (options.allow_takeoff_preemption && !blocked_terminal &&
                        tile.cb.dst_busy.nodes.testBit(dst) &&
                        canUsePhysicalJump(tile.cb, dst, source.src, joint, joint2, true))
                        if (const auto previous = sources_for(*next.tile, next.dst))
                            try_anchor(next, *previous, false, true);
                    return false;
                }

                ++result.backward_push_count;
                return self(self, next, blocked_terminal);
            };
            // Recurse only through a physically usable predecessor of this SRC.
            // Called by the angle cursor and the numeric fallback of the Grounding walk.

            const auto *directions = index.incomingDirections(tile);
            if (!directions)
                return visitSearchNodes(*tile.cb_type, fpga::CB_NODE_DST, dsts, visit_dst);

            BackwardDstCursor order;
            const auto angle = anchor_tile.coord - tile.coord;
            for (int dst; (dst = fastSearch(*tile.cb_type, directions, angle, order, dsts)) >= 0;)
                if (visit_dst(dst))
                    return true;
            return false;
        });
    };
    // Search toward the exact anchor and deepen only while a transit predecessor can extend the trace.
    // Called by terminals(), long_entries() and recursively by the Grounding walk.

    // Try each sink arrival through the same recursive reverse trace.
    // Called by the direction switch at a forward search's approach.
    // Each input can have distinct typed arcs and ownership.
    const auto terminal = [&](const ReverseTraceHop &root, bool occupied)
    {
        const ActiveReversePath::TileScope tile_path{active_path, *root.tile};
        const ActiveReversePath::NodeMark path_dst{
            active_path, *root.tile, fpga::CB_NODE_DST, root.dst};
        return walk(walk, root, occupied);
    };

    const auto compact_entry = [&](int pin, const auto &entry, bool occupied_pass)
    {
        if (!terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2,
                                               options.reserved_terminal_joints))
            return false;
        const bool same_anchor = !options.source_local && &target_tile == &anchor_tile &&
                                 entry.dst == anchor_node;
        const bool busy_dst = target_tile.cb.dst_busy.nodes.testBit(entry.dst) && !same_anchor;
        const bool busy_joint = !terminalEntryAvoidsReservedJoints(
            entry.joint, entry.joint2, target_tile.cb.joint_busy.nodes);
        if ((busy_dst || busy_joint) != occupied_pass)
            return false;
        const auto wires = terminalWires(target_tile, pin, entry);
        const ReverseTraceHop root{&target_tile, entry.dst, wires.front().dst_wire_name,
                                   nullptr, {}, wires};
        if (busy_dst && !busy_joint && options.allow_takeoff_preemption)
            if (const auto incoming = sources_for(target_tile, entry.dst))
                try_anchor(root, *incoming, false, true);
        if (!occupied_pass || !result.blocked_terminal_reachable)
            terminal(root, occupied_pass);
        return result.success || options.stopped();
    };
    // Offer each compact grounding entry to the ordinary reverse trace.
    // Called first for free entries and then to prove occupied candidates.

    const auto visit_compact_entries = [&](bool occupied, const NodeMask *arrivals = nullptr)
    {
        return visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
                return false;
            const auto &entries = localSearchEntries(*target_tile.cb_type, pin);
            return visitSearchRange(0, entries.size(), [&](size_t index)
            {
                const auto &entry = entries[index];
                return options.stopped() ||
                    ((!arrivals || arrivals->testBit(entry.dst)) &&
                     compact_entry(pin, entry, occupied));
            });
        });
    };
    // Enumerate mapped inputs with different compact ingress arcs.
    // Called by the reverse root before typed Grounding and after free search.

    const auto visit_free_entries = [&](const NodeMask *arrivals = nullptr, bool skip_compact = false)
    {
        if (!skip_compact)
            visit_compact_entries(false, arrivals);
        if (options.compact_pass && !arrivals)
            return;
        if (result.success || options.stopped() || !(can_depart_by_src || can_ground_through_locals))
            return;
        visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
                return false;
            const auto visit_ingress = [&](const ReverseTraceHop &root)
            {
                if (root.tile->cb.dst_busy.nodes.testBit(root.dst) &&
                    (options.source_local || root.tile != &anchor_tile || root.dst != anchor_node))
                    return false;
                return terminal(root, false);
            };
            return visitTypedGroundingEntries(target_tile, pin, options, result.backward_pop_count,
                visit_ingress, target_visit.tile ? 1 : 0, arrivals);
        });
    };
    // Search free sink entries, leaving unrestricted typed chains to the deeper Takeoff pass.
    // Called by the short arrival checks and the iterative reverse join.

    constexpr int short_hop_limit = 2;
    const bool bounded_short_proof = options.max_depth <= short_hop_limit;
    const bool complete_index = index.completeTopology() && index.jumpsStayOnRoutingTiles();
    constexpr int screen_diameter = 2 * switch_distance + 1;
    NodeMask last_departure_tiles;
    std::array<std::optional<NodeMask1024>, screen_diameter * screen_diameter> checked_arrivals;
    const auto departure_bit = [&](const fpga::Tile &tile)
    {
        const auto at = tile.coord - anchor_tile.coord;
        return (at.x + switch_distance) * screen_diameter + at.y + switch_distance;
    };
    // Locate a Tile inside the third-JUMP screen's bounded window.
    // Called by mark_last_departures() and mark_short_arrivals().

    const auto mark_last_departures = [&]
    {
        if (!complete_index)
            return;
        const auto *directions = index.incomingDirections(target_tile);
        if (!directions)
            return;
        NodeMask sink_arrivals;
        for (const auto &[direction, dsts] : directions->values)
            sink_arrivals |= dsts.nodes;
        sink_arrivals &= ~target_tile.cb.dst_busy.nodes;
        sink_arrivals.for_each_set_bit([&](int dst)
        {
            const auto incoming = resolveBackwardSources(index, {target_tile.coord.x, target_tile.coord.y, dst}, true);
            for (const auto &source : *incoming)
                if (source.tile && withinSearchWindow(source.tile->coord, anchor_tile.coord, switch_distance) &&
                    !source.tile->cb.src_busy.nodes.testBit(source.src) &&
                    options.respectsForwardBounds(source.tile->coord, target_tile.coord, target_tile.coord))
                    last_departure_tiles.setBit(departure_bit(*source.tile));
            return false;
        });
    };
    // Find Crossbars with a free, resolved final JUMP to the sink.
    // Called before the three-JUMP screen when the incoming index is complete.
    // Each mapped SRC can resolve to several independently leased sink DSTs.

    const auto can_cover_distance = [&](fpga::Coord from, size_t jumps)
    {
        if (!complete_index)
            return true;
        const auto delta = target_tile.coord - from;
        const auto span = index.device->maximum_jump_span;
        return std::abs(delta.x) <= int(jumps) * span.x &&
               std::abs(delta.y) <= int(jumps) * span.y;
    };
    // Apply physical displacement limits only when all JUMPs are indexed.
    // Called by mark_short_arrivals() before descending to an intermediate Tile.

    const auto mark_short_arrivals = [&](const auto &self, fpga::Tile &tile,
                                         fpga::CBNodeNameType kind, int node,
                                         size_t remaining, NodeMask &arrivals) -> void
    {
        if (hop_limit > short_hop_limit)
        {
            if (remaining == 1)
            {
                const int position = departure_bit(tile);
                if (complete_index && !last_departure_tiles.testBit(position))
                    return;
                // A final departure uses the same live arcs regardless of the preceding JUMPs.
                tile.cb_type->ensureDerivedMasks();
                const int bit = tile.cb_type->bankNodeNumber(kind, node);
                if (bit >= 0)
                {
                    auto &checked = checked_arrivals[position];
                    if (!checked)
                        checked.emplace();
                    if (checked->testBit(bit))
                        return;
                    checked->setBit(bit);
                }
            }
            if (!options.expand())
                return;
            ++result.backward_pop_count;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
        }

        const auto &crossbar = *tile.cb_type;
        const auto links = forwardSearchMasks(crossbar, kind, node);
        const bool anchored_dst = &tile == &anchor_tile && kind == fpga::CB_NODE_DST && node == anchor_node;
        const auto available_locals = anchored_dst && links.locals != NodeMask{}
            ? links.locals & ~blockedTransitLocals(tile) : NodeMask{};
        const auto visit_departure = [&](int src)
        {
            fpga::Device::JumpTargetCursor cursor;
            fpga::TileJumpTarget landing;
            while (fpga::Device::current().nextJumpTarget(tile, src, cursor, landing))
            {
                if (!options.respectsForwardBounds(tile.coord, landing.tile->coord, target_tile.coord))
                    continue;
                options.inspect(landing.tile->coord);
                if (landing.tile->cb.dst_busy.nodes.testBit(landing.dst_node))
                    continue;
                if (landing.tile == &target_tile)
                    arrivals.setBit(landing.dst_node);
                else if (remaining > 1 && can_cover_distance(landing.tile->coord, remaining - 1) &&
                         (withinSearchWindow(landing.tile->coord,
                             anchor_tile.coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE) ||
                         (bounded_short_proof && withinSearchWindow(landing.tile->coord,
                             target_tile.coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))))
                    self(self, *landing.tile, fpga::CB_NODE_DST, landing.dst_node,
                         remaining - 1, arrivals);
            }
        };
        // Collect mapped sink arrivals or follow a free JUMP to the next short-search depth.
        // Called by mark_short_arrivals() for each eligible departure SRC.
        // Resolve each physical mapping because different arrivals have separate live leases.
        if (remaining == 1)
        {
            const bool has_free_joint = (links.joints & ~tile.cb.joint_busy.nodes) != NodeMask{};
            const auto can_reach_source = [&](int src)
            {
                int second_joint = -1;
                return links.sources.testBit(src) ||
                    (has_free_joint && selectGroundingJoint(tile, kind, node, src,
                                                          second_joint, false) != -2) ||
                    findGroundingLocalRelay(crossbar, src, available_locals,
                                            [](int) { return false; }) >= 0;
            };
            // Check a direct or compact typed path from the current node to a candidate SRC.
            // Called by the loaded and explicit-topology last-JUMP checks in mark_short_arrivals().
            if (complete_index)
            {
                if (!options.respectsForwardBounds(tile.coord, target_tile.coord, target_tile.coord))
                    return;
                const auto offset = tile.coord - target_tile.coord;
                const auto direction = fpga::CBType::hopDirectionIndex(offset);
                const auto &target_crossbar = *target_tile.cb_type;
                const auto &direction_arrivals = target_crossbar.incoming_dsts_by_direction.get(direction).nodes;
                if (direction_arrivals != NodeMask{})
                    options.inspect(target_tile.coord);
                const auto available = direction_arrivals & ~(target_tile.cb.dst_busy.nodes | arrivals);
                available.for_each_set_bit([&](int dst)
                {
                    if (options.stopped())
                        return true;
                    for (const auto &jump : target_crossbar.src_by_dst.get(dst))
                    {
                        if (jump.delta != offset)
                            continue;
                        if (!tile.cb.src_busy.nodes.testBit(jump.node) && can_reach_source(jump.node))
                        {
                            arrivals.setBit(dst);
                            break;
                        }
                    }
                    return false;
                });
                return;
            }
            const auto owning_crossbar = [](const fpga::Tile &tile)
            {
                return tile.cb_coord.x >= 0 && tile.cb_coord.y >= 0 ? tile.cb_coord : tile.coord;
            };
            // Use the same owning Crossbar coordinate as physical JUMP resolution.
            // Called by mark_short_arrivals() for both ends of a Crossbar-relative mapping.
            const auto tile_offset = target_tile.coord - tile.coord;
            const auto crossbar_offset = owning_crossbar(target_tile) - owning_crossbar(tile);
            for (const auto &[src, mappings] : crossbar.dst_by_src.values)
            {
                if (options.stopped())
                    return;
                if (tile.cb.src_busy.nodes.testBit(src) ||
                    std::ranges::none_of(mappings, [&](const auto &mapping)
                    {
                        return mapping.delta ==
                            (mapping.target_tile_coord ? tile_offset : crossbar_offset);
                    }))
                    continue;
                if (can_reach_source(src))
                    visit_departure(src);
            }
            return;
        }
        const auto sources = shortGroundingSources(tile, links, available_locals);
        sources.for_each_set_bit([&](int src)
        {
            if (options.stopped())
                return true;
            if (!crossbar.dst_by_src.get(src).empty())
                visit_departure(src);
            return false;
        });
    };
    // Collect sink DSTs reachable from the anchor within the remaining short JUMPs.
    // Called before broad reverse Grounding and recursively for short continuations.
    // A single SRC can resolve to several physical landings with distinct leases.

    if (bounded_short_proof || anchor_in_sink_window)
    {
        NodeMask short_arrivals;
        if (!options.source_local && &anchor_tile == &target_tile)
            short_arrivals.setBit(anchor_node);
        // Screen one additional relay before opening an unrestricted STEP pass.
        const size_t arrival_limit = short_hop_limit + (anchor_in_sink_window && !options.compact_pass);
        const size_t short_limit = std::min<size_t>(arrival_limit, options.max_depth);
        for (hop_limit = 0; hop_limit <= short_limit && !result.success && !options.stopped(); ++hop_limit)
        {
            if (hop_limit > short_hop_limit)
                mark_last_departures();
            if (hop_limit > 0)
                mark_short_arrivals(mark_short_arrivals, anchor_tile, anchor_type,
                                    anchor_node, hop_limit, short_arrivals);
            if (short_arrivals != NodeMask{})
                visit_free_entries(&short_arrivals);
        }
    }

    const auto search_depth = [&](size_t limit, bool &cutoff)
    {
        hop_limit = limit;
        // The short screen already covers compact paths within its depth.
        const bool skip_compact = anchor_in_sink_window && limit <= short_hop_limit;
        depth_cutoff = skip_compact;
        visit_free_entries(nullptr, skip_compact);
        cutoff = depth_cutoff;
        return result.success;
    };
    // Check the compact and typed entries once at the current STEP limit.
    // Called by iterativeFastSearch() after checking the anchor's short arrivals.
    if (!result.success && !options.stopped())
        iterativeFastSearch(target_tile.coord, anchor_tile.coord, options.max_depth,
                            search_depth, [&] { return options.stopped(); });
    if (!result.success && !options.stopped() && !options.compact_pass)
    {
        hop_limit = std::max(hop_limit, std::min<size_t>(options.max_depth,
                              fastSearchStep(target_tile.coord, anchor_tile.coord)));
        visit_compact_entries(true);
    }
    if (!result.success && options.stopped())
    {
        // A budget stop can leave a free sink entry untried.
        result.blocked_bridges.clear();
        result.blocked_terminal_reachable = false;
        result.blocked_terminal_fragments.clear();
    }

    return result;
}
// Prove Grounding to a forward anchor through compact and typed entries under stepped depth limits.
// Called by fastSearchToGroundingAnchor().

// A single forward search joins one mapped driver Tile to an existing suffix.
struct ForwardJoinSearch
{
    using Path = EndpointPathLink<fpga::Wire>;
    fpga::Tile &driver;
    fpga::Tile &anchor;
    int anchor_dst;
    size_t &expansions_left;
    const BackwardTakeoffCancel *cancel;
    std::vector<fpga::Wire> &prefix;
    const TakeoffPathAccept &accept_prefix;
    const TakeoffPathAccept &finish_prefix;
    bool shared_anchor;
    RouteSearchBudget *net_budget;
    size_t max_hops;
    bool &depth_cutoff;
    absl::FunctionRef<bool(fpga::Tile &, int)> may_reach_anchor;
    mutable RouteSearchBudget::ProbeTimer probe_timer{};

    bool stopped(const TracePathLeases *leases = nullptr) const
    {
        return (leases && !leases->available) || expansions_left == 0 || InputRepairBudget::stopped() ||
               probe_timer.expired(net_budget) || (cancel && *cancel && (*cancel)());
    }
    // Sample the deadline between expansions while checking leases and cancellation on every probe.
    // Called by blockedStart(), next(), visitBlockedJumps(), visitJumps() and fastSearchToTakeoffAnchor().

    // Match the exact traced DST, including its Tile and node namespace.
    // Called by ForwardJoinSearch::next(), ForwardJoinSearch::visitBlockedJumps() and ForwardJoinSearch::visitJumps().
    bool isAnchor(const fpga::Tile &tile, fpga::CBNodeNameType type, int node) const
    {
        return &tile == &anchor && type == fpga::CB_NODE_DST && node == anchor_dst;
    }

    bool acceptPath(size_t before, const TracePathLeases *leases)
    {
        auto path = std::span(prefix).subspan(before);
        if (!accept_prefix || accept_prefix(path))
        {
            if (!finish_prefix)
                return true;
            const auto finish = [&]
            {
                const RouteSearchBudget::Pause pause{net_budget};
                return !RouteSearchBudget::expired(net_budget) && finish_prefix(path);
            };
            // Finish the joined prefix against live occupancy before returning to Forward.
            // Called by TracePathLeases after releasing the route's temporary bits.
            if (leases->withLiveLeases(finish))
                return true;
        }
        prefix.resize(before);
        return false;
    }
    // Keep a completed Takeoff prefix only when its caller accepts the route.
    // Called by next() and visitBlockedJumps() when they reach the exact DST.

    bool land(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
              const fpga::Tile &previous, size_t hops, const Path &path,
              bool occupied_takeoff_landing = false, const TracePathLeases *leases = nullptr)
    {
        if (jumpOvershootsTarget(driver.coord, tile.coord, anchor.coord))
            return false;
        auto *entered = &tile == &previous ||
            (shared_anchor && isAnchor(tile, type, node)) ? nullptr : &tile;
        std::optional<RouteTileVisit> entrance(std::in_place, entered);
        if (!entrance->accepted)
            return false;
        if (hops > max_hops)
        {
            depth_cutoff = true;
            return false;
        }
        const auto leave = [&] { entrance.reset(); };
        const auto reenter = [&] { entrance.emplace(entered); return entrance->accepted; };
        const TracePathLeases visit{leases, leave, reenter};
        return next(tile, type, node, hops, &path, occupied_takeoff_landing, leases ? &visit : nullptr);
    }
    // Record eligible arrivals beyond this depth for the next STEP pass.
    // Called by ForwardJoinSearch::next(), visitBlockedJumps() and visitJumps().

    bool visitJumps(const BackwardTerminalNode &source, size_t hops, const Path *path, bool marked,
                    const TracePathLeases *leases, fpga::Device::JumpTargetCursor cursor = {})
    {
        fpga::TileJumpTarget landing;
        if (stopped(leases) || !fpga::Device::current().nextJumpTarget(
                             *source.tile, source.node, cursor, landing))
            return false;
        if (landing.tile && landing.dst_node >= 0 &&
            !jumpOvershootsTarget(source.tile->coord, landing.tile->coord, anchor.coord) &&
            (!marked || isAnchor(*landing.tile, fpga::CB_NODE_DST, landing.dst_node)))
        {
            auto edge = typedEndpointEdge(source, {landing.tile, fpga::CB_NODE_DST, landing.dst_node});
            edge.route_jump = landing.jump_node;
            edge.dst_wire_name = landing.dst_wire;
            const Path jump{std::move(edge), path};
            if (land(*landing.tile, fpga::CB_NODE_DST, landing.dst_node, *source.tile, hops + 1, jump, false, leases))
                return true;
        }

        return visitJumps(source, hops, path, marked, leases, cursor);
    }
    // Try each resolved JUMP within the overshoot and hop allowances.
    // Called by ForwardJoinSearch::next() and recursively for the next landing.

    bool next(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
              size_t hops, const Path *path,
              bool occupied_takeoff_landing = false, const TracePathLeases *leases = nullptr)
    {
        if (!RouteSearchBudget::enterSearch(net_budget) || stopped(leases) || !tile.cb_type || node < 0 || node >= CB_MAX_NODES)
            return false;
        if (isAnchor(tile, type, node))
        {
            const size_t before = prefix.size();
            path->appendInOrder(prefix);
            return acceptPath(before, leases);
        }

        auto &occupied = RouteEndpoints::terminalMask(tile, type);
        if ((type == fpga::CB_NODE_LOCAL && tile.isPinNodeLeased(node)) ||
            (path && ((occupied.testBit(node) && !occupied_takeoff_landing) ||
                     (type == fpga::CB_NODE_LOCAL &&
                      inputLocalReserved(tile, node)) ||
                     (type == fpga::CB_NODE_JOINT &&
                      fpga::packedInputJointReservations(tile).testBit(node)))))
            return false;
        if (!InputRepairBudget::expand())
            return false;

        --expansions_left;
        countRouteSearchExpansion(RouteSearchEngine::forward_join);
        EndpointNodeLease lease{occupied, node};
        const auto release = [&] { lease.release(); };
        const auto reacquire = [&]
        {
            if (!lease.available())
                return false;
            lease.restore();
            return true;
        };
        const TracePathLeases current_node{leases, release, reacquire};
        if (leases)
            leases = &current_node;
        const BackwardTerminalNode from{&tile, type, node};
        const auto edge_to = [&](fpga::Tile &target, fpga::CBNodeNameType to, int id)
        {
            auto edge = typedEndpointEdge(from, {&target, to, id});
            if (!path)
            {
                edge.local = node;
                edge.pos = ROUTE_POS_SOURCE;
            }

            return edge;
        };

        if (type == fpga::CB_NODE_SRC)
        {
            const bool marked = tile.cb.src_deadend.nodes.testBit(node);
            if (visitJumps(from, hops, path, marked, leases))
                return true;
            if (marked)
                return false;
        }

        const auto follow = [&](fpga::CBNodeNameType to, int id)
        {
            const Path edge{edge_to(tile, to, id), path};
            return next(tile, to, id, hops, &edge, false, leases);
        };
        const auto &crossbar = *tile.cb_type;
        const auto masks = forwardSearchMasks(crossbar, type, node);
        const NodeMask sources = masks.sources & ~tile.cb.src_busy.nodes;
        FastSearchCursor cursor;
        while (!stopped(leases))
        {
            const int src = fastSearch(crossbar, anchor.coord - tile.coord, cursor, sources);
            if (src < 0)
                break;
            if (follow(fpga::CB_NODE_SRC, src))
                return true;
        }

        const auto &joints = type == fpga::CB_NODE_SRC ? crossbar.src_joint.get(node).nodes : masks.joints;
        bool joined = false;
        const auto visit = [&](fpga::CBNodeNameType kind, const NodeMask &nodes)
        {
            return visitSearchNodes(crossbar, kind, nodes, [&](int id)
            {
                if (stopped(leases))
                    return true;
                joined = follow(kind, id);
                return joined;
            });
        };
        if (visit(fpga::CB_NODE_JOINT, joints) || visit(fpga::CB_NODE_LOCAL, masks.locals))
            return joined;

        return type == fpga::CB_NODE_LOCAL && !stopped(leases) &&
               fpga::Device::current().visitLocalTargets(tile, node, [&](const fpga::TileLocalTarget &target)
               {
                   if (!target.tile || stopped(leases))
                       return false;
                   const Path edge{edge_to(*target.tile, target.node_type, target.node), path};
                   return land(*target.tile, target.node_type, target.node, tile,
                               hops + (target.tile != &tile), edge, false, leases);
               });
    }
    // Follow typed arcs and physical JUMPs to the exact anchor after the occupied entry.
    // Called by ForwardJoinSearch::land() and recursively along typed Crossbar arcs.

    // Check an occupied Takeoff's first arrival before tracing its suffix to the anchor.
    // Called by ForwardJoinSearch::blockedStart() and ForwardJoinSearch::visitBlockedJumps().
    bool visitBlockedJumps(int local, int src, LocalPath joints,
                           const FixedTakeoffPreemptionProbe &eligible, const TracePathLeases *leases,
                           fpga::Device::JumpTargetCursor cursor = {})
    {
        fpga::TileJumpTarget landing;
        if (stopped(leases) || !fpga::Device::current().nextJumpTarget(
                             driver, src, cursor, landing))
            return false;

        if (landing.tile && landing.dst_node >= 0 &&
            !jumpOvershootsTarget(driver.coord, landing.tile->coord, anchor.coord))
        {
            auto &target = *landing.tile;
            const bool traced_landing = isAnchor(target, fpga::CB_NODE_DST, landing.dst_node);
            const bool busy_landing = !traced_landing &&
                                      target.cb.dst_busy.nodes.testBit(landing.dst_node);
            auto &sources = driver.cb.src_busy.nodes;
            auto &busy_joints = driver.cb.joint_busy.nodes;
            if ((traced_landing || !driver.cb.src_deadend.nodes.testBit(src)) &&
                (busy_landing || sources.testBit(src) || busy_joints.testBit(joints.joint) ||
                 busy_joints.testBit(joints.joint2)) &&
                (traced_landing || may_reach_anchor(target, landing.dst_node)))
            {
                if (!InputRepairBudget::expand())
                    return false;
                --expansions_left;
                countRouteSearchExpansion(RouteSearchEngine::forward_join);
                fpga::Wire takeoff;
                takeoff.from = driver.coord;
                takeoff.to = target.coord;
                takeoff.local = local;
                takeoff.jump = src;
                takeoff.route_jump = landing.jump_node;
                takeoff.dst = landing.dst_node;
                takeoff.joint = joints.joint;
                takeoff.joint2 = joints.joint2;
                takeoff.pos = ROUTE_POS_SOURCE;
                if (const auto *name = driver.cb_type->nodeName(fpga::CB_NODE_LOCAL, local))
                    takeoff.from_wire_name = *name;
                takeoff.src_wire_name = srcWireName(driver, fpga::CB_NODE_LOCAL, local,
                                                    src, joints.joint, {});
                takeoff.dst_wire_name = landing.dst_wire;
                if (eligible(takeoff, traced_landing))
                {
                    if (traced_landing)
                    {
                        const size_t before = prefix.size();
                        prefix.push_back(std::move(takeoff));
                        if (acceptPath(before, leases))
                            return true;
                    }
                    else
                    {
                        std::array first_hop{
                            EndpointNodeLease{driver.cb.local_busy.nodes, local},
                            EndpointNodeLease{sources, src},
                            EndpointNodeLease{busy_joints, joints.joint2},
                            EndpointNodeLease{busy_joints, joints.joint}};
                        const auto release = [&]
                        {
                            for (auto &bit : first_hop)
                                bit.release();
                        };
                        // Suspend the occupied Takeoff's temporary bits and preserve its incumbent owners.
                        // Called by TracePathLeases before attempting to commit the joined route.
                        const auto reacquire = [&]
                        {
                            if (!std::ranges::all_of(first_hop, &EndpointNodeLease::available))
                                return false;
                            for (auto &bit : first_hop)
                                bit.restore();
                            return true;
                        };
                        // Recover the first hop only if every bit still has its prior occupancy.
                        // Called by TracePathLeases after rejection. Each bit may belong to a different mask.
                        const TracePathLeases hop{leases, release, reacquire};
                        const Path first{std::move(takeoff), nullptr};
                        if (land(target, fpga::CB_NODE_DST, landing.dst_node, driver, 1, first,
                                 busy_landing, leases ? &hop : nullptr))
                            return true;
                    }
                }

            }

        }

        return visitBlockedJumps(local, src, joints, eligible, leases, cursor);
    }
    // Prove an occupied Takeoff to the anchor within the resolved overshoot allowance.
    // Called by ForwardJoinSearch::blockedStart() and recursively for each candidate landing.

    // Enumerate the mapped LOCAL's exact short Takeoff paths for the occupied pass.
    // Called by fastSearchToTakeoffAnchor().
    bool blockedStart(int local, const FixedTakeoffPreemptionProbe &eligible, const TracePathLeases *leases)
    {
        if (driver.isPinNodeLeased(local))
            return false;
        const auto *sources = localSearchOutputs(*driver.cb_type, local);
        if (!sources)
            return false;
        const NodeMask reserved = fpga::packedInputJointReservations(driver);
        bool joined = false;
        visitSearchRange(0, sources->size(), [&](size_t i)
        {
            const int src = (*sources)[i];
            return stopped(leases) || localSearch(*driver.cb_type, LocalSearchDirection::output,
                local, src, reserved, [&](LocalPath joints)
                {
                    if (stopped(leases))
                        return true;
                    joined = visitBlockedJumps(local, src, joints, eligible, leases);
                    return joined;
                });
        });
        return joined;
    }

};

} // namespace

// Borrow incoming JUMPs in their indexed physical order.
// Called by TraceRouteBackward::incomingCursor(), canPlaceAtReverseLanding() and recordBackwardDstBlock().
std::span<const BackwardResolveSource> indexedBackwardSources(
    const BackwardResolveIndex &index, const BackwardResolveKey &key)
{
    const auto &incoming = index.sources;
    const auto found = incoming.find(key);
    return found == incoming.end() ? std::span<const BackwardResolveSource>{}
                                   : std::span<const BackwardResolveSource>(found->second);
}

// Visit each reachable typed node once inside the current Moving Crossbar.
// Called by traceMovingConnection(), RouteDesign::sinkMoving() and RouteDesign::routeOutTry().
bool RouteEndpoints::visitLocalEndpoint(
    fpga::Tile &tile, int local, LocalSearchDirection direction,
    absl::FunctionRef<bool(const BackwardTerminalNode &)> available,
    absl::FunctionRef<SearchStep(const TypedGroundingPath &)> visit)
{
    using namespace fpga;
    const bool output = direction == LocalSearchDirection::output;
    std::array<NodeMask, CB_NODE_DST + 1> checked;
    const auto enter = [&](const TypedGroundingPath &path)
    {
        if (InputRepairBudget::stopped())
            return SearchStep::done;
        countRouteSearchExpansion(output ? RouteSearchEngine::forward_join
                                         : RouteSearchEngine::backward_join);
        if (path.node.type == (output ? CB_NODE_SRC : CB_NODE_DST))
            return visit(path);
        return SearchStep::expand;
    };
    const auto follow = [&](const TypedGroundingPath &, const BackwardTerminalNode &node)
    {
        // Endpoint acceptance and availability depend only on the typed node
        // and the lease state, which stays fixed throughout this probe.
        auto &nodes = checked[node.type];
        if (nodes.testBit(node.node))
            return false;
        nodes.setBit(node.node);
        return available(node);
    };
    const TypedGroundingSearch search{tile.coord, 0, nullptr, enter, follow,
        [](const TypedGroundingPath &) {}, false, output};
    return fastSearch(search, {{&tile, CB_NODE_LOCAL, local}, nullptr});
}

// Preserve the compact wire representation for paths through zero to two JOINTs.
// Called by RouteDesign::sinkMoving() and RouteDesign::routeOutTry().
std::optional<LocalPath> RouteEndpoints::compactEndpointPath(const TypedGroundingPath &path)
{
    using namespace fpga;
    if (path.size == 2)
        return LocalPath{};
    if (path.size > 4 || path.size < 3 || path.parent->node.type != CB_NODE_JOINT)
        return std::nullopt;
    const int adjacent = path.parent->node.node;
    if (path.size == 3)
        return LocalPath{adjacent};
    if (path.parent->parent->node.type != CB_NODE_JOINT)
        return std::nullopt;
    const int other = path.parent->parent->node.node;
    return path.node.type == CB_NODE_DST ? LocalPath{other, adjacent} : LocalPath{adjacent, other};
}

// Emit the exact internal arcs in physical route order.
// Called by traceMovingConnection(), RouteDesign::sinkMoving(), RouteDesign::routeOutTry() and appendLocalEndpointEdges().
void RouteEndpoints::appendLocalEndpointEdges(const TypedGroundingPath &path,
                                        LocalSearchDirection direction,
                                        std::vector<fpga::Wire> &edges)
{
    if (!path.parent)
        return;
    if (direction == LocalSearchDirection::output)
    {
        appendLocalEndpointEdges(*path.parent, direction, edges);
        edges.push_back(typedEndpointEdge(path.parent->node, path.node));
    }

    else
    {
        edges.push_back(typedEndpointEdge(path.node, path.parent->node));
        appendLocalEndpointEdges(*path.parent, direction, edges);
    }

}

// A reverse landing can host the driver if any linked Tile admits placement.
// Called by TraceRouteBackward::next().
bool RouteEndpoints::canPlaceAtReverseLanding(fpga::Tile &tile, int dst,
                                       const BackwardResolveIndex &index) const
{
    const auto incoming = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, dst}, true);
    return std::ranges::any_of(*incoming, [&](const auto &source)
    {
        return source.tile && canPlaceIn(*source.tile);
    });
}

// Record an occupied source only after Moving admitted its placement Tile.
// Called by TraceRouteBackward::next().
void RouteEndpoints::recordBackwardSourceBlock(BackwardTakeoffRoute &result,
                                        fpga::Tile &tile, int src) const
{
    retainBackwardBlocked(result, {{tile.coord, fpga::CB_NODE_SRC, src}});
}

// Report the first blocked reverse DST with an upstream Tile that can host the driver.
// Called by TraceRouteBackward::next().
// Each incoming SRC can lead to a distinct candidate placement Tile.
void RouteEndpoints::recordBackwardDstBlock(BackwardTakeoffRoute &result,
                                     fpga::Tile &tile, int dst,
                                     BackwardResolveIndex &index) const
{
    if (!result.blocked_reverse_cut.empty())
        return;
    const auto incoming = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, dst}, true);
    const auto sources = *incoming;
    const auto source = std::ranges::find_if(sources, [&](const auto &candidate)
    {
        return candidate.tile && canPlaceIn(*candidate.tile);
    });
    if (source == sources.end())
        return;

    std::vector<fpga::RouteCutNode> cuts{{tile.coord, fpga::CB_NODE_DST, dst}};
    if (driverState(*source->tile).src_busy.nodes.testBit(source->src))
        cuts.insert(cuts.begin(),
                    {source->tile->coord, fpga::CB_NODE_SRC, source->src});
    retainBackwardBlocked(result, cuts);
}

// Prepare immutable connectivity views before entering recursive tracing.
// Called by TraceRouteBackward::isDeadend(), TraceRouteBackward::run() and moveTrunkSink().
// Each indexed arrival has its own source Tile and node to register.
void RouteEndpoints::prepareBackwardTrace(BackwardResolveIndex &index)
{
    if (index.device)
        return;
    auto &trace = index.trace;
    if (trace.prepared)
        return;
    const auto &incoming = index.sources;
    trace.dst_directions.clear();
    for (const auto &[key, sources] : incoming)
    {
        const auto *target = fpga::Device::current().getTile(key.x, key.y);
        for (const auto &source : sources)
        {
            if (target && source.tile)
                trace
                    .dst_directions[target][fpga::CBType::hopDirectionIndex(
                        source.tile->coord - target->coord)]
                    .nodes.setBit(key.dst);
            if (source.tile && source.tile->cb_type &&
                !trace.crossbars.contains(source.tile->cb_type))
                trace.crossbars.emplace(
                    source.tile->cb_type,
                    CrossbarTraversal::backwardMasks(*source.tile->cb_type));
        }

    }

    trace.prepared = true;
}

bool RouteEndpoints::canPlaceIn(fpga::Tile &tile, RouteSearchBudget *parent_budget) const
{
    if (!placement_allowed)
        return true;
    const RouteSearchBudget::Pause pause{parent_budget};
    return placement_allowed(tile);
}
// Check packing eligibility outside the calling search timer when a budget is supplied.
// Called by sinkMoving(), next(), tryBlockedTakeoff(), canPlaceAtReverseLanding(),
// canProbeSink(), tryDriver(), recordBackwardDstBlock(), and canGroundMarkedLanding().

bool RouteEndpoints::canProbeSink(fpga::Tile &tile, RouteSearchBudget *parent_budget) const
{
    return sink && (inspect_ineligible_arrivals ||
        canPlaceIn(tile, sink_probe_runs_nested_work ? parent_budget : nullptr));
}
// Decide whether a sink probe may inspect this arrival Tile outside the root's routing timer.
// Called by RouteEndpoints::appendTerminal() and TraceRouteForward::next().

// Check whether the forward trace has a mapped terminal or a physical exit.
// Called by TraceRouteForward::next().
bool RouteEndpoints::canContinueIn(const fpga::Tile &tile) const
{
    return terminal_tiles.empty() || !tile.cb_type ||
           !tile.cb_type->dst_by_src.values.empty() ||
           !tile.cb_type->local_by_local.values.empty() ||
           std::find(terminal_tiles.begin(), terminal_tiles.end(), &tile) !=
               terminal_tiles.end();
}

// A reserved input LOCAL may be visited only when this docking attempt can accept it as its own terminal.
// Called by RouteEndpoints::canEnterReservedLocal(), TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
bool RouteEndpoints::hasLocalTerminal() const
{
    return static_cast<bool>(local_terminal);
}

// Allow a reserved input LOCAL only when RouteEndpoints has a local terminal to test.
// No in-tree callers.
bool RouteEndpoints::canEnterReservedLocal(fpga::Tile &tile, int node) const
{
    return !inputLocalReserved(tile, node) || hasLocalTerminal();
}

// Protect an input LOCAL from use as an intermediate transit node.
// Called by TraceRouteForward::next().
bool RouteEndpoints::blocksReservedTransit(fpga::Tile &tile, int node, bool root) const
{
    return !root && inputLocalReserved(tile, node);
}

// Keep terminal enumeration and its result buffer inside RouteEndpoints.
// Called by TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
// The terminal wires must be appended individually in their existing order.
//
// A marked arrival may finish here but cannot leave this routing CB again.
bool RouteEndpoints::appendTerminal(fpga::Tile &tile, fpga::CBNodeNameType type,
                             int node, bool root_dst, bool terminal_only,
                             std::vector<fpga::Wire> &path,
                             RouteSearchBudget *parent_budget) const
{
    using namespace fpga;
    std::vector<fpga::Wire> terminal;
    if (type == CB_NODE_DST)
    {
        if (!canProbeSink(tile, parent_budget))
            return false;
        const RouteSearchBudget::Pause pause{sink_probe_runs_nested_work ? parent_budget : nullptr};
        if (!sink(tile, node, root_dst, terminal))
            return false;
    }
    else if (type != CB_NODE_LOCAL || !local_terminal ||
             tile.cb.local_busy.nodes.testBit(node) || tile.isPinNodeLeased(node) ||
             !local_terminal(tile, node, terminal))
        return false;
    if (terminal_only)
        for (const auto &wire : terminal)
        {
            if (wire.from == tile.coord && wire.to == tile.coord)
                continue;
            if (wire.type != fpga::Wire::WIRE_TILE_PIN)
                return false;
            const auto *from =
                fpga::Device::current().getTile(wire.from.x, wire.from.y);
            const auto *to =
                fpga::Device::current().getTile(wire.to.x, wire.to.y);
            if (!from || !to ||
                (from != &tile && from->cb_coord != tile.coord) ||
                (to != &tile && to->cb_coord != tile.coord))
                return false;
        }

    const size_t first = path.size();
    path.insert(path.end(), terminal.begin(), terminal.end());
    if (!terminal.empty() && terminal.front().type == fpga::Wire::WIRE_ROUTE_EDGE)
    {
        auto &entry = path[first];
        if (first)
        {
            auto &previous = path[first - 1];
            if (previous.type == fpga::Wire::WIRE_CROSSBAR && previous.jump >= 0 &&
                entry.from_node_type == fpga::CB_NODE_DST && entry.from_node == previous.dst &&
                entry.from == previous.to)
                previous.owns_landing = true;
        }
        else if (type == fpga::CB_NODE_DST && !root_dst &&
                 entry.from_node_type == fpga::CB_NODE_DST && entry.from_node == node &&
                 entry.from == tile.coord)
        {
            // The retained jump's landing was opened by a cut. This first
            // typed arc supplies its lease when the repaired route is claimed.
            entry.owns_from = true;
        }
    }
    return true;
}
// Append a proved terminal after checking eligibility and assign ownership of its arrival.
// Called by TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
// The terminal-only check needs each fragment's coordinates and resource type.

// Preserve a blocked landing for the caller's later targeted cut attempt.
// Called by TraceRouteForward::next().
void RouteEndpoints::recordBlockedArrival(fpga::Tile &tile, int dst) const
{
    if (blocked_arrival)
        blocked_arrival(tile, dst);
}

// Check a candidate source placement while its speculative path is leased.
// Called by RouteEndpoints::tryDriver() and TraceRouteBackward::run().
bool RouteEndpoints::hasDriver() const
{
    return driver_probe && static_cast<bool>(*driver_probe);
}

// Invoke the driver placement callback after the caller checks Tile eligibility.
// Called by TraceRouteBackward::next().
bool RouteEndpoints::tryDriver(fpga::Tile &tile, int src,
                        BackwardTakeoffChoice &choice) const
{
    return hasDriver() && (*driver_probe)(tile, src, choice);
}

// Check the attempt time limit and caller cancellation during forward or backward routing.
// Called by RouteEndpoints::TerminalSearch::enter(), TraceRouteBackward::next(), TraceRouteBackward::tryBlockedTakeoff() and TraceRouteForward::next().
bool RouteEndpoints::searchStopped() const
{
    return search_cancel && *search_cancel && (*search_cancel)();
}

// Look up the saved Crossbar state for this driver placement probe.
// Called by RouteEndpoints::driverState().
const fpga::CBState *RouteEndpoints::driverStateOverride(fpga::Tile &tile) const
{
    if (!driver_state)
        return nullptr;
    const auto found = driver_state->find(&tile);
    return found == driver_state->end() ? nullptr : &found->second;
}

// Read the driver's saved Crossbar state when present, otherwise the live Tile state.
// Called by RouteEndpoints::TerminalSearch::consider(), RouteEndpoints::recordBackwardDstBlock() and RouteEndpoints::visitBackwardTerminals().
const fpga::CBState &RouteEndpoints::driverState(fpga::Tile &tile) const
{
    if (const auto *state = driverStateOverride(tile))
        return *state;
    return tile.cb;
}

// Count physical entrances to each Crossbar on the active path and reject the fourth.
// Called by reverseFastSearchToAnchor(), materializeBlockedTakeoff() and routeBackwardToTakeoff(), with calls in docking_test.cpp.
// Visit counts depend on where one ordered fragment crosses into the next Tile.
bool combinatorialRouteVisitsValid(const std::vector<fpga::Wire> &route,
                                   unsigned max_visits)
{
    if (max_visits == 0)
    {
        return route.empty();
    }

    std::unordered_map<uint64_t, unsigned> visits;
    uint64_t previous = 0;
    bool has_previous = false;
    auto append = [&](const fpga::Coord &coord)
    {
        if (coord.x < 0 || coord.y < 0)
        {
            return true;
        }

        uint64_t key =
            (static_cast<uint64_t>(static_cast<uint32_t>(coord.x)) << 32) |
            static_cast<uint32_t>(coord.y);
        if (has_previous && previous == key)
        {
            return true;
        }

        previous = key;
        has_previous = true;
        return ++visits[key] <= max_visits;
    };

    for (const fpga::Wire &fragment : route)
    {
        if (!append(fragment.from) || !append(fragment.to))
        {
            return false;
        }

    }

    return true;
}

// Join the already-proven free forward and backward paths through one exact bridge after its transit owners have been removed.
// Called by traceFixedConnection(), with calls in 3.3_endpoint_preemption_proof.cpp and docking_test.cpp.
bool materializeBlockedTakeoff(const BlockedTakeoff &bridge,
                              ReverseJoinResult &result)
{
    if (!bridge.valid || !bridge.joins_frontiers ||
        bridge.backward_suffix.empty())
    {
        return false;
    }

    const fpga::Wire &edge = bridge.backward_suffix.front();
    if (edge.type != fpga::Wire::WIRE_CROSSBAR ||
        edge.from.x != bridge.tile.x || edge.from.y != bridge.tile.y ||
        edge.local != bridge.dst || edge.jump != bridge.src ||
        edge.joint != bridge.joint || edge.joint2 != bridge.joint2 ||
        edge.to.x != bridge.landing_tile.x ||
        edge.to.y != bridge.landing_tile.y || edge.dst != bridge.landing_dst)
    {
        return false;
    }

    if (!bridge.forward_prefix.empty())
    {
        const fpga::Wire &prefix_end = bridge.forward_prefix.back();
        if (prefix_end.to.x != bridge.tile.x ||
            prefix_end.to.y != bridge.tile.y || prefix_end.dst != bridge.dst)
        {
            return false;
        }

    }

    result.fragments = bridge.forward_prefix;
    result.fragments.insert(result.fragments.end(),
                            bridge.backward_suffix.begin(),
                            bridge.backward_suffix.end());
    if (!combinatorialRouteVisitsValid(result.fragments))
    {
        result.fragments.clear();
        ++result.tile_visit_reject_count;
        return false;
    }

    result.success = true;
    return true;
}

// Keep reverse arrivals short-first when constructing the numeric index.
// Called by buildBackwardResolveIndex().
//
// Stable insertion also handles cache extensions; traversal needs no sorting.
static void insertBackwardSource(std::vector<BackwardResolveSource> &sources,
                                 const BackwardResolveSource &source,
                                 fpga::Coord target)
{
    auto length_squared = [&](const BackwardResolveSource &candidate)
    {
        const int64_t dx = int64_t(candidate.tile->coord.x) - target.x;
        const int64_t dy = int64_t(candidate.tile->coord.y) - target.y;
        return dx * dx + dy * dy;
    };

    auto position = std::upper_bound(
        sources.begin(), sources.end(), length_squared(source),
        [&](int64_t length, const BackwardResolveSource &candidate)
        { return length < length_squared(candidate); });
    sources.insert(position, source);
}

BackwardResolveIndex buildBackwardResolveIndex(
    fpga::Device &device, fpga::Coord center, int radius,
    const std::function<bool(const fpga::Coord &)> &include_source)
{
    BackwardResolveIndex result;
    result.center = center;
    result.radius = radius;
    for (int y = center.y - radius; y <= center.y + radius; ++y)
    {
        for (int x = center.x - radius; x <= center.x + radius; ++x)
        {
            const fpga::Coord at{x, y};
            if (!withinSearchWindow(at, center, radius) || (include_source && !include_source(at)))
                continue;
            auto *source = device.getTile(x, y);
            if (!source || !source->cb_type)
                continue;
            for (const auto &[local, entries] : source->cb_type->local_by_local.values)
                if (!entries.empty())
                    device.visitLocalTargets(*source, local, [&](const fpga::TileLocalTarget &target)
                    {
                        const auto c = target.tile->coord;
                        result.local_incoming[{c.x, c.y, target.node_type, target.node}].push_back({source, local});
                        return false;
                    });
            if (device.routeTile(*source) != source)
                continue;
            for (const auto &[src, entries] : source->cb_type->dst_by_src.values)
            {
                ++result.mapping_scan_count;
                if (entries.empty()) continue;
                fpga::Device::JumpTargetCursor cursor;
                fpga::TileJumpTarget target;
                while (device.nextJumpTarget(*source, src, cursor, target))
                {
                    const auto c = target.tile->coord;
                    if (!withinSearchWindow(c, center, radius)) continue;
                    auto &arrivals = result.sources[{c.x, c.y, target.dst_node}];
                    if (std::ranges::any_of(arrivals, [&](const auto &edge)
                        { return edge.tile == source && edge.src == src; }))
                        continue;
                    insertBackwardSource(arrivals, {source, int(src), target.jump_node}, c);
                    ++result.mapping_reaches_count;
                }
            }
        }
    }
    result.trace.complete_local_topology = !include_source && withinSearchWindow({0, 0}, center, radius) &&
        withinSearchWindow({device.size_width - 1, device.size_height - 1}, center, radius);
    return result;
}
// Index an explicit numeric fixture's bounded fabric and its typed LOCAL transitions.
// Called by standalone numeric routing fixtures and helpers without loaded fabric data.

// Decode incoming JUMPs for the exact arrival and filter only the current lookup.
// Called by Grounding, Takeoff, Moving, preemption and backward-route diagnostics.
BackwardSources resolveBackwardSources(const BackwardResolveIndex &index,
                                       const BackwardResolveKey &key,
                                       bool include_external_sources)
{
    BackwardSources result;
    const auto in_bounds = [&](const fpga::Tile &source)
    {
        return (include_external_sources && index.allow_external_sources) ||
            withinSearchWindow(source.coord, index.center, index.radius);
    };
    // Apply the search's own window at the source of each JUMP.
    // Called for both loaded and explicitly indexed topology.

    if (index.device)
    {
        const auto *arrival = index.device->getTile(key.x, key.y);
        if (!arrival || !arrival->cb_type)
            return result;
        for (const auto &jump : arrival->cb_type->src_by_dst.get(key.dst))
        {
            const auto at = arrival->coord + jump.delta;
            auto *source = index.device->getTile(at.x, at.y);
            if (source && in_bounds(*source))
                result.decoded.push_back({source, jump.node, jump.node});
        }
        return result;
    }

    const auto indexed = indexedBackwardSources(index, key);
    if (include_external_sources || !index.filter_indexed_sources)
        result.indexed = indexed;
    else
        for (const auto &source : indexed)
            if (source.tile && in_bounds(*source.tile))
                result.decoded.push_back(source);
    return result;
}

ReverseJoinResult fastSearchToGroundingAnchor(fpga::Tile &anchor_tile, int anchor_node,
                            const std::string &anchor_wire, fpga::Tile &target_tile,
                            NodeMask pin_nodes, int max_depth, int radius,
                            bool trace_backward_attempts, NodeMask reserved_terminal_joints,
                            BackwardResolveIndex *backward_index, bool source_local,
                            bool allow_takeoff_preemption, size_t *expansions_left,
                            bool compact_pass, const fpga::Coord *forward_origin,
                            GroundingDepartureCheck *departure_check)
{
    if (max_depth < 0)
        max_depth = 10 * fastSearchStep(anchor_tile.coord, target_tile.coord);
    BackwardResolveIndex standalone_index;
    if (!backward_index)
    {
        auto &device = fpga::Device::current();
        const fpga::Coord center{device.size_width / 2, device.size_height / 2};
        const int whole_grid = std::max(device.size_width, device.size_height);
        if (device.reverse_topology_ready)
        {
            standalone_index.device = &device;
            standalone_index.center = center;
            standalone_index.radius = whole_grid;
        }
        else
            standalone_index = buildBackwardResolveIndex(device, center, whole_grid);
        backward_index = &standalone_index;
    }

    RouteEndpoints::prepareBackwardTrace(*backward_index);
    RouteSearchBudget budget{"fastSearchGrounding"};
    RouteSearchBudget::enterSearch(&budget);
    const ReverseJoinOptions options{max_depth, radius, trace_backward_attempts,
        reserved_terminal_joints, backward_index, source_local, allow_takeoff_preemption,
        expansions_left, &budget, compact_pass, forward_origin, departure_check};
    auto result = reverseFastSearchToAnchor(
        anchor_tile, anchor_node, anchor_wire, target_tile, pin_nodes, options);
    if (departure_check)
        departure_check->interrupted |= options.stopped();
    if (RouteSearchBudget::expired(&budget))
    {
        result.success = false;
        result.fragments.clear();
        result.blocked_bridges.clear();
        result.blocked_terminal_reachable = false;
        result.blocked_terminal_fragments.clear();
    }
    return result;
}
// Ground the reached forward node through a reverse search from the mapped input LOCAL.
// Called by RouteDesign::routeDesign(), traceFixedConnection(), traceMovingConnection() and the Grounding regression fixtures.

static bool searchFreeTakeoffAnchor(fpga::Tile &driver_tile, const NodeMask &output_locals,
    fpga::Tile &anchor_tile, int anchor_dst, std::vector<fpga::Wire> &prefix,
    size_t &expansions_left, const BackwardTakeoffCancel *cancel,
    const TakeoffPathAccept &accept_prefix, BackwardResolveIndex *incoming, RouteOvershoot overshoot,
    size_t max_hops, const TakeoffPathAccept &finish_prefix)
{
    if (!driver_tile.cb_type || !anchor_tile.cb_type || anchor_dst < 0 || anchor_dst >= CB_MAX_NODES)
        return false;

    RouteEndpoints endpoint;
    endpoint.search_cancel = cancel;
    if (finish_prefix)
        endpoint.commit_reached_sink = [&](std::span<const fpga::Wire> path, size_t, bool &)
        {
            return finish_prefix(path);
        };
    fpga::Tile *target[] = {&anchor_tile};
    endpoint.terminal_tiles = target;
    TraceRouteForward trace;
    trace.docking = &endpoint;
    trace.join_tile = &anchor_tile;
    trace.join_dst = anchor_dst;
    trace.join_incoming = incoming;
    trace.overshoot = overshoot;
    trace.accept_join = accept_prefix ? &accept_prefix : nullptr;
    trace.engine = RouteSearchEngine::forward_join;
    trace.max_hops = max_hops;
    RouteDiagnostic diagnostic;
    if (RouteCongestionTrace::current)
    {
        diagnostic.decisions = &RouteCongestionTrace::current->stream();
        trace.diagnostic = &diagnostic;
    }
    bool joined = false;
    visitSearchNodes(*driver_tile.cb_type, fpga::CB_NODE_LOCAL, output_locals, [&](int local)
    {
        if (!expansions_left || driver_tile.isPinNodeLeased(local))
            return !expansions_left;
        trace.max_expansions = expansions_left;
        joined = trace.run(&driver_tile, fpga::CB_NODE_LOCAL, local, anchor_tile.coord);
        expansions_left -= std::min(expansions_left, trace.expansions_used);
        return joined;
    });
    if (joined)
        prefix.insert(prefix.end(), std::make_move_iterator(trace.fragments.begin()),
                      std::make_move_iterator(trace.fragments.end()));
    return joined;
}
// Trace the exact reverse DST from each free mapped output within the given number of JUMPs.
// Called by fastSearchToTakeoffAnchor() and fastSearchToDirectTakeoffAnchor().
// Each mapped output LOCAL can lead through different Crossbar resources and uses its own search states.

bool fastSearchToDirectTakeoffAnchor(fpga::Tile &driver_tile, const NodeMask &output_locals,
    fpga::Tile &anchor_tile, int anchor_dst, std::vector<fpga::Wire> &prefix,
    size_t &expansions_left, const BackwardTakeoffCancel *cancel,
    const TakeoffPathAccept &accept_prefix, BackwardResolveIndex &incoming, RouteOvershoot overshoot,
    const TakeoffPathAccept &finish_prefix)
{
    return searchFreeTakeoffAnchor(driver_tile, output_locals, anchor_tile, anchor_dst, prefix,
        expansions_left, cancel, accept_prefix, &incoming, overshoot, 1, finish_prefix);
}
// Prove one free JUMP from the mapped output to a distant DST.
// Called by TraceRouteBackward::tryForwardJoin() when Backward has resolved the mapped driver's SRC.

namespace
{
enum class ComponentStep { skip, expand, stop };

// Walk predecessor arcs until the caller stops the proof or the component is exhausted.
// Called by fastSearch() for fanouts, fastSearchToTakeoffAnchor() and recursively for predecessors.
template<class Enter, class Follow>
bool visitReverseComponent(BackwardResolveIndex &index, fpga::Tile &tile,
                           fpga::CBNodeNameType type, int node, const Enter &enter, const Follow &follow)
{
    if (!tile.cb_type || node < 0 || node >= CB_MAX_NODES)
        return false;
    const auto step = enter(tile, type, node);
    if (step != ComponentStep::expand)
        return step == ComponentStep::stop;
    if (CrossbarTraversal::predecessors(*tile.cb_type, type, node,
        [&](fpga::CBNodeNameType before, int input)
        { return visitReverseComponent(index, tile, before, input, enter, follow); }))
        return true;
    bool stopped = false;
    visitBackwardPhysicalSources(index, tile.coord, type, node,
        [&](fpga::Coord at, fpga::CBNodeNameType before, int input)
        {
            if (stopped)
                return;
            const auto action = follow(at, tile.coord, before);
            if (action != ComponentStep::expand)
            {
                stopped = action == ComponentStep::stop;
                return;
            }
            if (auto *source = fpga::Device::current().getTile(at.x, at.y))
                stopped = visitReverseComponent(index, *source, before, input, enter, follow);
        });
    return stopped;
}
} // namespace

// Return false only if all free paths from the sink to the retained starts have been ruled out.
// Called by RouteDesign::routeFanoutConnection() before sharing work across branches.
bool fastSearch(BackwardResolveIndex &index, fpga::Tile &sink, const NodeMask &pins,
                const RouteStartNodes &starts, size_t &work_left, absl::FunctionRef<bool()> cancelled)
{
    using namespace fpga;
    RouteEndpoints::prepareBackwardTrace(index);
    if (!index.completeTopology())
        return true;

    using Node = std::tuple<Tile *, int, CBNodeNameType>;
    const absl::flat_hash_set<Node> origins(starts.begin(), starts.end());
    RoutePlacementBounds corridor{sink.coord, sink.coord};
    bool retained_return = false;
    for (const auto &[tile, node, type] : starts)
    {
        const auto at = tile->coord;
        corridor.minimum.x = std::min(corridor.minimum.x, at.x);
        corridor.minimum.y = std::min(corridor.minimum.y, at.y);
        corridor.maximum.x = std::max(corridor.maximum.x, at.x);
        corridor.maximum.y = std::max(corridor.maximum.y, at.y);
        retained_return |= tile == &sink && type == CB_NODE_DST;
    }
    const int overshoot = retained_return ? held_route_overshoot_tiles : route_overshoot_tiles;
    corridor.minimum = corridor.minimum - Coord{overshoot, overshoot};
    corridor.maximum = corridor.maximum + Coord{overshoot, overshoot};
    absl::flat_hash_set<Node> visited;
    const size_t limit = std::min(work_left, route_detail::full_search_states_per_hop);
    RouteSearchBudget budget{"fastSearchFanoutGrounding"};
    const auto enter = [&](Tile &tile, CBNodeNameType type, int node)
    {
        const Node key{&tile, node, type};
        if (origins.contains(key))
            return ComponentStep::stop;
        if (RouteEndpoints::terminalMask(tile, type).testBit(node) ||
            (type == CB_NODE_LOCAL && tile.isPinNodeLeased(node)) || visited.contains(key))
            return ComponentStep::skip;
        if (visited.size() >= limit || cancelled() || !routeSearchHasStackRoom() ||
            !RouteSearchBudget::enterSearch(&budget))
            return ComponentStep::stop;
        visited.insert(key);
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        return ComponentStep::expand;
    };
    // Stop on any retained start or when the remaining budget cannot prove disconnection.
    // Called by visitReverseComponent() for the fanout proof.
    const auto follow = [&](Coord at, Coord to, CBNodeNameType before)
    {
        // An external LOCAL can change the start of the return to this Crossbar.
        if (retained_return && before == CB_NODE_LOCAL && at != to)
            return ComponentStep::stop;
        if (!corridor.contains(at) || jumpOvershootsTarget(at, to, sink.coord, overshoot))
            return ComponentStep::skip;
        return ComponentStep::expand;
    };
    // Restrict incoming JUMPs to the widest corridor available to these starts.
    // Called by visitReverseComponent() before changing Tiles.
    const bool possible = pins.for_each_set_bit([&](int pin)
    {
        return visitReverseComponent(index, sink, CB_NODE_LOCAL, pin, enter, follow);
    });
    work_left -= visited.size();
    return possible || cancelled() || RouteSearchBudget::expired(&budget);
}

// Join a fixed output to the exact traced DST through free arcs or one eligible occupied Takeoff.
// Called by TraceRouteBackward::tryForwardJoin(), backwards_resolve.cpp and checkDirectionPriority().
bool fastSearchToTakeoffAnchor(fpga::Tile &driver_tile, const NodeMask &output_locals,
                           fpga::Tile &anchor_tile, int anchor_dst,
                           std::vector<fpga::Wire> &prefix, size_t &expansions_left,
                           const BackwardTakeoffCancel *cancel,
                           const FixedTakeoffPreemptionProbe &occupied_takeoff,
                           const TakeoffPathAccept &accept_prefix,
                           BackwardResolveIndex *incoming, RouteOvershoot overshoot,
                           size_t max_hops, const TakeoffPathAccept &finish_prefix)
{
    using namespace fpga;
    if (max_hops == 0)
        return false;
    if (!occupied_takeoff)
        return searchFreeTakeoffAnchor(driver_tile, output_locals, anchor_tile, anchor_dst, prefix,
            expansions_left, cancel, accept_prefix, incoming, overshoot,
            std::min(max_hops, 10 * fastSearchStep(driver_tile.coord, anchor_tile.coord)), finish_prefix);

    if (!driver_tile.cb_type || !anchor_tile.cb_type ||
        anchor_dst < 0 || anchor_dst >= CB_MAX_NODES)
        return false;

    driver_tile.cb_type->ensureDerivedMasks();
    const bool shared_anchor = RouteTileVisit::visits(anchor_tile) != 0;
    auto *entered = shared_anchor && &driver_tile == &anchor_tile ? nullptr : &driver_tile;
    std::optional<RouteTileVisit> start(std::in_place, entered);
    if (!start->accepted)
        return false;
    const auto leave = [&] { start.reset(); };
    const auto reenter = [&] { start.emplace(entered); return start->accepted; };
    const TracePathLeases root{nullptr, leave, reenter};
    RouteSearchBudget budget{"fastSearchOccupiedTakeoff"};
    RouteSearchBudget::enterSearch(&budget);
    const size_t occupied_hop_limit = std::min(max_hops,
        10 * fastSearchStep(driver_tile.coord, anchor_tile.coord));
    absl::flat_hash_map<const fpga::Tile *, std::array<NodeMask, CB_NODE_DST + 1>> reachable;
    bool component_checked = false, component_closed = false;
    const auto may_reach_anchor = [&](fpga::Tile &first, int dst)
    {
        if (!component_checked)
        {
            component_checked = true;
            size_t measure_left = std::min(expansions_left / 4, route_detail::full_search_states_per_hop / 4);
            if (incoming && measure_left &&
                incoming->completeTopology())
            {
                // Count an occupied first DST as a candidate but do not walk through its owner.
                // Called by visitReverseComponent() for the occupied Takeoff proof.
                const auto enter = [&](Tile &tile, CBNodeNameType type, int node)
                {
                    auto &visited = reachable[&tile][type];
                    if (visited.testBit(node))
                        return ComponentStep::skip;
                    visited.setBit(node);
                    const bool terminal = &tile == &anchor_tile && type == CB_NODE_DST && node == anchor_dst;
                    if (!terminal && (RouteEndpoints::terminalMask(tile, type).testBit(node) ||
                                      (type == CB_NODE_LOCAL && tile.isPinNodeLeased(node))))
                        return ComponentStep::skip;
                    if (!measure_left || !routeSearchHasStackRoom() || InputRepairBudget::stopped() ||
                        RouteSearchBudget::expired(&budget) || (cancel && *cancel && (*cancel)()) ||
                        !InputRepairBudget::expand())
                        return ComponentStep::stop;
                    --measure_left;
                    --expansions_left;
                    countRouteSearchExpansion(RouteSearchEngine::forward_join);
                    return ComponentStep::expand;
                };
                const auto follow = [&](Coord at, Coord to, CBNodeNameType before)
                {
                    if (jumpOvershootsTarget(driver_tile.coord, at, anchor_tile.coord) ||
                        (before == CB_NODE_SRC && jumpOvershootsTarget(at, to, anchor_tile.coord)))
                        return ComponentStep::skip;
                    return ComponentStep::expand;
                };
                // Restrict incoming JUMPs to the fixed Takeoff corridor.
                // Called by visitReverseComponent() before changing Tiles.
                component_closed = !visitReverseComponent(*incoming, anchor_tile, CB_NODE_DST,
                                                           anchor_dst, enter, follow);
            }
        }
        const auto component = reachable.find(&first);
        return !component_closed || (component != reachable.end() && component->second[CB_NODE_DST].testBit(dst));
    };
    // Skip first arrivals outside a closed component and leave an incomplete measurement eligible.
    // Called by ForwardJoinSearch::visitBlockedJumps() before previewing an occupied Takeoff.
    const size_t original_prefix_size = prefix.size();
    const auto stopped = [&]
    {
        return expansions_left == 0 || InputRepairBudget::stopped() ||
               RouteSearchBudget::expired(&budget) || (cancel && *cancel && (*cancel)());
    };
    // Keep the occupied Takeoff under one allowance while it deepens.
    // Called by iterativeFastSearch() between its passes.
    const auto attempt = [&](size_t depth, bool &cutoff)
    {
        ForwardJoinSearch search{driver_tile, anchor_tile, anchor_dst,
                                 expansions_left, cancel, prefix, accept_prefix, finish_prefix, shared_anchor,
                                 &budget, depth, cutoff, may_reach_anchor};
        bool joined = false;
        visitSearchNodes(*driver_tile.cb_type, fpga::CB_NODE_LOCAL, output_locals, [&](int local)
        {
            if (search.stopped())
                return true;
            joined = search.blockedStart(local, occupied_takeoff, finish_prefix ? &root : nullptr);
            return joined;
        });
        return joined;
    };
    // Check every mapped output at the current depth before opening the next pass.
    // Called by iterativeFastSearch() for occupied Takeoff joins.
    // Each output LOCAL can reach different first JUMPs that require their own replacement proof.
    const bool joined = iterativeFastSearch(driver_tile.coord, anchor_tile.coord, occupied_hop_limit,
                                            attempt, stopped);
    if (RouteSearchBudget::expired(finish_prefix && joined ? nullptr : &budget))
    {
        prefix.resize(original_prefix_size);
        return false;
    }
    return joined;
}
// Step the Takeoff depth toward the exact reverse DST and prove the suffix before accepting an occupied JUMP.
// Called by TraceRouteBackward::tryForwardJoin(), with calls in backwards_resolve.cpp and angle_priority.cpp.
// Each mapped output has distinct physical exits that need independent lease checks.

// Validate an input against its existing driver/tree until success or cancellation.
// Used in docking_test.cpp, moving_test.cpp and source_candidate_inputs.cpp.
//
// Unlike placement enumeration, reaching the driver can finish immediately.
BackwardTakeoffRoute routeBackwardToInput(
    fpga::Tile &target_tile, NodeMask pin_nodes, fpga::Coord source_hint,
    int radius, const BackwardTakeoffProbe &source_probe,
    BackwardResolveIndex *backward_index, const BackwardTakeoffCancel &cancel,
    const BackwardTakeoffStateView *state_view,
    const RouteLandingOffsets *anchors, int max_depth)
{
    return routeBackwardToTakeoff(target_tile, pin_nodes, source_hint,
                                  max_depth, radius, -1, source_probe,
                                  backward_index, cancel, 0, 0, 0, state_view,
                                  anchors, source_probe);
}

// Trace free numeric predecessors until Takeoff or a retained landing is reached.
// Called by routeBackwardToAnchors() and routeBackwardToInput(), with calls in docking_test.cpp, fanout_gap_replay.cpp and moving_test.cpp.
BackwardTakeoffRoute
routeBackwardToTakeoff(fpga::Tile &target_tile, NodeMask pin_nodes,
                           fpga::Coord source_hint, int max_depth, int radius,
                           int source_radius, const BackwardTakeoffProbe &probe,
                           BackwardResolveIndex *prebuilt_backward_index,
                           const BackwardTakeoffCancel &cancel,
                           size_t max_expansions, size_t probe_offset,
                           size_t max_probes,
                           const BackwardTakeoffStateView *state_view,
                           const RouteLandingOffsets *anchors,
                           const BackwardTakeoffProbe &preferred_probe,
                           const BackwardTakeoffPathProbe &path_probe,
                           const NodeMask &reserved_terminal_joints)
{
    BackwardTakeoffRoute result;
    // This reads the active per-net trace dynamically: the deadline window may
    // enable it in the middle of this search. It never participates in route
    // selection.
    auto trace = []() -> std::ostream *
    {
        return RouteCongestionTrace::current
                   ? &RouteCongestionTrace::current->stream()
                   : nullptr;
    };

    struct SearchReport
    {
        BackwardTakeoffRoute &result;

        // Emit the final backward-search counters when the search scope exits.
        // Called on scope exit in routeBackwardToTakeoff().
        ~SearchReport()
        {
            if (RouteCongestionTrace::current)
            {
                auto &out = RouteCongestionTrace::current->stream();
                out << "BACKWARD_END success=" << result.success
                    << " expanded=" << result.expanded
                    << " edges=" << result.incoming_edges
                    << " probes=" << result.probe_calls
                    << " scanned=" << result.probe_candidates_scanned
                    << " remaining_frontier=" << result.remaining_frontier
                    << " failed_states=" << result.failed_states
                    << " failure_cache_hits=" << result.failure_cache_hits
                    << '\n';
                out.flush();
            }

        }

    } search_report{result};

    if (auto *out = trace())
        *out << "BACKWARD_BEGIN target=(" << target_tile.coord.x << ','
             << target_tile.coord.y << ") source_hint=(" << source_hint.x << ','
             << source_hint.y << ") radius=" << radius
             << " source_radius=" << source_radius
             << " probe_offset=" << probe_offset << " max_probes=" << max_probes
             << '\n';
    result.failure_tile = &target_tile;
    if (!target_tile.cb_type || pin_nodes == NodeMask{} ||
        (!probe && !path_probe && (!anchors || anchors->empty())) ||
        radius <= 0)
    {
        return result;
    }

    ActiveReversePath active_path;
    std::unordered_map<fpga::Tile *, NodeMask> retained_dsts;
    if (anchors)
        for (const auto &[landing, offset] : *anchors)
        {
            const auto &[tile, dst] = landing;
            if (tile && dst >= 0 && dst < CB_MAX_NODES)
                retained_dsts[tile].setBit(dst);
        }

    auto state = [&](fpga::Tile &tile) -> const fpga::CBState &
    {
        if (state_view)
        {
            auto found = state_view->find(&tile);
            if (found != state_view->end())
            {
                return found->second;
            }

        }

        return tile.cb;
    };

    const size_t max_takeoff_probes = max_probes == 0
                                          ? std::numeric_limits<size_t>::max()
                                          : std::max<size_t>(2, max_probes);
    BackwardResolveIndex local_index;
    BackwardResolveIndex *index = prebuilt_backward_index;
    if (!index)
    {
        auto &device = fpga::Device::current();
        if (device.reverse_topology_ready)
        {
            local_index.device = &device;
            local_index.center = target_tile.coord;
            local_index.radius = radius;
            local_index.allow_external_sources = false;
        }
        else
            local_index = buildBackwardResolveIndex(device, target_tile.coord, radius);
        index = &local_index;
    }
    RouteEndpoints::prepareBackwardTrace(*index);

    auto accept_takeoff = [&](const BackwardResolveSource &source,
                              const ReverseTraceHop &node,
                              const BackwardTakeoffProbe &selected_probe,
                              bool use_path_probe = false)
    {
        std::vector<fpga::Wire> proposed;
        auto materialize = [&](const BackwardTakeoffChoice &choice)
            -> const std::vector<fpga::Wire> &
        {
            if (proposed.empty())
            {
                proposed.emplace_back();
                auto suffix = node.suffix();
                proposed.insert(proposed.end(),
                                std::make_move_iterator(suffix.begin()),
                                std::make_move_iterator(suffix.end()));
            }

            fpga::Wire &edge = proposed.front();
            edge.from = source.tile->coord;
            edge.to = node.tile->coord;
            edge.local = choice.local;
            edge.jump = source.src;
            edge.route_jump = source.route_jump;
            edge.dst = node.dst;
            edge.joint = choice.joint;
            edge.joint2 = choice.joint2;
            edge.pos = 0;
            markGraphArrivals(proposed);
            return proposed;
        };

        BackwardTakeoffChoice takeoff;
        if (auto *out = trace())
            *out << "PROBE_BEGIN tile=(" << source.tile->coord.x << ','
                 << source.tile->coord.y << ") src=" << source.src
                 << " depth=" << node.depth << " placement=" << use_path_probe
                 << '\n';
        bool accepted = use_path_probe && path_probe
                            ? path_probe(*source.tile, source.src, takeoff,
                                         std::ref(materialize))
                            : selected_probe(*source.tile, source.src, takeoff);
        if (auto *out = trace())
            *out << "PROBE_END tile=(" << source.tile->coord.x << ','
                 << source.tile->coord.y << ") src=" << source.src
                 << " accepted=" << accepted << " local=" << takeoff.local
                 << " joint=" << takeoff.joint << " joint2=" << takeoff.joint2
                 << " counted=" << takeoff.counts_toward_probe_limit << '\n';
        if (takeoff.counts_toward_probe_limit)
        {
            ++result.probe_calls;
        }

        if (!accepted || takeoff.local < 0 ||
            !canUsePhysicalJump(state(*source.tile), takeoff.local, source.src,
                                takeoff.joint, takeoff.joint2, true))
        {
            if (auto *out = trace())
                *out << "PROBE_REJECT reason="
                     << (!accepted           ? "placement_or_input_proof"
                         : takeoff.local < 0 ? "no_local"
                                             : "takeoff_busy")
                     << '\n';
            return false;
        }

        materialize(takeoff);
        fpga::Wire &edge = proposed.front();
        edge.from_wire_name =
            fromWireName(*source.tile, fpga::CB_NODE_LOCAL, takeoff.local,
                         source.src, takeoff.joint, {});
        edge.src_wire_name =
            srcWireName(*source.tile, fpga::CB_NODE_LOCAL, takeoff.local,
                        source.src, takeoff.joint, {});
        edge.dst_wire_name = node.dst_wire;
        result.fragments = std::move(proposed);
        if (!combinatorialRouteVisitsValid(result.fragments))
        {
            if (auto *out = trace())
                *out << "PROBE_REJECT reason=tile_visit_limit\n";
            ++result.tile_visit_reject_count;
            result.fragments.clear();
            return false;
        }

        result.source_tile = source.tile;
        result.source_src = source.src;
        result.takeoff = takeoff;
        result.success = true;
        return true;
    };

    const bool anchors_only = anchors && !preferred_probe && !probe && !path_probe;
    int shortest_anchor = std::numeric_limits<int>::max();

    // Extend an existing partial route only through its exact numeric landing.
    // The landing remains owned by the prefix; the new suffix leases its SRC.
    auto accept_anchor =
        [&](const BackwardResolveSource &source, const ReverseTraceHop &node)
    {
        if (!anchors || !source.tile || !source.tile->cb_type ||
            (anchors_only && node.depth + 1 >= shortest_anchor))
        {
            return false;
        }

        auto tile_anchors = retained_dsts.find(source.tile);
        if (tile_anchors == retained_dsts.end())
        {
            return false;
        }

        source.tile->cb_type->ensureDerivedMasks();
        NodeMask candidate_dsts =
            tile_anchors->second &
            source.tile->cb_type->dsts_reaching_src.get(source.src).nodes;
        return visitSearchNodes(*source.tile->cb_type, fpga::CB_NODE_DST, candidate_dsts,
            [&](int anchor_dst)
            {
                const auto found = anchors->find({source.tile, anchor_dst});
                if (found == anchors->end() ||
                    active_path.contains(*source.tile, fpga::CB_NODE_DST, anchor_dst))
                    return false;

                ++result.anchor_candidates;
                int joint2 = -1;
                int joint = selectJointToSrc(*source.tile, fpga::CB_NODE_DST,
                                             anchor_dst, source.src, &joint2);
                const auto &crossbar = state(*source.tile);
                const bool shared_entry = crossbar.dst_busy.nodes.testBit(anchor_dst);
                if (joint == -2 ||
                    !canUsePhysicalJump(crossbar, anchor_dst, source.src,
                                        joint, joint2, shared_entry))
                {
                    return false;
                }

                fpga::Wire edge;
                edge.from = source.tile->coord;
                edge.to = node.tile->coord;
                edge.local = anchor_dst;
                edge.jump = source.src;
                edge.route_jump = source.route_jump;
                edge.dst = node.dst;
                edge.joint = joint;
                edge.joint2 = joint2;
                edge.pos = shared_entry ? ROUTE_POS_FORK : ROUTE_POS_TRANSIT;
                edge.owns_dst = !shared_entry;
                edge.from_wire_name = dstName(*source.tile, anchor_dst);
                edge.src_wire_name =
                    srcWireName(*source.tile, fpga::CB_NODE_DST, anchor_dst,
                                source.src, joint, dstName(*source.tile, anchor_dst));
                edge.dst_wire_name = node.dst_wire;
                std::vector<fpga::Wire> candidate{edge};
                node.appendSuffix(candidate);
                markGraphArrivals(candidate);
                if (!combinatorialRouteVisitsValid(candidate))
                {
                    ++result.tile_visit_reject_count;
                    return false;
                }

                result.fragments = std::move(candidate);
                shortest_anchor = node.depth + 1;
                result.source_tile = source.tile;
                result.source_src = source.src;
                result.anchor_id = found->second;
                result.completed_from_anchor = true;
                result.success = true;
                return !anchors_only || shortest_anchor == 1;
            });
    };

    RouteSearchBudget budget{"fastSearchBackwardToTakeoff"};
    RouteSearchBudget::enterSearch(&budget);
    using InternalNode = std::pair<fpga::CBNodeNameType, int>;
    using InternalPath = EndpointPathLink<InternalNode>;
    // Search typed LOCAL relays with their scratch masks outside the compact-hop frame.
    // Called by walk() after testing the physical source's compact predecessors.
    const auto visit_local_bridges = [&] [[gnu::noinline]] (
        fpga::Tile &tile, int src, absl::FunctionRef<bool(const InternalPath &)> visit)
    {
        const auto &live = state(tile);
        if (live.src_busy.nodes.testBit(src))
            return false;
        const auto *inputs = index->reverseMasks(*tile.cb_type);
        if (!inputs)
            return false;
        const auto reserved = fpga::packedInputJointReservations(tile);
        const auto search = [&](const auto &self, const InternalPath &current,
                                bool has_local) -> bool
        {
            if (RouteSearchBudget::expired(&budget) || (cancel && cancel()))
                return false;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
            const auto visit_node = [&](fpga::CBNodeNameType kind, int node)
            {
                if (kind == fpga::CB_NODE_LOCAL &&
                    (live.local_busy.nodes.testBit(node) ||
                     tile.isPinNodeLeased(node) || inputLocalReserved(tile, node)))
                    return false;
                if (kind == fpga::CB_NODE_JOINT &&
                    (tile.cb.joint_dst_deadend.nodes.testBit(node) ||
                     live.joint_busy.nodes.testBit(node) || reserved.testBit(node)))
                    return false;
                if (kind == fpga::CB_NODE_SRC && live.src_busy.nodes.testBit(node))
                    return false;
                const InternalPath child{{kind, node}, &current};
                if (kind == fpga::CB_NODE_DST && (!has_local || live.dst_busy.nodes.testBit(node)))
                    return false;
                const ActiveReversePath::NodeMark path_node{active_path, tile, kind, node};
                if (!path_node)
                    return false;
                if (kind == fpga::CB_NODE_DST)
                    return visit(child);
                return self(self, child, has_local || kind == fpga::CB_NODE_LOCAL);
            };
            // Follow the inverse arcs with this frame's occupancy and path marks.
            // Called for each reachable predecessor of SRC, LOCAL and JOINT.
            const auto visit_row = [&](fpga::CBNodeNameType kind, const CBType::StateTable &rows)
            {
                return visitSearchNodes(*tile.cb_type, kind, rows.get(current.value.second).nodes,
                    [&](int node) { return visit_node(kind, node); });
            };
            // Enumerate the numeric predecessor mask for one node type.
            // Called by the bridge walk for the current typed node.
            bool found = false;
            switch (current.value.first)
            {
            case fpga::CB_NODE_SRC:
                found = visit_row(fpga::CB_NODE_LOCAL, inputs->source_locals) ||
                        visit_row(fpga::CB_NODE_JOINT, inputs->source_joints);
                break;
            case fpga::CB_NODE_LOCAL:
                found = visit_row(fpga::CB_NODE_LOCAL, inputs->local_locals) ||
                        visit_row(fpga::CB_NODE_JOINT, inputs->local_joints) ||
                        visit_row(fpga::CB_NODE_DST, inputs->local_dsts);
                break;
            case fpga::CB_NODE_JOINT:
                found = visit_row(fpga::CB_NODE_LOCAL, inputs->joint_locals) ||
                        visit_row(fpga::CB_NODE_JOINT, inputs->joint_joints) ||
                        visit_row(fpga::CB_NODE_DST, inputs->joint_dsts) ||
                        visit_row(fpga::CB_NODE_SRC, inputs->joint_sources);
                break;
            default:
                break;
            }
            if (!found && &live == &tile.cb && current.value.first == fpga::CB_NODE_JOINT &&
                !(cancel && cancel()))
                markJointDstDeadend(tile, current.value.second, index, &budget);
            return found;
        };

        const ActiveReversePath::TileScope tile_path{active_path, tile};
        const ActiveReversePath::NodeMark path_src{active_path, tile, fpga::CB_NODE_SRC, src};
        return path_src && search(search, InternalPath{{fpga::CB_NODE_SRC, src}, nullptr}, false);
    };

    const auto stopped_by_caller = [&]
    {
        return RouteSearchBudget::expired(&budget) || (cancel && cancel());
    };
    size_t candidate_index = 0;
    const bool current_placement = preferred_probe && probe_offset == 0;
    // Keep the exact occupied boundaries for the caller's preemption policy.
    // These are reported edges, never open paths or queued continuations.
    bool has_blocked_path = false;

    const auto visit_sources = [&](const BackwardResolveSource &source,
                                   const ReverseTraceHop &node)
    {
        if (accept_anchor(source, node))
            return true;
        const int distance =
            std::max(std::abs(source.tile->coord.x - source_hint.x),
                     std::abs(source.tile->coord.y - source_hint.y));
        const bool near_source = source_radius < 0 || distance <= source_radius;
        if (current_placement)
        {
            ++result.takeoff_candidates;
            ++result.probe_candidates_scanned;
            return accept_takeoff(source, node, preferred_probe);
        }

        if (near_source)
            ++result.source_neighborhood_edges;
        if (!near_source || (!probe && !path_probe))
            return false;
        ++result.takeoff_candidates;
        if (candidate_index++ < probe_offset)
            return false;
        if (result.probe_calls >= max_takeoff_probes)
        {
            result.remaining_frontier = 1;
            return true;
        }

        ++result.probe_candidates_scanned;
        return accept_takeoff(source, node, probe, true);
    };

    size_t depth_limit = 0;
    bool depth_cutoff = false;
    const auto walk = [&](const auto &self, const ReverseTraceHop &node) -> bool
    {
        if (stopped_by_caller())
            return true;
        if (anchors_only && node.depth + 1 >= shortest_anchor)
            return false;
        if ((max_expansions && result.expanded >= max_expansions) ||
            !InputRepairBudget::expand())
        {
            result.expansion_limit_reached = true;
            result.remaining_frontier = 1;
            return true;
        }

        ++result.expanded;
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        auto *out = trace();
        if (out)
            *out << "BACKWARD_VISIT tile=(" << node.tile->coord.x << ','
                 << node.tile->coord.y << ") dst=" << node.dst
                 << " depth=" << node.depth << '\n';
        const auto key = BackwardResolveKey{node.tile->coord.x, node.tile->coord.y,
                                            node.dst};
        const bool deepest = node.depth > result.diagnostic_depth;
        if (deepest)
        {
            result.diagnostic_depth = node.depth;
            result.diagnostic_depth_limit_reached = false;
            result.diagnostic_incoming_sources = 0;
            result.diagnostic_all_sources = 0;
            result.diagnostic_window_sources = 0;
            result.diagnostic_previous_dsts = 0;
            result.diagnostic_free_previous_dsts = 0;
            result.diagnostic_children = 0;
            result.diagnostic_uses_loaded_topology = index->device != nullptr;
            if (!has_blocked_path)
            {
                result.failure_tile = node.tile;
                result.failure_dst = node.dst;
            }

            result.diagnostic_all_sources = resolveBackwardSources(*index, key, true).size();
            result.diagnostic_window_sources = resolveBackwardSources(*index, key).size();

        }

        const auto finish_walk = [&](bool stopped)
        {
            if (deepest && node.depth == result.diagnostic_depth && !has_blocked_path)
                result.diagnostic_fragments = node.suffix();
            return stopped;
        };
        // Materialize the deepest diagnostic suffix while its recursive links are live.
        // Called when this backward RouteEndpoints frame finishes examining its predecessors.

        const auto incoming = resolveBackwardSources(*index, key);
        if (!incoming)
            return finish_walk(false);
        if (deepest)
            result.diagnostic_incoming_sources = incoming->size();
        if (static_cast<size_t>(node.depth) >= depth_limit)
        {
            depth_cutoff |= !incoming->empty();
            if (deepest)
                result.diagnostic_depth_limit_reached = true;
            return finish_walk(false);
        }

        const bool dst_deadend = node.tile->cb.dst_deadend.nodes.testBit(node.dst);
        if (dst_deadend)
            ++result.failure_cache_hits;

        // A takeoff or a retained anchor at this hop can finish the search.
        // Test those endpoints before descending through any predecessor DST.
        const auto usable_source = [&](const BackwardResolveSource &source)
        {
            if (!source.tile || !source.tile->cb_type ||
                active_path.contains(*source.tile, fpga::CB_NODE_SRC, source.src))
                return false;
            if (!anchors_only && jumpOvershootsTarget(node.tile->coord, source.tile->coord,
                                                     source_hint))
                return false;
            if (source.tile == node.tile || RouteTileVisit::available(source.tile))
                return true;
            ++result.tile_visit_reject_count;
            return false;
        };

        bool finished = visitSearchRange(0, incoming->size(), [&](size_t at)
        {
            const auto &source = (*incoming)[at];
            if (!usable_source(source))
                return false;
            ++result.incoming_edges;
            return stopped_by_caller() || visit_sources(source, node);
        });
        if (finished || dst_deadend)
            return finish_walk(finished);

        return finish_walk(visitSearchRange(0, incoming->size(), [&](size_t at)
        {
            const auto &source = (*incoming)[at];
            if (!usable_source(source))
                return false;
            auto &tile = *source.tile;
            const RouteTileVisit entrance{node.tile == &tile ? nullptr : &tile};
            if (!entrance.accepted)
                return false;
            tile.cb_type->ensureDerivedMasks();
            const auto &dsts = tile.cb_type->dsts_reaching_src.get(source.src).nodes;
            if (visitSearchNodes(*tile.cb_type, fpga::CB_NODE_DST, dsts, [&](int dst)
            {
                if (active_path.contains(tile, fpga::CB_NODE_DST, dst))
                    return false;
                if (deepest)
                    ++result.diagnostic_previous_dsts;
                int joint2 = -1;
                const int joint =
                    selectJointToSrc(tile, fpga::CB_NODE_DST, dst, source.src, &joint2);
                if (joint == -2)
                    return false;
                const auto name = dstName(tile, dst);
                const auto edge = reverseTraceEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const ReverseTraceHop previous{&tile, dst, name, &node, edge, {},
                                          node.depth + 1};
                const auto &live = state(tile);
                if (!canUsePhysicalJump(live, dst, source.src, joint, joint2))
                {
                    ++result.blocked_reverse_edges;
                    result.diagnostic_fragments = previous.suffix();
                    result.failure_tile = &tile;
                    result.failure_dst = dst;
                    has_blocked_path = true;
                    if (out)
                        *out << "BACKWARD_EDGE from=(" << tile.coord.x << ','
                             << tile.coord.y << ") dst=" << dst << " src=" << source.src
                             << " result=busy\n";
                    if (RouteCongestionTrace::current)
                        RouteCongestionTrace::current->blocked(
                            tile, "backward_takeoff_busy",
                            {{fpga::CB_NODE_DST, dst}, {fpga::CB_NODE_SRC, source.src},
                             {fpga::CB_NODE_JOINT, joint}, {fpga::CB_NODE_JOINT, joint2}},
                            &live);
                    return false;
                }

                if (deepest && node.depth == result.diagnostic_depth)
                {
                    ++result.diagnostic_free_previous_dsts;
                    ++result.diagnostic_children;
                }

                if (out)
                    *out << "BACKWARD_EDGE from=(" << tile.coord.x << ','
                         << tile.coord.y << ") dst=" << dst << " src=" << source.src
                         << " result=descend\n";
                const ActiveReversePath::TileScope tile_path{active_path, tile};
                const ActiveReversePath::NodeMark path_src{active_path, tile, fpga::CB_NODE_SRC, source.src};
                const ActiveReversePath::NodeMark path_dst{active_path, tile, fpga::CB_NODE_DST, dst};

                return self(self, previous);
            }))
                return true;

            // A relay LOCAL is part of this CB hop. Keep its typed edges in
            // this invocation while the previous landing is traced.
            return visit_local_bridges(tile, source.src, [&](const InternalPath &path)
            {
                const int dst = path.value.second;
                std::vector<fpga::Wire> internal_edges;
                internal_edges.reserve(path.size - 1);
                const auto append = [&](const auto &self, const InternalPath &hop) -> void
                {
                    if (!hop.parent)
                        return;
                    internal_edges.push_back(typedEndpointEdge(
                        {&tile, hop.value.first, hop.value.second},
                        {&tile, hop.parent->value.first, hop.parent->value.second}));
                    self(self, *hop.parent);
                };

                append(append, path);
                const auto physical = typedEndpointEdge(
                    {&tile, fpga::CB_NODE_SRC, source.src},
                    {node.tile, fpga::CB_NODE_DST, node.dst});
                const ReverseTraceHop previous{&tile, dst, dstName(tile, dst),
                                          &node, physical, internal_edges,
                                          node.depth + 1};
                return self(self, previous);
            });
        }));
    };

    const RouteTileVisit start{&target_tile};
    if (!start.accepted)
    {
        ++result.tile_visit_reject_count;
        return result;
    }

    result.probe_offset_used = probe_offset;
    const auto visit_pin = [&](int pin)
    {
        const auto &entries = localSearchEntries(*target_tile.cb_type, pin);
        const bool compact_finished = visitSearchRange(0, entries.size(), [&](size_t at)
        {
            const auto &entry = entries[at];
            if (target_tile.incoming_dst_nodes != NodeMask{} &&
                !target_tile.incoming_dst_nodes.testBit(entry.dst))
                return false;
            const auto terminal = terminalWires(target_tile, pin, entry);
            if (result.diagnostic_fragments.empty())
                result.diagnostic_fragments.assign(terminal.begin(), terminal.end());
            if (target_tile.isPinNodeLeased(pin) ||
                reserved_terminal_joints.testBit(entry.joint) ||
                reserved_terminal_joints.testBit(entry.joint2) ||
                !canUseLocalInput(state(target_tile), entry.dst, pin,
                                  {entry.joint, entry.joint2}))
                return false;
            const ReverseTraceHop root{&target_tile, entry.dst, terminal[0].dst_wire_name,
                                  nullptr, {}, terminal};
            const ActiveReversePath::TileScope tile_path{active_path, target_tile};
            const ActiveReversePath::NodeMark path_dst{active_path, target_tile, fpga::CB_NODE_DST, entry.dst};
            return walk(walk, root);
        });
        if (compact_finished || result.success || !anchors_only || state_view || stopped_by_caller() ||
            target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
            return compact_finished;

        // Charge the typed ingress and the physical suffix to the same allowance.
        size_t work_left = max_expansions - std::min(max_expansions, result.expanded);
        const ReverseJoinOptions grounding{.radius = 0,
            .reserved_terminal_joints = reserved_terminal_joints,
            .expansions_left = max_expansions ? &work_left : nullptr, .net_budget = &budget};
        int ingress_expansions = 0;
        const bool typed_finished = visitTypedGroundingEntries(target_tile, pin, grounding, ingress_expansions,
            [&](const ReverseTraceHop &arrival)
            {
                result.expanded += ingress_expansions;
                ingress_expansions = 0;
                if (arrival.tile->cb.dst_busy.nodes.testBit(arrival.dst))
                    return false;
                const ActiveReversePath::TileScope tile_path{active_path, *arrival.tile};
                const ActiveReversePath::NodeMark path_dst{active_path, *arrival.tile, fpga::CB_NODE_DST, arrival.dst};
                const bool found = walk(walk, arrival);
                work_left = max_expansions - std::min(max_expansions, result.expanded);
                return found;
            });
        result.expanded += ingress_expansions;
        return typed_finished;
    };
    // Trace one sink LOCAL through its compact and typed Grounding entries.
    // Called at each STEP by visitSearchNodes() in search_depth().
    const auto search_depth = [&](size_t limit, bool &cutoff)
    {
        depth_limit = limit;
        depth_cutoff = false;
        const bool finished = visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, visit_pin);
        cutoff = depth_cutoff;
        return finished || result.success;
    };
    // Trace the available sink LOCALs at one depth under the shared backward allowance.
    // Called by iterativeFastSearch() for mapped Takeoffs and retained branch searches.
    auto destination = source_hint;
    if (anchors_only)
    {
        int nearest = std::numeric_limits<int>::max();
        for (const auto &[arrival, offset] : *anchors)
            if (arrival.first && routeSquareDistance(target_tile.coord, arrival.first->coord) < nearest)
            {
                destination = arrival.first->coord;
                nearest = routeSquareDistance(target_tile.coord, destination);
            }
    }
    const size_t max_hops = max_depth > 0 ? static_cast<size_t>(max_depth)
                                        : 10 * fastSearchStep(target_tile.coord, destination);
    iterativeFastSearch(target_tile.coord, destination, max_hops, search_depth, stopped_by_caller);
    if (!result.success && max_expansions && result.expanded >= max_expansions)
    {
        result.expansion_limit_reached = true;
        result.remaining_frontier = 1;
    }
    if (RouteSearchBudget::expired(&budget))
    {
        result.success = false;
        result.fragments.clear();
    }
    return result;
}
// Step backward from the input to a mapped Takeoff or a retained arrival.
// Called by routeBackwardToInput() and routeBackwardToAnchors(), with direct cases in docking_test.cpp, fanout_gap_replay.cpp and moving_test.cpp.

// Search destination-to-source until a free suffix reaches an existing partial-route landing; no placement or source-local probe is performed.
// Used in docking_test.cpp.
BackwardTakeoffRoute routeBackwardToAnchor(fpga::Tile &target_tile,
                                           NodeMask pin_nodes,
                                           fpga::Tile &landing_tile, int dst,
                                           int max_depth, int radius,
                                           BackwardResolveIndex *backward_index,
                                           const BackwardTakeoffCancel &cancel,
                                           size_t max_expansions)
{
    RouteLandingOffsets anchors{{{&landing_tile, dst}, 0}};
    return routeBackwardToAnchors(target_tile, pin_nodes, anchors, max_depth,
                                  radius, backward_index, cancel,
                                  max_expansions);
}

// Trace backward through compact or typed Grounding to a reachable retained prefix landing.
// Called by traceMovingConnection(), RouteDesign::tryCompleteMovingSourcePrefix() and routeBackwardToAnchor(),
// with calls in docking_test.cpp and moving_test.cpp.
BackwardTakeoffRoute routeBackwardToAnchors(
    fpga::Tile &target_tile, NodeMask pin_nodes,
    const RouteLandingOffsets &anchors, int max_depth, int radius,
    BackwardResolveIndex *backward_index, const BackwardTakeoffCancel &cancel,
    size_t max_expansions, const NodeMask &reserved_terminal_joints)
{
    return routeBackwardToTakeoff(
        target_tile, pin_nodes,
        target_tile.coord,
        max_depth, radius, -1, {}, backward_index, cancel, max_expansions, 0, 0,
        nullptr, &anchors, {}, {}, reserved_terminal_joints);
}

// Retain the first nonempty cut reported by backward RouteEndpoints.
// Called by RouteEndpoints::recordBackwardDstBlock() and RouteEndpoints::recordBackwardSourceBlock().
void RouteEndpoints::retainBackwardBlocked(BackwardTakeoffRoute &result,
                                    const std::vector<fpga::RouteCutNode> &cuts)
{
    if (cuts.empty() || !result.blocked_reverse_cut.empty())
        return;
    result.blocked_reverse_cut = cuts;
    ++result.blocked_reverse_edges;
}

// Append terminal nodes from the root through the selected entry.
// Called by RouteEndpoints::TerminalSearch::enter() and recursively by appendNodes().
void RouteEndpoints::TerminalSearch::appendNodes(
    const TypedGroundingPath &path, std::vector<BackwardTerminalNode> &nodes)
{
    if (path.parent)
        appendNodes(*path.parent, nodes);
    nodes.push_back(path.node);
}

// Emit each directed edge from the selected entry to the mapped input pin.
// Called by RouteEndpoints::TerminalSearch::enter() and retainTypedDiagnostic().
// Each edge connects a distinct pair of consecutive nodes on the selected path.
void RouteEndpoints::TerminalSearch::appendSuffix(
    const TypedGroundingPath &path, fpga::Tile &target, int pin,
    std::vector<fpga::Wire> &suffix)
{
    for (auto *step = &path; step->parent; step = step->parent)
        suffix.push_back(typedEndpointEdge(step->node, step->parent->node));

    fpga::Wire endpoint;
    endpoint.type = fpga::Wire::WIRE_TILE_PIN;
    endpoint.from = endpoint.to = target.coord;
    endpoint.local = pin;
    endpoint.setPinDirection(fpga::TILE_PIN_INPUT);
    suffix.push_back(endpoint);
}

// Keep the longest diagnostic fragment sequence reached by this terminal search.
// Called by RouteEndpoints::TerminalSearch::run() and its predecessor callback.
void RouteEndpoints::TerminalSearch::retainTypedDiagnostic(
    const TypedGroundingPath &path, const BackwardTerminalNode *blocked,
    fpga::Tile &target, int pin, BackwardTakeoffRoute &result)
{
    if ((path.size == 1 && !blocked) ||
        path.size + (blocked ? 1 : 0) < result.diagnostic_fragments.size())
        return;
    auto &diagnostic = result.diagnostic_fragments;
    diagnostic.clear();
    if (blocked)
        diagnostic.push_back(typedEndpointEdge(*blocked, path.node));
    appendSuffix(path, target, pin, diagnostic);
    const auto &failure = blocked ? *blocked : path.node;
    result.failure_tile = failure.tile;
    result.failure_dst = failure.type == fpga::CB_NODE_DST ? failure.node : -1;
}

// Match a typed ingress against the already tried compact paths.
// Called by RouteEndpoints::TerminalSearch::run().
// An exact match requires the DST and both ordered JOINT identities.
bool RouteEndpoints::TerminalSearch::triedCompactPath(
    int dst, const TypedGroundingPath &path, fpga::Tile &target, int pin)
{
    if (path.size > 3 || path.node.tile != &target ||
        (path.parent && path.node.type != fpga::CB_NODE_JOINT) ||
        (path.size == 3 &&
         (path.parent->node.tile != &target ||
          path.parent->node.type != fpga::CB_NODE_JOINT)))
        return false;
    const int joint = path.size == 3 ? path.parent->node.node
                    : path.size == 2 ? path.node.node : -1;
    const int joint2 = path.size == 3 ? path.node.node : -1;
    const auto &entries = localSearchEntries(*target.cb_type, pin);
    return visitSearchRange(0, entries.size(), [&](size_t index)
    {
        const auto &entry = entries[index];
        return entry.dst == dst && entry.joint == joint && entry.joint2 == joint2;
    });
}

// Check exact occupancy and packed-input reservations on a predecessor.
// Called by RouteEndpoints::TerminalSearch::run().
bool RouteEndpoints::TerminalSearch::available(
    const BackwardTerminalNode &node, fpga::Tile &target, int pin) const
{
    auto &tile = *node.tile;
    const auto &cb = docking->driverState(tile);
    switch (node.type)
    {
    case fpga::CB_NODE_LOCAL:
        return !cb.local_busy.nodes.testBit(node.node) && !tile.isPinNodeLeased(node.node) &&
               ((&tile == &target && node.node == pin) || !inputLocalReserved(tile, node.node));
    case fpga::CB_NODE_JOINT:
        return !cb.joint_busy.nodes.testBit(node.node);
    case fpga::CB_NODE_SRC:
        return !cb.src_busy.nodes.testBit(node.node);
    case fpga::CB_NODE_DST:
        return !cb.dst_busy.nodes.testBit(node.node);
    default:
        return false;
    }
}

void RouteEndpoints::TerminalSearch::buildDepthBounds(
    fpga::Tile &target, const NodeMask &pins, BackwardResolveIndex &index,
    const RouteOvershoot *overshoot, fpga::Coord corridor_target, BackwardRouteDepth &depth) const
{
    constexpr size_t unreachable = std::numeric_limits<size_t>::max();
    struct Node
    {
        std::vector<size_t> toward_sink;
        size_t distance = unreachable;
    };
    absl::flat_hash_map<BackwardRouteDepth::GroundingNode, size_t> numbers;
    std::vector<Node> graph;
    std::vector<size_t> reached_dsts;
    const auto &incoming = index.incomingLocals();
    bool complete = true;
    const auto inspect = [&](const auto &self, const BackwardTerminalNode &node,
                             std::optional<size_t> next) -> void
    {
        if (!complete || !node.tile || !node.tile->cb_type ||
            !withinSearchWindow(node.tile->coord, target.coord, index.radius))
            return;
        const int pin = node.tile == &target && pins.testBit(node.node) ? node.node : -1;
        if (!available(node, target, pin) ||
            (node.type == fpga::CB_NODE_JOINT &&
             (node.tile == &target ? reserved_terminal_joints
                                   : fpga::packedInputJointReservations(*node.tile)).testBit(node.node)))
            return;
        const auto [entry, added] = numbers.try_emplace({node.tile, node.type, node.node}, graph.size());
        const size_t id = entry->second;
        if (added)
            graph.emplace_back();
        if (next)
            graph[id].toward_sink.push_back(*next);
        if (!added)
            return;
        if (remaining_expansions == 0 || docking->searchStopped() || !routeSearchHasStackRoom())
        {
            complete = false;
            return;
        }
        RouteSearchBudget::expired(depth.budget);
        --remaining_expansions;
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        const auto at = node.tile->coord;
        if (node.type == fpga::CB_NODE_DST)
        {
            const auto resolved = resolveBackwardSources(index, {at.x, at.y, node.node}, true);
            if ((resolved && !resolved->empty()) || node.tile->incoming_dst_nodes.testBit(node.node))
            {
                graph[id].distance = 0;
                reached_dsts.push_back(id);
                return;
            }
        }
        CrossbarTraversal::predecessors(*node.tile->cb_type, node.type, node.node,
            [&](fpga::CBNodeNameType kind, int number)
            {
                self(self, {node.tile, kind, number}, id);
                return !complete;
            });
        if (const auto sources = incoming.find({at.x, at.y, node.type, node.node}); sources != incoming.end())
            for (const auto &source : sources->second)
            {
                if (overshoot && source.tile && source.tile != node.tile &&
                    overshoot->rejects(target.coord, at, source.tile->coord, corridor_target))
                {
                    depth.grounding_excluded_by_overshoot = true;
                    continue;
                }
                self(self, {source.tile, fpga::CB_NODE_LOCAL, source.local}, id);
            }
    };
    // Record the reachable predecessor graph once without imposing the active path's temporary leases.
    // Called for each mapped input pin and recursively for every distinct typed predecessor.
    pins.for_each_set_bit([&](int pin)
    {
        inspect(inspect, {&target, fpga::CB_NODE_LOCAL, pin}, std::nullopt);
        return !complete;
    });
    depth.grounding_bounds_ready = true;
    if (!complete)
        return;

    // Propagate minimum distances in layers, starting at all possible DST entries.
    for (size_t i = 0; i < reached_dsts.size(); ++i)
    {
        RouteSearchBudget::expired(depth.budget);
        const auto &node = graph[reached_dsts[i]];
        for (const size_t next : node.toward_sink)
            if (graph[next].distance == unreachable)
            {
                graph[next].distance = node.distance + 1;
                reached_dsts.push_back(next);
            }
    }
    depth.distance_to_dst.reserve(numbers.size());
    for (const auto &[node, id] : numbers)
        depth.distance_to_dst.emplace(node, graph[id].distance);
}
// Compute a lower bound for Grounding length using free typed connectivity toward the mapped sink pins.
// Called by visitBackwardTerminals() once per fixed-driver search.

// Log the Tile and typed node at a backward ingress.
// Called by RouteEndpoints::TerminalSearch::enter().
void RouteEndpoints::TerminalSearch::debug_ingress(std::ostream *out, fpga::Tile &tile,
                                            fpga::CBNodeNameType type, int node)
{
    if (out)
        *out << "BACKWARD_INGRESS tile=(" << tile.coord.x << ',' << tile.coord.y
             << ") type=" << static_cast<int>(type) << " node=" << node << '\n';
}

SearchStep RouteEndpoints::TerminalSearch::enter(
    const TypedGroundingPath &path, fpga::Tile &target, BackwardResolveIndex &index,
    std::ostream *decisions, BackwardTakeoffRoute &result, bool &stopped, int pin,
    BackwardRouteDepth *depth) const
{
    if (docking->searchStopped() ||
        remaining_expansions == 0)
    {
        result.expansion_limit_reached = remaining_expansions == 0;
        stopped = true;
        return SearchStep::done;
    }

    --remaining_expansions;
    countRouteSearchExpansion(RouteSearchEngine::backward_join);
    const auto &current = path.node;
    if (path.parent)
        debug_ingress(decisions, *current.tile, current.type, current.node);
    if (current.type != fpga::CB_NODE_DST)
        return SearchStep::expand;

    const auto at = current.tile->coord;
    const auto incoming = resolveBackwardSources(index, {at.x, at.y, current.node}, true);
    if ((!depth || depth->ingress_has_work(*current.tile, current.node)) &&
        ((incoming && !incoming->empty()) || current.tile->incoming_dst_nodes.testBit(current.node)))
    {
        // The same Tile-distance bound used by the trace can rule out an external
        // ingress before we build its suffix and temporarily lease its nodes.
        const size_t grounding_fragments = path.size - 1;
        const bool fits_step = !depth || current.tile == &target ||
            (grounding_fragments < depth->fragments &&
             depth->within_driver_hops(*current.tile, depth->fragments - grounding_fragments));
        if (fits_step)
        {
            BackwardTerminalIngress ingress{current.tile, current.node, pin};
            ingress.nodes.reserve(path.size);
            ingress.suffix.reserve(path.size);
            appendNodes(path, ingress.nodes);
            appendSuffix(path, target, pin, ingress.suffix);
            if (docking->visitLeasedIngress(ingress, target, visitor))
                return SearchStep::done;
        }
        else
            depth->cutoff = true;
    }

    // Offer a marked DST only for an exact source landing.
    return current.tile->cb.dst_deadend.nodes.testBit(current.node)
               ? SearchStep::stop : SearchStep::expand;
}
// Offer a physical DST ingress within the current STEP and charge typed search work.
// Called by RouteEndpoints::TerminalSearch::run().

// Search typed Grounding with live reservations and the free physical entry mask.
// Called by RouteEndpoints::visitBackwardTerminals().
bool RouteEndpoints::TerminalSearch::run(
    fpga::Tile &target, BackwardResolveIndex &index, std::ostream *decisions,
    BackwardTakeoffRoute &result, bool &stopped, int pin, fpga::Coord corridor_target,
    const RouteOvershoot *overshoot, const NodeMask &physical_joints,
    absl::FunctionRef<bool()> external_ingress_possible, BackwardRouteDepth *depth) const
{
    if (target.isPinNodeLeased(pin))
        return false;
    // Keep room in the shared trace allowance to prove an occupied Grounding.
    size_t remaining_ingress_expansions =
        route_detail::full_search_states_per_hop * searchHopLimit(fpga::ROUTE_DIAGNOSTIC_RADIUS);
    const auto enter_path = [&](const TypedGroundingPath &path)
    {
        if (remaining_ingress_expansions == 0)
            return SearchStep::done;
        --remaining_ingress_expansions;
        return enter(path, target, index, decisions, result, stopped, pin, depth);
    };
    std::optional<bool> has_external_ingress;
    const auto can_follow = [&](const TypedGroundingPath &path, const BackwardTerminalNode &node)
    {
        if (node.tile == &target && !reachable_from_ingress[node.type].testBit(node.node))
            return false;
        if (node.type == fpga::CB_NODE_JOINT &&
            (node.tile == &target ? reserved_terminal_joints.testBit(node.node)
                                  : fpga::packedInputJointReservations(*node.tile).testBit(node.node)))
            return false;
        if (node.type == fpga::CB_NODE_DST && node.tile == &target &&
            triedCompactPath(node.node, path, target, pin))
            return false;
        if (!available(node, target, pin))
        {
            retainTypedDiagnostic(path, &node, target, pin, result);
            return false;
        }

        if (overshoot && node.tile != path.node.tile &&
            overshoot->rejects(target.coord, path.node.tile->coord, node.tile->coord, corridor_target))
            return false;
        if (path.node.tile == &target && node.tile != &target)
        {
            if (!has_external_ingress)
                has_external_ingress = external_ingress_possible();
            return *has_external_ingress;
        }

        return true;
    };
    // Follow free predecessors and rule out disconnected external LOCAL chains.
    // Called by fastSearch() for each typed Grounding edge.
    const auto exhausted = [&](const TypedGroundingPath &path)
    {
        retainTypedDiagnostic(path, nullptr, target, pin, result);
    };
    const auto stop_learning = [&]
    {
        return docking->searchStopped() || remaining_ingress_expansions == 0 ||
               remaining_expansions == 0;
    };
    // The index radius bounds topology lookup. The trace corridor bounds each resolved LOCAL link.
    // Start the angle-guided trace only after Grounding reaches an eligible incoming DST.
    const TypedGroundingSearch search{
        .target = target.coord,
        .radius = index.radius,
        .incoming = &index,
        .enter = enter_path,
        .available = can_follow,
        .exhausted = exhausted,
        .stopped = stop_learning,
        .root_reserved_joints = &reserved_terminal_joints,
        .dst_callback_runs_nested_search = true,
        .physical_target_joints = physical_joints != NodeMask{} ? &physical_joints : nullptr,
        .depth = depth,
    };
    const bool joined = fastSearch(search, {{&target, fpga::CB_NODE_LOCAL, pin}, nullptr});
    if (!joined && result.success)
    {
        result.success = false;
        result.fragments.clear();
    }
    return joined;
}
// Trace typed Grounding and use external LOCAL links if a physical arrival may be reachable.
// Called by RouteEndpoints::visitBackwardTerminals() after the compact entries.

// Present the caller's explicit driver view only at the RouteEndpoints boundary.
// Called by RouteEndpoints::visitLeasedIngress().
// Every saved state belongs to a different Tile whose leases must be installed.
RouteEndpoints::DriverStateScope::DriverStateScope(const RouteEndpoints &docking)
{
    if (docking.driver_state)
        for (const auto &[tile, state] : *docking.driver_state)
            if (tile)
            {
                const auto &live = tile->cb;
                saved.push_back({tile, live, {
                    live.src_busy.nodes & ~state.src_busy.nodes,
                    live.dst_busy.nodes & ~state.dst_busy.nodes,
                    live.local_busy.nodes & ~state.local_busy.nodes,
                    live.joint_busy.nodes & ~state.joint_busy.nodes}});
                tile->cb.restoreLeases(state);
            }

}

// Restore the saved driver Tile leases in reverse order.
// Called on scope exit in RouteEndpoints::visitLeasedIngress().
// Restore operations follow the reverse order of the saved Tile states.
RouteEndpoints::DriverStateScope::~DriverStateScope()
{
    release();
}

void RouteEndpoints::DriverStateScope::release()
{
    if (!active)
        return;
    for (auto at = saved.rbegin(); at != saved.rend(); ++at)
        at->tile->cb.restoreLeases(at->live);
    active = false;
}
// Suspend the explicit occupancy projection while real routing inspects live leases.
// Called by visitLeasedIngress() and the DriverStateScope destructor.
// Each restored snapshot belongs to a separate Crossbar.

void RouteEndpoints::DriverStateScope::reapply()
{
    for (auto &[tile, live, released] : saved)
    {
        live = tile->cb;
        tile->cb.src_busy.nodes &= ~released[0];
        tile->cb.dst_busy.nodes &= ~released[1];
        tile->cb.local_busy.nodes &= ~released[2];
        tile->cb.joint_busy.nodes &= ~released[3];
    }
    active = true;
}
// Reapply the lease releases in a driver projection over current live occupancy.
// Called by visitLeasedIngress() after a rejected driver candidate.
// Each projected Crossbar has an independent live snapshot that must be recovered on exit.

// Access the exact typed occupancy bit used by an ingress path.
// Called by RouteEndpoints::TerminalLeaseScope::~TerminalLeaseScope(), RouteEndpoints::visitLeasedIngress() and ForwardJoinSearch::next().
NodeMask &RouteEndpoints::terminalMask(fpga::Tile &tile, fpga::CBNodeNameType type)
{
    return terminalMask(tile.cb, type);
}

// Access a typed node mask in a caller-supplied occupancy view.
// Called by terminalMask() and RouteDesign::routeOutTry().
NodeMask &RouteEndpoints::terminalMask(fpga::CBState &state, fpga::CBNodeNameType type)
{
    switch (type)
    {
    case fpga::CB_NODE_LOCAL:
        return state.local_busy.nodes;
    case fpga::CB_NODE_JOINT:
        return state.joint_busy.nodes;
    case fpga::CB_NODE_DST:
        return state.dst_busy.nodes;
    default:
        return state.src_busy.nodes;
    }

}

// Release the terminal nodes claimed by this scope.
// Called on scope exit in RouteEndpoints::visitLeasedIngress().
// Each lease refers to a specific Tile, node type and bit.
RouteEndpoints::TerminalLeaseScope::~TerminalLeaseScope()
{
    release();
}

void RouteEndpoints::TerminalLeaseScope::release()
{
    if (leased)
        for (const auto &node : nodes)
            terminalMask(*node.tile, node.type).clearBit(node.node);
    leased = false;
}
// Release the temporary leases of one backward Grounding path.
// Called by visitLeasedIngress() and the TerminalLeaseScope destructor.
// Each ingress node belongs to an individual Tile and occupancy mask.

// Lease only the selected ingress nodes; the recursive trace leases each hop.
// Called by RouteEndpoints::TerminalSearch::enter(), RouteEndpoints::visitBackwardTerminals() and TraceRouteBackward::run().
// Each ingress node has its own lease mask and must be checked before the branch is claimed.
bool RouteEndpoints::visitLeasedIngress(
    const BackwardTerminalIngress &ingress, fpga::Tile &target,
    const std::function<bool(const BackwardTerminalIngress &)> &visitor) const
{
    DriverStateScope view(*this);
    if (ingress.tile->incoming_dst_nodes != NodeMask{} &&
        !ingress.tile->incoming_dst_nodes.testBit(ingress.dst))
        return false;
    for (const auto &node : ingress.nodes)
    {
        if (terminalMask(*node.tile, node.type).testBit(node.node))
            return false;
        if (node.type == fpga::CB_NODE_LOCAL &&
            (node.tile->isPinNodeLeased(node.node) ||
             ((node.tile != &target || node.node != ingress.pin) &&
              inputLocalReserved(*node.tile, node.node))))
            return false;
    }

    TerminalLeaseScope leases{ingress.nodes};
    for (const auto &node : ingress.nodes)
        terminalMask(*node.tile, node.type).setBit(node.node);
    leases.leased = true;
    if (!commit_reached_driver)
        return visitor(ingress);

    const auto release = [&]
    {
        leases.release();
        view.release();
    };
    // Expose the live occupancy behind the temporary Grounding and driver projection.
    // Called by TracePathLeases before approving a reached placement.
    const auto reacquire = [&]
    {
        view.reapply();
        if (std::ranges::any_of(ingress.nodes, [&](const auto &node)
        {
            return terminalMask(*node.tile, node.type).testBit(node.node);
        }))
            return false;
        for (const auto &node : ingress.nodes)
            terminalMask(*node.tile, node.type).setBit(node.node);
        leases.leased = true;
        return true;
    };
    // Recover the projected Grounding if its nodes are still available after the rejected placement.
    // Called by TracePathLeases.
    // Each node in this typed ingress has a separate lease.
    TracePathLeases scope{nullptr, release, reacquire};
    auto scoped_ingress = ingress;
    scoped_ingress.trace_leases = &scope;
    return visitor(scoped_ingress);
}

// Describe one compact DST-to-LOCAL connection and the nodes it must lease.
// Called by RouteEndpoints::visitBackwardTerminals() and visitTrunkGrounding().
BackwardTerminalIngress RouteEndpoints::compactIngress(
    fpga::Tile &tile, int pin, const fpga::CBType::TerminalEntry &entry)
{
    BackwardTerminalIngress ingress{&tile, entry.dst, pin};
    ingress.nodes.push_back({&tile, fpga::CB_NODE_DST, entry.dst});
    ingress.nodes.push_back({&tile, fpga::CB_NODE_LOCAL, pin});
    if (entry.joint >= 0)
        ingress.nodes.push_back({&tile, fpga::CB_NODE_JOINT, entry.joint});
    if (entry.joint2 >= 0)
        ingress.nodes.push_back({&tile, fpga::CB_NODE_JOINT, entry.joint2});
    const auto suffix = terminalWires(tile, pin, entry);
    ingress.suffix.assign(suffix.begin(), suffix.end());
    ingress.suffix.back().setPinDirection(fpga::TILE_PIN_INPUT);
    return ingress;
}

static std::array<NodeMask, fpga::CB_NODE_DST + 1>
terminalNodesReachableFromIngress(fpga::Tile &target, const NodeMask &pins,
                                  BackwardResolveIndex &index, const RouteEndpoints &endpoints,
                                  const NodeMask &reserved_terminal_joints, NodeMask &physical_pins,
                                  NodeMask &physical_joints,
                                  std::array<NodeMask, fpga::CB_NODE_DST + 1> &physical_blockers)
{
    using namespace fpga;
    auto &crossbar = *target.cb_type;
    crossbar.ensureDerivedMasks();
    const auto &state = endpoints.driverState(target);
    std::array<NodeMask, CB_NODE_DST + 1> blocked;
    blocked[CB_NODE_LOCAL] = state.local_busy.nodes | target.pin_state.leased_nodes;
    for (const auto &reservation : target.input_local_reservations)
        if (!pins.testBit(reservation.first))
            blocked[CB_NODE_LOCAL].setBit(reservation.first);
    blocked[CB_NODE_JOINT] = state.joint_busy.nodes | reserved_terminal_joints;
    blocked[CB_NODE_SRC] = state.src_busy.nodes;
    blocked[CB_NODE_DST] = state.dst_busy.nodes;
    std::array<NodeMask, CB_NODE_DST + 1> reachable;
    bool scanning_physical_entries = true;
    const auto mark = [&](auto &visit, CBNodeNameType type, int node) -> void
    {
        auto &nodes = reachable[type];
        if (nodes.testBit(node))
            return;
        if (blocked[type].testBit(node))
        {
            if (scanning_physical_entries)
                physical_blockers[type].setBit(node);
            return;
        }
        nodes.setBit(node);
        CrossbarTraversal::visitSuccessors(crossbar, type, node,
            [&](CBNodeNameType next_type, int next_node)
            {
                visit(visit, next_type, next_node);
                return false;
            });
    };
    auto free_dsts = crossbar.valid_dst_nodes & ~blocked[CB_NODE_DST];
    const bool has_incoming_mask = target.incoming_dst_nodes != NodeMask{};
    if (has_incoming_mask)
        free_dsts &= target.incoming_dst_nodes;
    free_dsts.for_each_set_bit([&](int dst)
    {
        if (has_incoming_mask)
            mark(mark, CB_NODE_DST, dst);
        else if (const auto sources = resolveBackwardSources(index,
                     {target.coord.x, target.coord.y, dst}, true);
                 sources && !sources->empty())
            mark(mark, CB_NODE_DST, dst);
        return false;
    });
    physical_pins = pins & reachable[CB_NODE_LOCAL];
    physical_joints = reachable[CB_NODE_JOINT];
    scanning_physical_entries = false;
    const auto &incoming = index.incomingLocals();
    if (!incoming.empty())
    {
        // Find dedicated arrivals on the mapped pins and their Crossbar predecessors.
        std::array<NodeMask, CB_NODE_DST + 1> inspected;
        const auto at = target.coord;
        const auto inspect = [&](auto &visit, CBNodeNameType type, int node) -> void
        {
            auto &nodes = inspected[type];
            if (nodes.testBit(node))
                return;
            nodes.setBit(node);
            const auto sources = incoming.find({at.x, at.y, type, node});
            if (sources != incoming.end())
            {
                mark(mark, type, node);
                // A resolved LOCAL link can also connect two nodes in this Tile.
                for (const auto &source : sources->second)
                    if (source.tile == &target)
                    {
                        mark(mark, CB_NODE_LOCAL, source.local);
                        visit(visit, CB_NODE_LOCAL, source.local);
                    }
            }
            CrossbarTraversal::predecessors(crossbar, type, node,
                [&](CBNodeNameType previous_type, int previous_node)
                {
                    visit(visit, previous_type, previous_node);
                    return false;
                });
        };
        pins.for_each_set_bit([&](int pin)
        {
            inspect(inspect, CB_NODE_LOCAL, pin);
            return false;
        });
    }
    return reachable;
}
// Find free typed nodes and blockers, retaining the pin and JOINT masks from physical DSTs.
// Called by RouteEndpoints::visitBackwardTerminals() for noncompact ingress.

static void retainBlockedPhysicalIngress(
    const RouteEndpoints::TerminalSearch &search, fpga::Tile &target, NodeMask pins,
    const std::array<NodeMask, fpga::CB_NODE_DST + 1> &physical_blockers,
    BackwardTakeoffRoute &result)
{
    using namespace fpga;
    if (pins == NodeMask{} ||
        std::ranges::none_of(physical_blockers, [](const NodeMask &mask) { return mask != NodeMask{}; }))
        return;
    const auto stopped = [&] { return search.docking->searchStopped() || search.remaining_expansions == 0; };
    visitSearchNodes(*target.cb_type, CB_NODE_LOCAL, pins, [&](int pin)
    {
        if (stopped())
            return true;
        if (!search.available({&target, CB_NODE_LOCAL, pin}, target, pin))
            return false;

        std::array<NodeMask, CB_NODE_DST + 1> inspected;
        const auto enter = [&](const TypedGroundingPath &path)
        {
            if (path.parent && physical_blockers[path.node.type].testBit(path.node.node))
            {
                search.retainTypedDiagnostic(*path.parent, &path.node, target, pin, result);
                return SearchStep::stop;
            }
            if (stopped())
                return SearchStep::done;
            auto &seen = inspected[path.node.type];
            if (seen.testBit(path.node.node))
                return SearchStep::stop;
            seen.setBit(path.node.node);
            --search.remaining_expansions;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
            return SearchStep::expand;
        };
        // Report reachable blockers without tracing any physical predecessor.
        // Called by fastSearch() for each distinct node in the sink Crossbar.

        const auto available = [&](const TypedGroundingPath &, const BackwardTerminalNode &node)
        {
            return physical_blockers[node.type].testBit(node.node) ||
                ((node.type != CB_NODE_JOINT || !search.reserved_terminal_joints.testBit(node.node)) &&
                 search.available(node, target, pin));
        };
        // Follow free predecessors up to the physical ingress blockers.
        // Called by fastSearch() while reconstructing the diagnostic suffix.

        const TypedGroundingSearch diagnostic{
            .target = target.coord,
            .radius = 0,
            .incoming = nullptr,
            .enter = enter,
            .available = available,
            .exhausted = [](const TypedGroundingPath &) {},
            .stopped = stopped,
            .check_joint_deadends = false,
        };
        fastSearch(diagnostic, {{&target, CB_NODE_LOCAL, pin}, nullptr});
        return !result.diagnostic_fragments.empty();
    });
}
// Reconstruct a diagnostic suffix to a blocker already reached by physical ingress.
// Called by RouteEndpoints::visitBackwardTerminals() after free entries fail.

static bool localIngressMayReachJump(const RouteEndpoints::TerminalSearch &search,
    fpga::Tile &target, int pin, BackwardResolveIndex &index, fpga::Coord corridor_target,
    const RouteOvershoot *overshoot, bool &excluded_local_predecessor,
    bool require_external_link = false)
{
    using namespace fpga;
    // Use the allowance on distinct nodes before enumerating paths through them.
    // Leave a short trace available when the component does have a physical ingress.
    const size_t trace_reserve = std::min(route_detail::fixed_trace_budget / 2,
                                         search.remaining_expansions / 2);
    size_t work_left = std::min(route_detail::full_search_states_per_hop,
                                search.remaining_expansions - trace_reserve);
    std::array<absl::flat_hash_set<BackwardLocalKey, BackwardLocalKeyHash>, 2> visited;
    const auto &incoming = index.incomingLocals();
    const auto walk = [&](const auto &self, Tile &tile, CBNodeNameType type, int node,
                          bool used_external_link) -> bool
    {
        if ((&tile == &target && !search.reachable_from_ingress[type].testBit(node)) ||
            (type == CB_NODE_JOINT && (&tile == &target ? search.reserved_terminal_joints.testBit(node)
                : fpga::packedInputJointReservations(tile).testBit(node))) ||
            !search.available({&tile, type, node}, target, pin) ||
            !visited[used_external_link].insert({tile.coord.x, tile.coord.y, type, node}).second)
            return false;
        if (!work_left || !routeSearchHasStackRoom() || search.docking->searchStopped())
            return true;
        --work_left;
        --search.remaining_expansions;
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        if (type == CB_NODE_DST && (used_external_link || !require_external_link))
        {
            if (tile.incoming_dst_nodes.testBit(node))
                return true;
            if (tile.incoming_dst_nodes == NodeMask{})
                if (const auto sources = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, node}, true);
                    sources && !sources->empty())
                    return true;
        }
        if (CrossbarTraversal::predecessors(*tile.cb_type, type, node,
                [&](CBNodeNameType previous, int number)
                { return self(self, tile, previous, number, used_external_link); }))
            return true;
        const auto sources = incoming.find({tile.coord.x, tile.coord.y, type, node});
        return sources != incoming.end() && std::ranges::any_of(sources->second, [&](const auto &source)
        {
            if (!source.tile || !source.tile->cb_type ||
                !withinSearchWindow(source.tile->coord, target.coord, index.radius))
                return false;
            if (overshoot && source.tile != &tile &&
                overshoot->rejects(target.coord, tile.coord, source.tile->coord, corridor_target))
            {
                excluded_local_predecessor = true;
                return false;
            }
            return self(self, *source.tile, CB_NODE_LOCAL, source.local,
                        used_external_link || (require_external_link && source.tile != &tile));
        });
    };
    // Visit distinct available nodes and check for a physical DST beyond the dedicated links.
    // Called for the mapped input and recursively for typed predecessors of the current node.
    return walk(walk, target, CB_NODE_LOCAL, pin, false);
}
// Check typed predecessors for a physical arrival, optionally requiring an external LOCAL link.
// Called by RouteEndpoints::visitBackwardTerminals() before enumerating dedicated LOCAL Grounding paths.

void RouteEndpoints::visitBackwardTerminals(
    fpga::Tile &target, NodeMask pins, fpga::Coord source_hint,
    BackwardResolveIndex &index, std::ostream *decisions,
    BackwardTakeoffRoute &result, bool &stopped, size_t &remaining_expansions,
    const NodeMask &reserved_terminal_joints,
    const std::function<bool(const BackwardTerminalIngress &)> &visitor,
    const RouteOvershoot *overshoot,
    std::optional<fpga::Coord> fixed_driver_position, BackwardRouteDepth *depth) const
{
    const auto *direction_masks = index.incomingDirections(target);
    bool may_have_ingress = false;
    bool excluded_local_predecessor = false;
    const auto visit_compact = [&](const BackwardTerminalIngress &ingress)
    {
        may_have_ingress = true;
        return visitor(ingress);
    };
    // Remember that a compact ingress reached the physical trace.
    // Passed to visitLeasedIngress() for each usable compact entry.
    visitSearchNodes(*target.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
    {
        if (target.isPinNodeLeased(pin))
            return false;
        const auto &entries = localSearchEntries(*target.cb_type, pin);
        NodeMask available;
        const auto &state = driverState(target);
        for (const auto &entry : entries)
            if (terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2,
                                                  reserved_terminal_joints) &&
                canUseLocalInput(state, entry.dst, pin, {entry.joint, entry.joint2}))
                available.setBit(entry.dst);

        // A numerically low ingress DST may send the trace away from the driver.
        // Rank the physical predecessor directions just as for a transit DST.
        BackwardDstCursor cursor;
        for (int dst; (dst = fastSearch(*target.cb_type, direction_masks, source_hint - target.coord,
                                       cursor, available)) >= 0;)
        {
            const auto incoming = resolveBackwardSources(
                index, {target.coord.x, target.coord.y, dst}, true);
            if ((!incoming || incoming->empty()) &&
                !target.incoming_dst_nodes.testBit(dst))
                continue;

            const auto [first, end] = std::ranges::equal_range(
                entries, static_cast<uint16_t>(dst), {},
                &fpga::CBType::TerminalEntry::dst);
            for (auto entry = first; entry != end; ++entry)
            {
                // The compact path already connects this physical DST to the
                // input. Its JOINT mark can predate release of a predecessor.
                if (!terminalEntryAvoidsReservedJoints(entry->joint, entry->joint2,
                                                       reserved_terminal_joints))
                    continue;
                auto ingress = compactIngress(target, pin, *entry);
                if (visitLeasedIngress(ingress, target, visit_compact))
                    return true;
            }

        }

        return false;
    });

    if (result.success || stopped)
        return;

    NodeMask physical_pins, physical_joints;
    std::array<NodeMask, fpga::CB_NODE_DST + 1> physical_blockers;
    const auto reachable = terminalNodesReachableFromIngress(target, pins, index, *this,
        reserved_terminal_joints, physical_pins, physical_joints, physical_blockers);
    TerminalSearch typed_walk{this, visitor, remaining_expansions, reserved_terminal_joints, reachable};
    const fpga::Coord corridor_target = fixed_driver_position.value_or(source_hint);
    if (depth && !depth->first_pass && !depth->grounding_bounds_ready)
        typed_walk.buildDepthBounds(target, pins, index, overshoot, corridor_target, *depth);
    if (depth)
        excluded_local_predecessor |= depth->grounding_excluded_by_overshoot;
    visitSearchNodes(*target.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
    {
        if (depth)
        {
            const auto &bounds = depth->distance_to_dst;
            const auto minimum = bounds.find({&target, fpga::CB_NODE_LOCAL, pin});
            if (minimum != bounds.end())
            {
                if (minimum->second == std::numeric_limits<size_t>::max())
                    return false;
                if (minimum->second >= depth->fragments)
                {
                    depth->cutoff = true;
                    return false;
                }
            }
        }
        const bool same_tile_ingress = physical_pins.testBit(pin);
        if (!reachable[fpga::CB_NODE_LOCAL].testBit(pin) ||
            (!same_tile_ingress && !localIngressMayReachJump(typed_walk, target, pin, index,
                corridor_target, overshoot, excluded_local_predecessor)))
            return false;
        const auto external_ingress_possible = [&]
        {
            return !same_tile_ingress || localIngressMayReachJump(typed_walk, target, pin, index,
                corridor_target, overshoot, excluded_local_predecessor, true);
        };
        // Check external Grounding when a same-Tile arrival can coexist with disconnected LOCAL links.
        // Called by TerminalSearch::run() at the first eligible external predecessor.
        may_have_ingress = true;
        return typed_walk.run(target, index, decisions, result, stopped, pin, corridor_target,
                              overshoot, physical_joints, external_ingress_possible, depth);
    });
    result.free_terminal_ingress_disconnected =
        !excluded_local_predecessor && !may_have_ingress && !(depth && depth->cutoff) && !searchStopped();
    if (!result.success && !stopped && result.diagnostic_fragments.empty())
        retainBlockedPhysicalIngress(typed_walk, target, pins & ~reachable[fpga::CB_NODE_LOCAL],
                                     physical_blockers, result);
}
// Try live compact and typed entries and report a disconnection when the corridor omitted no LOCAL predecessor.
// Called by TraceRouteBackward::run(), moveTrunkSink() and RouteDesign::routeFanoutConnection().

// Visit the exact incoming physical arcs used by reverse tracing.
// Called by RouteEndpoints::TerminalSearch::enter() and RouteDesign::repairTaskGapsImpl(), with calls in
// 6.1_close_nearby_gap.cpp, backwards_resolve.cpp and source_candidate_inputs.cpp.
void visitBackwardPhysicalSources(
    BackwardResolveIndex &index, fpga::Coord at, fpga::CBNodeNameType type,
    int node, const VisitIncomingSource &visit)
{
    if (type == fpga::CB_NODE_DST)
    {
        if (const auto sources =
                resolveBackwardSources(index, {at.x, at.y, node}, true))
            visitSearchRange(0, sources->size(), [&](size_t at)
            {
                const auto &source = (*sources)[at];
                if (source.tile)
                    visit(source.tile->coord, fpga::CB_NODE_SRC, source.src);
                return false;
            });
    }

    const auto &locals = index.incomingLocals();
    const auto sources = locals.find({at.x, at.y, type, node});
    if (sources != locals.end())
        visitSearchRange(0, sources->second.size(), [&](size_t at)
        {
            const auto &source = sources->second[at];
            if (source.tile)
                visit(source.tile->coord, fpga::CB_NODE_LOCAL, source.local);
            return false;
        });
}

} // namespace pnr
