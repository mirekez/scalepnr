#include "Docking.h"
#include "FastSearch.h"
#include "RouteDiagnostic.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "InputRepairBudget.h"
#include "RouteRepair.h"
#include "RouteSearchBudget.h"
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
struct DockingPathLink
{
    T value;
    const DockingPathLink *parent;
    size_t size = parent ? parent->size + 1 : 1;

    // Append the parent chain first so the emitted wires follow route order.
    // Called by DockingPathLink::appendInOrder(), DriverDockingSearch::next(), searchDockingLocalPath().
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

struct DockingOptions
{
    int max_depth = 5;
    int radius = fpga::FULL_SEARCH_RADIUS;
    bool trace_backward_attempts = false;
    NodeMask reserved_terminal_joints{};
    BackwardResolveIndex *prebuilt_backward_index = nullptr;
    bool source_local = false;
    bool allow_takeoff_preemption = false;
    size_t *expansions_left = nullptr;
    RouteSearchBudget *net_budget = nullptr;

    // Stop Docking when a local, input Repair or net-attempt budget expires.
    // Called by DockingOptions::expand(), dockGroundingFromSink() and visitTypedGroundingEntries().
    bool stopped() const
    {
        return (expansions_left && *expansions_left == 0) ||
               InputRepairBudget::stopped() || RouteSearchBudget::expired(net_budget);
    }

    // Charge one Docking expansion against the active repair and search budgets.
    // Called by dockGroundingFromSink() and visitTypedGroundingEntries().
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
// Used by driver Docking and the typed Grounding walk to exclude its active path.
struct DockingNodeLease
{
    NodeMask &occupied;
    int node;
    bool was_busy;

    // Claim the node while preserving the existing owner of an approved occupied Takeoff.
    // Called by DriverDockingSearch::next(), DriverDockingSearch::visitBlockedJumps() and visitTypedGroundingEntries().
    DockingNodeLease(NodeMask &occupied, int node)
        : occupied(occupied), node(node), was_busy(occupied.testBit(node))
    {
        occupied.setBit(node);
    }

    // Release only a lease added by this branch.
    // Called on scope exit in DriverDockingSearch::next(), DriverDockingSearch::visitBlockedJumps() and visitTypedGroundingEntries().
    ~DockingNodeLease()
    {
        if (!was_busy)
            occupied.clearBit(node);
    }

};

fpga::Wire typedDockingEdge(const BackwardTerminalNode &from,
                            const BackwardTerminalNode &to);

// One landing and the edge toward the sink, owned by the current call.
struct DockingHop
{
    fpga::Tile *tile;
    int dst;
    fpga::InternedString dst_wire;
    const DockingHop *toward_terminal = nullptr;
    fpga::Wire edge_to_terminal;
    std::span<const fpga::Wire> internal_edges;
    int depth = 0;
    const TypedGroundingPath *terminal_chain = nullptr;

    // Emit the accepted CB hops and the exact arcs into the mapped sink pin.
    // Called by DockingHop::suffix() and routeBackwardToTakeoff().
    // Each link describes a distinct programmable arc in route order.
    void appendSuffix(std::vector<fpga::Wire> &path) const
    {
        for (auto *hop = this; hop; hop = hop->toward_terminal)
        {
            for (auto *link = hop->terminal_chain; link && link->parent; link = link->parent)
                path.push_back(typedDockingEdge(link->node, link->parent->node));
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

    // Materialize the Docking suffix and mark its physical arrivals.
    // Called by dockGroundingFromSink() and routeBackwardToTakeoff().
    std::vector<fpga::Wire> suffix() const
    {
        std::vector<fpga::Wire> path;
        appendSuffix(path);
        markGraphArrivals(path);
        return path;
    }
};

// Index the stack-owned node masks for Tiles on one backward Docking path.
// Used by dockGroundingFromSink() and routeBackwardToTakeoff().
class BackwardDockingPath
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
    // Called by the backward Docking anchor, nearby, and physical hop searches.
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
        BackwardDockingPath &path;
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
        // Called at backward Docking roots, compact transits, and typed bridge entries.
        TileScope(BackwardDockingPath &path, fpga::Tile &tile) : path(path), tile(tile)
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
        // Called when a backward Docking TileScope leaves its recursive frame.
        ~TileScope()
        {
            if (masks.index() != 0)
                path.active.erase(&tile);
        }
    };

    class NodeMark
    {
        BackwardDockingPath &path;
        Node key;
        __uint128_t *bits = nullptr;
        __uint128_t bit = 0;
        bool marked;

    public:
        // Mark a typed node in its Tile's existing scope, rejecting repeats.
        // Called at backward Docking roots, compact transits, and typed bridge steps.
        NodeMark(BackwardDockingPath &path, fpga::Tile &tile,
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
        // Called by the typed backward Docking bridge search.
        explicit operator bool() const { return marked; }

        // Remove only the bit inserted by this frame, so sibling paths can use it.
        // Called when a backward Docking NodeMark leaves its recursive frame.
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
// Called by Docking::compactIngress(), dockGroundingFromSink() and routeBackwardToTakeoff().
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

// Encode a directed transition between two typed Docking nodes as a wire.
// Called by DriverDockingSearch::next(), DriverDockingSearch::visitJumps(), routeBackwardToTakeoff() and visitTypedGroundingEntries().
fpga::Wire typedDockingEdge(const BackwardTerminalNode &from,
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

// Build the numeric hop needed to walk a backward Docking path.
// Called by dockGroundingFromSink() and routeBackwardToTakeoff().
fpga::Wire dockingEdge(const BackwardSource &source, const DockingHop &landing,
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

// Describe the occupied bridge on a Docking edge for later preemption.
// Called by dockGroundingFromSink().
DockingBridgeBlocker dockingBlocker(const fpga::Wire &edge,
                                     const fpga::CBState &state,
                                     bool allow_existing_dst)
{
    DockingBridgeBlocker blocker;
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
// Called by dockGroundingFromSink() and freeAnchorLandings().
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

using AnchorLandings = absl::flat_hash_map<const fpga::Tile *, NodeMask>;

bool hasFreeDstDepartureSrc(fpga::Tile &tile, int dst)
{
    auto &crossbar = *tile.cb_type;
    const auto &busy_sources = tile.cb.src_busy.nodes;
    if ((crossbar.dst_src.get(dst).nodes & ~busy_sources) != NodeMask{})
        return true;
    if ((crossbar.dst_joint.get(dst).nodes & ~tile.cb.joint_busy.nodes) == NodeMask{})
        return false;
    return std::ranges::any_of(crossbar.dst_by_src.values, [&](const auto &row)
    {
        const auto &[src, landings] = row;
        if (landings.empty() || busy_sources.testBit(src))
            return false;
        int first_joint = -1;
        return selectGroundingJoint(tile, fpga::CB_NODE_DST, dst, src,
                                    first_joint, false) != -2;
    });
}
// Check whether an anchor DST can reach any free SRC through its live Crossbar.
// Called by dockGroundingFromSink() before starting a reverse approach.
// Each resolved SRC can accept a different bridge through the available JOINTs.

// Collect the free physical landing DSTs of the exact anchor, grouped by Tile.
// Called by dockGroundingFromSink().
// SRCs can resolve to multiple Tiles and DSTs, so each physical mapping needs its own check.
AnchorLandings freeAnchorLandings(fpga::Tile &tile, fpga::CBNodeNameType kind, int node)
{
    AnchorLandings landings;
    for (const auto &[src, jumps] : tile.cb_type->dst_by_src.values)
    {
        if (jumps.empty() || tile.cb.src_busy.nodes.testBit(src))
            continue;
        int joint2 = -1;
        if (selectGroundingJoint(tile, kind, node, src, joint2, false) == -2)
            continue;
        fpga::Device::JumpTargetCursor cursor;
        fpga::TileJumpTarget landing;
        while (fpga::Device::current().nextJumpTarget(tile, src, cursor, landing))
        {
            if (!landing.tile->cb.dst_busy.nodes.testBit(landing.dst_node))
                landings[landing.tile].setBit(landing.dst_node);
        }

    }

    return landings;
}

// Hold typed transit nodes while their accepted path is tested for a physical join.
// Called by visitTypedGroundingEntries() and recursively by visitWithGroundingLeases().
bool visitWithGroundingLeases(const TypedGroundingPath &path,
                              absl::FunctionRef<bool()> visit)
{
    if (!path.parent)
        return visit();
    auto &mask = Docking::terminalMask(*path.node.tile, path.node.type);
    const DockingNodeLease lease{mask, path.node.node};
    return visitWithGroundingLeases(*path.parent, visit);
}

bool visitTypedGroundingEntries(fpga::Tile &tile, int pin,
                                const DockingOptions &options, int &backward_pop_count,
                                absl::FunctionRef<bool(const DockingHop &)> visit,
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
            const DockingHop arrival{node.tile, node.node, dstName(*node.tile, node.node),
                nullptr, {}, std::span<const Wire>{&endpoint, 1}, 0, &path};
            return visitWithGroundingLeases(*first, [&] { return visit(arrival); })
                       ? SearchStep::done : SearchStep::stop;
        }

        if (path.parent)
        {
            if (!options.expand())
                return SearchStep::done;
            ++backward_pop_count;
            countRouteSearchExpansion(RouteSearchEngine::docking_backward);
        }

        return SearchStep::expand;
    };
    const auto available = [&](const TypedGroundingPath &, const BackwardTerminalNode &node)
    {
        auto &owner = *node.tile;
        if (node.type == CB_NODE_DST)
            return true;
        if (Docking::terminalMask(owner, node.type).testBit(node.node))
            return false;
        if (node.type == CB_NODE_LOCAL)
            return !owner.isPinNodeLeased(node.node) && !inputLocalReserved(owner, node.node);
        if (node.type == CB_NODE_JOINT)
            return !(node.tile == &tile ? options.reserved_terminal_joints
                                       : packedInputJointReservations(owner)).testBit(node.node);
        return node.type == CB_NODE_SRC;
    };
    const auto stopped = [&] { return options.stopped(); };
    const TypedGroundingSearch search{tile.coord, exact_arrivals ? 0 : options.radius,
        options.prebuilt_backward_index,
        enter, available, [](const TypedGroundingPath &) {}, false, false, stopped,
        &options.reserved_terminal_joints, unleased_target_visits, exact_arrivals == nullptr};
    const TypedGroundingPath root{{&tile, CB_NODE_LOCAL, pin}, nullptr};
    return fastSearch(search, root);
}
// Walk live typed arcs to a Grounding entry or an exact mapped landing in the sink Crossbar.
// Called by dockGroundingFromSink() and routeBackwardToTakeoff().

DockingResult dockGroundingFromSink(fpga::Tile &anchor_tile, int anchor_node,
                                const std::string &anchor_wire,
                                fpga::Tile &target_tile, NodeMask pin_nodes,
                                const DockingOptions &options)
{
    DockingResult result;
    if (!anchor_tile.cb_type || !target_tile.cb_type || anchor_node < 0 ||
        pin_nodes == NodeMask{} ||
        !withinSearchWindow(anchor_tile.coord, target_tile.coord, options.radius))
        return result;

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

    BackwardDockingPath active_path;
    auto &index = *options.prebuilt_backward_index;
    const auto sources_for = [&](const fpga::Tile &tile, int dst)
    {
        const auto *sources = resolveBackwardSources(
            index, {tile.coord.x, tile.coord.y, dst}, true);
        result.backward_mapping_scan_count = index.mapping_scan_count;
        result.backward_mapping_reaches_count = index.mapping_reaches_count;
        return sources;
    };
    // Resolve physical predecessors and report shared index work for this DST.
    // Called by the compact, typed and recursive Grounding probes.

    const auto remember = [&](const DockingHop &node, const char *reason)
    {
        if (!options.trace_backward_attempts)
            return;
        const auto *root = &node;
        const auto seed = [&](const auto &self, const DockingHop &hop) -> int
        {
            return hop.toward_terminal ? self(self, *hop.toward_terminal) : hop.dst;
        };

        result.backward_attempts.push_back({seed(seed, *root), reason, node.suffix()});
    };

    const auto same_boundary = [](const DockingBridgeBlocker &a,
                                  const DockingBridgeBlocker &b)
    {
        return a.tile == b.tile && a.dst == b.dst && a.src == b.src &&
               a.joint == b.joint && a.joint2 == b.joint2 &&
               a.landing_tile == b.landing_tile && a.landing_dst == b.landing_dst;
    };

    const auto report_blocker = [&](DockingBridgeBlocker proof)
    {
        const auto recent = recentDockingEntries(result.blocked_bridges);
        const auto old = std::find_if(recent.begin(), recent.end(),
                                      [&](const auto &candidate)
                                      { return same_boundary(proof, candidate); });
        if (old == recent.end())
            result.blocked_bridges.push_back(std::move(proof));
    };

    const auto finish = [&](const DockingHop &node, bool blocked_terminal,
                            const DockingBridgeBlocker *blocker = nullptr)
    {
        auto path = node.suffix();
        if (!combinatorialRouteVisitsValid(path))
            return false;
        remember(node, "meet");
        if (blocker)
        {
            DockingBridgeBlocker proof = *blocker;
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

    const auto admit_from = [&](const DockingHop &node,
                                const BackwardSource &source)
    {
        if (!source.tile || !source.tile->cb_type)
            return false;
        return withinSearchWindow(node.tile->coord, target_tile.coord, options.radius) &&
               withinSearchWindow(source.tile->coord, target_tile.coord, options.radius);
    };

    const auto try_anchor = [&](const DockingHop &node,
                                const std::vector<BackwardSource> &sources,
                                bool blocked_terminal, bool busy_landing = false,
                                bool only_free = false)
    {
        const bool may_preempt = !only_free && options.allow_takeoff_preemption && !blocked_terminal;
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

            const auto kind = options.source_local ? fpga::CB_NODE_LOCAL
                                                   : fpga::CB_NODE_DST;
            int joint2 = -1;
            const int joint = selectGroundingJoint(
                anchor_tile, kind, anchor_node, source.src, joint2, may_preempt);
            if (joint == -2 ||
                (!options.source_local &&
                 active_path.contains(anchor_tile, fpga::CB_NODE_DST, anchor_node)))
                return false;
            const int pos = options.source_local ? ROUTE_POS_SOURCE : ROUTE_POS_TRANSIT;
            const auto edge = dockingEdge(source, node, anchor_node, joint, joint2,
                                          pos, anchor_wire);
            const DockingHop start{&anchor_tile, anchor_node, anchor_wire,
                                   &node, edge, {}, node.depth + 1};
            if (!busy_landing && canUsePhysicalJump(anchor_tile.cb, anchor_node, source.src,
                                                    joint, joint2, true))
                return finish(start, blocked_terminal);
            if (!may_preempt)
                return false;
            const auto cut = dockingBlocker(edge, anchor_tile.cb, true);
            return finish(start, false, &cut);
        });
    };
    // Attach the exact sink arrival to the anchor and prove any allowed occupied Takeoff.
    // Called by the nearby, typed, and recursive Grounding probes.

    const auto expand = [&](const DockingHop &node)
    {
        if (!options.expand())
            return false;
        ++result.backward_pop_count;
        countRouteSearchExpansion(RouteSearchEngine::docking_backward);
        if (node.depth == 0)
        {
            const auto recent = recentDockingEntries(result.backward_frontier);
            if (std::none_of(recent.begin(), recent.end(), [&](const auto &item)
                { return item.coord == node.tile->coord && item.dst == node.dst; }))
                result.backward_frontier.push_back({node.tile->coord, node.dst, node.depth});
        }

        return true;
    };

    // A short Grounding join walks from a sink entry through zero or one relay.
    // With the anchor's landing masks it can join through a second relay in the same direction.
    const auto try_nearby = [&](const auto &self, const DockingHop &node,
                                const std::vector<BackwardSource> &incoming,
                                const AnchorLandings *landings) -> bool
    {
        if (!landings && try_anchor(node, incoming, false))
            return true;
        if (node.tile->cb.dst_deadend.nodes.testBit(node.dst))
            return false;
        if (landings && !expand(node))
            return false;

        const bool need_relay = landings && node.depth == 0;
        visitSearchRange(0, incoming.size(), [&](size_t index)
        {
            const auto &source = incoming[index];
            if (!admit_from(node, source) || active_path.contains(*source.tile, fpga::CB_NODE_SRC, source.src))
                return false;
            auto &tile = *source.tile;
            const RouteTileVisit entrance{node.tile == &tile ? nullptr : &tile};
            if (!entrance.accepted || tile.cb.src_busy.nodes.testBit(source.src))
                return false;
            tile.cb_type->ensureDerivedMasks();
            const auto &dsts = tile.cb_type->dsts_reaching_src.get(source.src).nodes;
            const auto visit = [&](int dst)
            {
                if (active_path.contains(tile, fpga::CB_NODE_DST, dst) ||
                    (!options.source_local && &tile == &anchor_tile && dst == anchor_node))
                    return false;
                const bool busy_landing = tile.cb.dst_busy.nodes.testBit(dst);
                if (busy_landing && (landings || !options.allow_takeoff_preemption))
                    return false;
                // This pass can join only the anchor or one of its first-hop Tiles.
                const auto *previous = sources_for(tile, dst);
                if (!previous || !std::ranges::any_of(*previous, [&](const BackwardSource &hop)
                    {
                        return need_relay ? landings->contains(hop.tile) : hop.tile == &anchor_tile;
                    }))
                    return false;
                int joint2 = -1;
                const int joint = selectGroundingJoint(tile, fpga::CB_NODE_DST, dst,
                                                       source.src, joint2, false);
                if (joint == -2)
                    return false;
                const auto name = dstName(tile, dst);
                const auto edge = dockingEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const DockingHop relay{&tile, dst, name, &node, edge, {}, node.depth + 1};
                const BackwardDockingPath::TileScope tile_path{active_path, tile};
                const BackwardDockingPath::NodeMark path_src{active_path, tile, fpga::CB_NODE_SRC, source.src};
                const BackwardDockingPath::NodeMark path_dst{active_path, tile, fpga::CB_NODE_DST, dst};

                if (need_relay)
                {
                    if (!self(self, relay, *previous, landings))
                        return options.stopped();
                }

                else if (!try_anchor(relay, *previous, false, busy_landing))
                    return false;
                ++result.backward_push_count;
                return true;
            };

            if (landings && !need_relay)
            {
                const auto found = landings->find(&tile);
                return found != landings->end() &&
                       visitSearchNodes(*tile.cb_type, fpga::CB_NODE_DST, dsts & found->second, visit);
            }

            return visitSearchNodes(*tile.cb_type, fpga::CB_NODE_DST, dsts, visit);
        });
        return result.success;
    };

    const auto walk = [&](const auto &self, const DockingHop &node,
                          bool blocked_terminal) -> bool
    {
        if (!expand(node))
            return true;
        if (node.depth == 0 && !options.source_local &&
            node.tile == &anchor_tile && node.dst == anchor_node &&
            finish(node, blocked_terminal))
            return true;
        if (node.depth >= 2 * options.max_depth)
        {
            remember(node, "depth_limit");
            return false;
        }

        const auto *sources = sources_for(*node.tile, node.dst);
        if (!sources)
        {
            remember(node, "no_incoming");
            return false;
        }

        const bool marked = node.tile->cb.dst_deadend.nodes.testBit(node.dst);

        if ((blocked_terminal || node.depth > 1) &&
            try_anchor(node, *sources, blocked_terminal))
            return true;

        if (marked)
            return false;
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

                const auto name = dstName(tile, dst);
                const auto edge = dockingEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const DockingHop next{&tile, dst, name, &node, edge, {}, node.depth + 1};
                const BackwardDockingPath::TileScope tile_path{active_path, tile};
                const BackwardDockingPath::NodeMark path_src{active_path, tile, fpga::CB_NODE_SRC, source.src};
                const BackwardDockingPath::NodeMark path_dst{active_path, tile, fpga::CB_NODE_DST, dst};

                if (!canUsePhysicalJump(tile.cb, dst, source.src, joint, joint2))
                {
                    ++result.backward_busy_reject_count;
                    remember(next, "busy_transit");
                    // Only the first Takeoff landing may use an occupied DST.
                    if (options.allow_takeoff_preemption && !blocked_terminal &&
                        tile.cb.dst_busy.nodes.testBit(dst) &&
                        canUsePhysicalJump(tile.cb, dst, source.src, joint, joint2, true))
                        if (const auto *previous = sources_for(*next.tile, next.dst))
                            try_anchor(next, *previous, false, true);
                    return false;
                }

                ++result.backward_push_count;
                return self(self, next, blocked_terminal);
            };
            // Recurse only through a physically usable predecessor of this SRC.
            // Called by the angle cursor and the numeric fallback of the Grounding walk.

            const auto &trace = index.shared_cache ? index.shared_cache->trace : index.trace;
            const auto directions = trace.dst_directions.find(&tile);
            if (directions == trace.dst_directions.end())
                return visitSearchNodes(*tile.cb_type, fpga::CB_NODE_DST, dsts, visit_dst);

            BackwardDstCursor order;
            const auto angle = anchor_tile.coord - tile.coord;
            for (int dst; (dst = fastSearch(*tile.cb_type, &directions->second, angle, order, dsts)) >= 0;)
                if (visit_dst(dst))
                    return true;
            return false;
        });
    };
    // Search from a sink entry toward the exact anchor with live lease and visit checks.
    // Called by terminals(), long_entries() and recursively by the Grounding walk.

    const auto terminals = [&](bool nearby, const AnchorLandings *landings = nullptr)
    {
        return visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin))
                return false;
            const auto &entries = localSearchEntries(*target_tile.cb_type, pin);
            return visitSearchRange(0, entries.size(), [&](size_t index)
            {
                if (options.stopped())
                    return true;
                const auto &entry = entries[index];
                if (!terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2,
                                                       target_tile.cb.joint_dst_deadend.nodes))
                    return false;
                const auto terminal = terminalWires(target_tile, pin, entry);
                const bool reserved =
                    options.reserved_terminal_joints.testBit(entry.joint) ||
                    options.reserved_terminal_joints.testBit(entry.joint2);
                const bool busy_landing = target_tile.cb.dst_busy.nodes.testBit(entry.dst);
                const bool busy_terminal = reserved ||
                    target_tile.cb.local_busy.nodes.testBit(pin) ||
                    !terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2,
                                                       target_tile.cb.joint_busy.nodes);
                const bool busy = busy_landing || busy_terminal;
                const DockingHop root{&target_tile, entry.dst,
                                      terminal.front().dst_wire_name, nullptr, {}, terminal};
                const BackwardDockingPath::TileScope tile_path{active_path, target_tile};
                const BackwardDockingPath::NodeMark path_dst{active_path, target_tile, fpga::CB_NODE_DST, entry.dst};
                if (nearby)
                {
                    if (!landings)
                    {
                        ++result.target_entry_count;
                        if (busy)
                            ++result.target_busy_count;
                        else
                            ++result.target_seed_count;
                        remember(root, busy ? "blocked_seed" : "seed");
                    }

                    if (!busy_terminal && !result.success)
                    {
                        const bool cut_landing = busy_landing && !landings &&
                                                 options.allow_takeoff_preemption;
                        if (!busy_landing && !options.source_local &&
                            root.tile == &anchor_tile && root.dst == anchor_node)
                            finish(root, false);
                        else if (can_depart_by_src && (!busy_landing || cut_landing) &&
                                 options.max_depth > 0 &&
                                 !InputRepairBudget::stopped())
                            if (const auto *incoming = sources_for(*root.tile, root.dst))
                            {
                                // Only the first Takeoff may cut its exact landing DST.
                                if (cut_landing)
                                    try_anchor(root, *incoming, false, true);
                                else
                                    try_nearby(try_nearby, root, *incoming, landings);
                            }
                    }

                    return landings && (result.success || options.stopped());
                }

                if (reserved || (busy && result.blocked_terminal_reachable))
                    return false;
                if (!can_depart_by_src && (root.tile != &anchor_tile || root.dst != anchor_node))
                    return false;
                walk(walk, root, busy);
                return result.success || options.stopped();
            });
        });
    };

    // Check short anchor attachments before the single recursive search.
    // A busy entry yields an endpoint proof while free entries can still finish.
    terminals(true);
    AnchorLandings landings;
    const bool check_exact_arrivals = !options.source_local &&
        target_tile.cb.joint_dst_deadend.nodes != NodeMask{};
    if (can_depart_by_src && !result.success &&
        (options.max_depth >= 2 || (check_exact_arrivals && options.max_depth == 1)) && !options.stopped())
    {
        // Collect the anchor's free landings before probing any typed path's leases.
        const auto kind = options.source_local ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST;
        landings = freeAnchorLandings(anchor_tile, kind, anchor_node);
        if (options.max_depth >= 2 && !landings.empty() && result.target_seed_count)
            terminals(true, &landings);
    }


    // A mapped input may have free DSTs reached through LOCALs or longer JOINT chains.
    // Check physical joins before spending the remaining budget on a longer approach.
    const auto long_entries = [&](bool nearby, const NodeMask *exact_arrivals = nullptr)
    {
        return visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
                return false;
            return visitTypedGroundingEntries(target_tile, pin, options, result.backward_pop_count, [&](const DockingHop &root)
                {
                    const BackwardDockingPath::TileScope tile_path{active_path, *root.tile};
                    const BackwardDockingPath::NodeMark path_dst{active_path, *root.tile, fpga::CB_NODE_DST, root.dst};
                    const bool anchor_here = !options.source_local && &anchor_tile == root.tile &&
                                             anchor_node == root.dst;
                    if (root.tile->cb.dst_busy.nodes.testBit(root.dst) && !anchor_here)
                        return false;
                    if (anchor_here)
                        return finish(root, false);
                    if (!can_depart_by_src)
                        return false;
                    if (nearby)
                    {
                        if (options.max_depth == 0)
                            return false;
                        if (const auto *sources = sources_for(*root.tile, root.dst))
                        {
                            if (exact_arrivals)
                                try_anchor(root, *sources, false, false, true);
                            else if (!try_nearby(try_nearby, root, *sources, nullptr) &&
                                !landings.empty() && !options.stopped())
                                try_nearby(try_nearby, root, *sources, &landings);
                        }
                    }

                    else
                        walk(walk, root, false);
                    return result.success || options.stopped();
                }, target_visit.tile ? 1 : 0, exact_arrivals);
        });
    };
    // Try typed input entries and stitch their exact physical approaches.
    // Called by dockGroundingFromSink() for nearby, exact and recursive proofs.

    if (!result.success && (can_depart_by_src || can_ground_through_locals) && !options.stopped())
        long_entries(true);
    if (!result.success && check_exact_arrivals && !options.stopped())
    {
        NodeMask arrivals;
        if (auto it = landings.find(&target_tile); it != landings.end())
            arrivals = it->second;
        if (&anchor_tile == &target_tile)
            arrivals.setBit(anchor_node);
        if (arrivals != NodeMask{})
            long_entries(true, &arrivals);
    }
    if (!result.success && (can_depart_by_src || &anchor_tile == &target_tile) && !options.stopped())
    {
        Docking::prepareBackwardTrace(index);
        terminals(false);
    }
    if (can_depart_by_src && !result.success && !options.stopped())
        long_entries(false);
    if (!result.success && options.stopped())
    {
        // A budget stop can leave a free sink entry untried.
        result.blocked_bridges.clear();
        result.blocked_terminal_reachable = false;
        result.blocked_terminal_fragments.clear();
    }

    return result;
}
// Prove Grounding to a forward anchor, ranking longer backward searches toward that anchor.
// Called by dockGrounding().

// A single forward search joins one mapped driver Tile to an existing suffix.
struct DriverDockingSearch
{
    using Path = DockingPathLink<fpga::Wire>;
    fpga::Tile &driver;
    fpga::Tile &anchor;
    int anchor_dst;
    size_t &expansions_left;
    const BackwardTakeoffCancel *cancel;
    std::vector<fpga::Wire> &prefix;
    bool shared_anchor;
    RouteSearchBudget *net_budget;

    // Check the time and state allowances shared with the backward trace.
    // Called by DriverDockingSearch::blockedStart(), DriverDockingSearch::next(),
    // DriverDockingSearch::visitBlockedJumps(), DriverDockingSearch::visitJumps() and dockTakeoffFromDriver().
    bool stopped() const
    {
        return expansions_left == 0 || InputRepairBudget::stopped() || RouteSearchBudget::expired(net_budget) ||
               (cancel && *cancel && (*cancel)());
    }

    // Match the exact traced DST, including its Tile and node namespace.
    // Called by DriverDockingSearch::next(), DriverDockingSearch::visitBlockedJumps() and DriverDockingSearch::visitJumps().
    bool isAnchor(const fpga::Tile &tile, fpga::CBNodeNameType type, int node) const
    {
        return &tile == &anchor && type == fpga::CB_NODE_DST && node == anchor_dst;
    }

    // Descend across one resolved physical edge inside the driver's square.
    // Called by DriverDockingSearch::next(), DriverDockingSearch::visitBlockedJumps() and DriverDockingSearch::visitJumps().
    bool land(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
              const fpga::Tile &previous, int hops, const Path &path,
              bool occupied_takeoff_landing = false)
    {
        if (!withinSearchWindow(tile.coord, driver.coord, fpga::FULL_SEARCH_RADIUS) ||
            hops > dockingHopLimit(fpga::FULL_SEARCH_RADIUS))
            return false;
        const RouteTileVisit entrance{&tile == &previous ||
            (shared_anchor && isAnchor(tile, type, node)) ? nullptr : &tile};
        if (!entrance.accepted)
            return false;
        return next(tile, type, node, hops, &path, occupied_takeoff_landing);
    }

    // Try each physical landing of this SRC, retaining its cursor on the stack.
    // Called by DriverDockingSearch::next() and DriverDockingSearch::visitJumps().
    // Rejecting one landing advances the cursor to another physical connection of the same SRC.
    bool visitJumps(const BackwardTerminalNode &source, int hops, const Path *path, bool marked,
                    fpga::Device::JumpTargetCursor cursor = {})
    {
        fpga::TileJumpTarget landing;
        if (stopped() || !fpga::Device::current().nextJumpTarget(
                             *source.tile, source.node, cursor, landing))
            return false;
        if (landing.tile && landing.dst_node >= 0 &&
            (!marked || isAnchor(*landing.tile, fpga::CB_NODE_DST, landing.dst_node)))
        {
            auto edge = typedDockingEdge(source, {landing.tile, fpga::CB_NODE_DST, landing.dst_node});
            edge.route_jump = landing.jump_node;
            edge.dst_wire_name = landing.dst_wire;
            const Path jump{std::move(edge), path};
            if (land(*landing.tile, fpga::CB_NODE_DST, landing.dst_node, *source.tile, hops + 1, jump))
                return true;
        }

        return visitJumps(source, hops, path, marked, cursor);
    }

    // Follow angle-ranked SRCs and typed arcs to the anchor, accepting occupancy only at the approved entry.
    // Called by DriverDockingSearch::land(), DriverDockingSearch::next() and dockTakeoffFromDriver().
    bool next(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
              int hops, const Path *path,
              bool occupied_takeoff_landing = false)
    {
        if (!RouteSearchBudget::enterSearch(net_budget) || stopped() || !tile.cb_type || node < 0 || node >= CB_MAX_NODES)
            return false;
        if (isAnchor(tile, type, node))
        {
            path->appendInOrder(prefix);
            return true;
        }

        auto &occupied = Docking::terminalMask(tile, type);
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
        countRouteSearchExpansion(RouteSearchEngine::docking_forward);
        const DockingNodeLease lease{occupied, node};
        const BackwardTerminalNode from{&tile, type, node};
        const auto edge_to = [&](fpga::Tile &target, fpga::CBNodeNameType to, int id)
        {
            auto edge = typedDockingEdge(from, {&target, to, id});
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
            if (visitJumps(from, hops, path, marked))
                return true;
            if (marked)
                return false;
        }

        const auto follow = [&](fpga::CBNodeNameType to, int id)
        {
            const Path edge{edge_to(tile, to, id), path};
            return next(tile, to, id, hops, &edge);
        };
        const auto &crossbar = *tile.cb_type;
        const auto masks = forwardSearchMasks(crossbar, type, node);
        const NodeMask sources = masks.sources & ~tile.cb.src_busy.nodes;
        FastSearchCursor cursor;
        while (!stopped())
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
                if (stopped())
                    return true;
                joined = follow(kind, id);
                return joined;
            });
        };
        if (visit(fpga::CB_NODE_JOINT, joints) || visit(fpga::CB_NODE_LOCAL, masks.locals))
            return joined;

        return type == fpga::CB_NODE_LOCAL && !stopped() &&
               fpga::Device::current().visitLocalTargets(tile, node, [&](const fpga::TileLocalTarget &target)
               {
                   if (!target.tile || stopped())
                       return false;
                   const Path edge{edge_to(*target.tile, target.node_type, target.node), path};
                   return land(*target.tile, target.node_type, target.node, tile,
                               hops + (target.tile != &tile), edge);
               });
    }

    // Prove the path from one occupied Takeoff through its exact physical landing to the anchor.
    // Called by DriverDockingSearch::blockedStart() and DriverDockingSearch::visitBlockedJumps().
    bool visitBlockedJumps(int local, int src, LocalPath joints,
                           const FixedTakeoffPreemptionProbe &eligible,
                           fpga::Device::JumpTargetCursor cursor = {})
    {
        fpga::TileJumpTarget landing;
        if (stopped() || !fpga::Device::current().nextJumpTarget(
                             driver, src, cursor, landing))
            return false;

        if (landing.tile && landing.dst_node >= 0 &&
            withinSearchWindow(landing.tile->coord, driver.coord, fpga::FULL_SEARCH_RADIUS))
        {
            auto &target = *landing.tile;
            const bool traced_landing = isAnchor(target, fpga::CB_NODE_DST, landing.dst_node);
            const bool busy_landing = !traced_landing &&
                                      target.cb.dst_busy.nodes.testBit(landing.dst_node);
            auto &sources = driver.cb.src_busy.nodes;
            auto &busy_joints = driver.cb.joint_busy.nodes;
            if ((traced_landing || !driver.cb.src_deadend.nodes.testBit(src)) &&
                (busy_landing || sources.testBit(src) || busy_joints.testBit(joints.joint) ||
                 busy_joints.testBit(joints.joint2)))
            {
                if (!InputRepairBudget::expand())
                    return false;
                --expansions_left;
                countRouteSearchExpansion(RouteSearchEngine::docking_forward);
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
                        prefix.push_back(std::move(takeoff));
                        return true;
                    }

                    const DockingNodeLease local_lease{driver.cb.local_busy.nodes, local};
                    const DockingNodeLease src_lease{sources, src};
                    const DockingNodeLease entry_joint_lease{busy_joints, joints.joint2};
                    const DockingNodeLease exit_joint_lease{busy_joints, joints.joint};
                    const Path first{std::move(takeoff), nullptr};
                    if (land(target, fpga::CB_NODE_DST, landing.dst_node, driver, 1, first,
                             busy_landing))
                        return true;
                }

            }

        }

        return visitBlockedJumps(local, src, joints, eligible, cursor);
    }

    // Enumerate the mapped LOCAL's exact short Takeoff paths for the occupied pass.
    // Called by dockTakeoffFromDriver().
    bool blockedStart(int local, const FixedTakeoffPreemptionProbe &eligible)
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
            return stopped() || localSearch(*driver.cb_type, LocalSearchDirection::output,
                local, src, reserved, [&](LocalPath joints)
                {
                    if (stopped())
                        return true;
                    joined = visitBlockedJumps(local, src, joints, eligible);
                    return joined;
                });
        });
        return joined;
    }

};

// Inspect the precomputed incoming links in physical order for placement.
// Called by Docking::canPlaceAtReverseLanding() and Docking::recordBackwardDstBlock().
std::span<const BackwardResolveSource> indexedReverseLandings(
    const BackwardResolveIndex &index, fpga::Coord tile, int dst)
{
    const auto &trace = index.shared_cache ? index.shared_cache->trace : index.trace;
    const auto found = trace.hops.find({tile.x, tile.y, dst});
    return found == trace.hops.end() ? std::span<const BackwardResolveSource>{}
                                     : found->second.sources;
}

} // namespace

// Visit each reachable typed node once inside the current Moving Crossbar.
// Called by traceMovingConnection(), RouteDesign::sinkMoving() and RouteDesign::routeOutTry().
bool Docking::visitLocalEndpoint(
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
        countRouteSearchExpansion(output ? RouteSearchEngine::docking_forward
                                         : RouteSearchEngine::docking_backward);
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
std::optional<LocalPath> Docking::compactEndpointPath(const TypedGroundingPath &path)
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
void Docking::appendLocalEndpointEdges(const TypedGroundingPath &path,
                                        LocalSearchDirection direction,
                                        std::vector<fpga::Wire> &edges)
{
    if (!path.parent)
        return;
    if (direction == LocalSearchDirection::output)
    {
        appendLocalEndpointEdges(*path.parent, direction, edges);
        edges.push_back(typedDockingEdge(path.parent->node, path.node));
    }

    else
    {
        edges.push_back(typedDockingEdge(path.node, path.parent->node));
        appendLocalEndpointEdges(*path.parent, direction, edges);
    }

}

// Follow LOCAL/JOINT arcs inside one CB from a declared constant root.
// Called by findDistributedLocalPath() and proveConstCanUseOtherWay().
std::vector<DockingLocalNode> searchDockingLocalPath(
    fpga::Tile &tile, int target_local, const NodeMask &root_nodes,
    const std::function<bool(const DockingLocalNode &)> &available,
    size_t *root_count, size_t *visited_count)
{
    if (!tile.cb_type || target_local < 0 || target_local >= CB_MAX_NODES)
        return {};

    using Path = DockingPathLink<DockingLocalNode>;
    std::vector<DockingLocalNode> path;
    NodeMask explored_locals, explored_joints;
    const DockingLocalNode target{fpga::CB_NODE_LOCAL, target_local};
    const auto &cb = *tile.cb_type;
    const auto walk = [&](const auto &self, const Path &step, int remaining) -> bool
    {
        if (visited_count)
            ++*visited_count;
        const auto &node = step.value;
        const bool local_node = node.type == fpga::CB_NODE_LOCAL;
        if (local_node && node.value == target_local)
        {
            step.appendInOrder(path);
            return true;
        }

        const auto &locals = local_node ? cb.local_local.get(node.value).nodes
                                        : cb.joint_local.get(node.value).nodes;
        if (locals.testBit(target_local) && available(target))
        {
            step.appendInOrder(path);
            path.push_back(target);
            return true;
        }
        if (remaining == 1)
            return false;

        auto visit = [&](fpga::CBNodeNameType type, const NodeMask &nodes,
                         NodeMask &explored)
        {
            return visitSearchNodes(cb, type, nodes & ~explored, [&](int id)
            {
                if (explored.testBit(id))
                    return false;
                const DockingLocalNode next{type, id};
                if (!available(next))
                    return false;
                explored.setBit(id);
                if (self(self, Path{next, &step}, remaining > 0 ? remaining - 1 : -1))
                    return true;
                // A shallower sibling can reach the same node with more hops left.
                if (remaining > 0)
                    explored.clearBit(id);
                return false;
            });
        };

        const auto &joints = local_node ? cb.local_joint.get(node.value).nodes
                                        : cb.joint_joint.get(node.value).nodes;
        return visit(fpga::CB_NODE_LOCAL, locals, explored_locals) ||
               visit(fpga::CB_NODE_JOINT, joints, explored_joints);
    };

    if (root_count)
        root_nodes.for_each_set_bit([&](int)
        {
            ++*root_count;
            return false;
        });
    // Check compact Const paths across all roots before exhaustive traversal.
    // A long early path can consume a JOINT required by the opposite constant.
    for (int limit : {1, 2, 3, -1})
    {
        explored_locals = {};
        explored_joints = {};
        if (visitSearchNodes(cb, fpga::CB_NODE_LOCAL, root_nodes, [&](int root)
        {
            if (explored_locals.testBit(root))
                return false;
            explored_locals.setBit(root);
            return walk(walk, Path{{fpga::CB_NODE_LOCAL, root}, nullptr}, limit);
        }))
            break;
    }
    return path;
}
// Find an available tile-local path without consuming a long detour before a compact connection.
// Used by RouteDesign::routeDistributedLocalTask and Const branch repair in RoutePreemption.

// A reverse landing can host the driver if any linked Tile admits placement.
// Called by TraceRouteBackward::next().
bool Docking::canPlaceAtReverseLanding(fpga::Tile &tile, int dst,
                                       const BackwardResolveIndex &index) const
{
    const auto incoming = indexedReverseLandings(index, tile.coord, dst);
    return std::ranges::any_of(incoming, [&](const auto &source)
    {
        return source.tile && canPlaceIn(*source.tile);
    });
}

// Record an occupied source only after Moving admitted its placement Tile.
// Called by TraceRouteBackward::next().
void Docking::recordBackwardSourceBlock(BackwardTakeoffRoute &result,
                                        fpga::Tile &tile, int src) const
{
    retainBackwardBlocked(result, {{tile.coord, fpga::CB_NODE_SRC, src}});
}

// A blocked reverse DST matters only if its next Tile can host the driver.
// Called by TraceRouteBackward::next().
void Docking::recordBackwardDstBlock(BackwardTakeoffRoute &result,
                                     fpga::Tile &tile, int dst,
                                     BackwardResolveIndex &index) const
{
    const auto incoming = indexedReverseLandings(index, tile.coord, dst);
    const auto source = std::ranges::find_if(incoming, [&](const auto &candidate)
    {
        return candidate.tile && canPlaceIn(*candidate.tile);
    });
    if (source == incoming.end())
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
//
// Build numeric direction groups once so reverse trace frames can borrow them.
void Docking::prepareBackwardTrace(BackwardResolveIndex &index)
{
    auto &trace = index.shared_cache ? index.shared_cache->trace : index.trace;
    if (trace.prepared)
        return;
    const auto &incoming =
        index.shared_cache ? index.shared_cache->incoming : index.sources;
    trace.dst_directions.clear();
    for (const auto &[key, sources] : incoming)
    {
        auto known = trace.hops.find(key);
        if (known == trace.hops.end() ||
            known->second.sources.data() != sources.data() ||
            known->second.sources.size() != sources.size())
            trace.hops[key] =
                CrossbarTraversal::backwardHopChoices(sources, {key.x, key.y});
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

// Moving may cross an ineligible Tile without attempting cell placement.
// Called by Docking::canPlaceAtReverseLanding(), Docking::canProbeSink(), Docking::recordBackwardDstBlock(),
// Docking::tryDriver(), RouteDesign::sinkMoving(), TraceRouteBackward::next(),
// TraceRouteBackward::tryBlockedTakeoff(), TraceRouteForward::canFinishJump() and TraceRouteForward::next().
//
// Traces also use this gate before admitting a marked endpoint jump.
bool Docking::canPlaceIn(fpga::Tile &tile) const
{
    return !placement_allowed || placement_allowed(tile);
}

// Decide whether a sink probe may inspect this arrival Tile.
// Called by Docking::tryTerminal() and TraceRouteForward::next().
bool Docking::canProbeSink(fpga::Tile &tile) const
{
    return sink && (inspect_ineligible_arrivals || canPlaceIn(tile));
}

// Check whether the forward trace has a mapped terminal or a physical exit.
// Called by TraceRouteForward::next().
bool Docking::canContinueIn(const fpga::Tile &tile) const
{
    return terminal_tiles.empty() || !tile.cb_type ||
           !tile.cb_type->dst_by_src.values.empty() ||
           !tile.cb_type->local_by_local.values.empty() ||
           std::find(terminal_tiles.begin(), terminal_tiles.end(), &tile) !=
               terminal_tiles.end();
}

// A reserved input LOCAL may be visited only when this docking attempt can accept it as its own terminal.
// Called by Docking::canEnterReservedLocal(), TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
bool Docking::hasLocalTerminal() const
{
    return static_cast<bool>(local_terminal);
}

// Allow a reserved input LOCAL only when Docking has a local terminal to test.
// No in-tree callers.
bool Docking::canEnterReservedLocal(fpga::Tile &tile, int node) const
{
    return !inputLocalReserved(tile, node) || hasLocalTerminal();
}

// Protect an input LOCAL from use as an intermediate transit node.
// Called by TraceRouteForward::next().
bool Docking::blocksReservedTransit(fpga::Tile &tile, int node, bool root) const
{
    return !root && inputLocalReserved(tile, node);
}

// Accept a reached terminal from the correct node perspective.
// Called by Docking::appendTerminal().
//
// The trace has already rejected occupied arrivals before calling this method.
bool Docking::tryTerminal(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
                          bool root_dst,
                          std::vector<fpga::Wire> &terminal) const
{
    if (type == fpga::CB_NODE_DST)
        return canProbeSink(tile) && sink(tile, node, root_dst, terminal);
    if (type != fpga::CB_NODE_LOCAL || !local_terminal ||
        tile.cb.local_busy.nodes.testBit(node) || tile.isPinNodeLeased(node))
        return false;
    return local_terminal(tile, node, terminal);
}

// Keep terminal enumeration and its result buffer inside Docking.
// Called by TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
// The terminal wires must be appended individually in their existing order.
//
// A marked arrival may finish here but cannot leave this routing CB again.
bool Docking::appendTerminal(fpga::Tile &tile, fpga::CBNodeNameType type,
                             int node, bool root_dst, bool terminal_only,
                             std::vector<fpga::Wire> &path) const
{
    std::vector<fpga::Wire> terminal;
    if (!tryTerminal(tile, type, node, root_dst, terminal))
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
// Append a proved terminal and assign ownership of its arrival.
// Called by TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
// The terminal-only check needs each fragment's coordinates and resource type.

// Preserve a blocked landing for the caller's later targeted cut attempt.
// Called by TraceRouteForward::next().
void Docking::recordBlockedArrival(fpga::Tile &tile, int dst) const
{
    if (blocked_arrival)
        blocked_arrival(tile, dst);
}

// Check a candidate source placement while its speculative path is leased.
// Called by Docking::tryDriver() and TraceRouteBackward::run().
bool Docking::hasDriver() const
{
    return driver_probe && static_cast<bool>(*driver_probe);
}

// Try the driver placement callback for an eligible Tile and SRC.
// Called by TraceRouteBackward::next().
bool Docking::tryDriver(fpga::Tile &tile, int src,
                        BackwardTakeoffChoice &choice) const
{
    return hasDriver() && canPlaceIn(tile) &&
           (*driver_probe)(tile, src, choice);
}

// Check the attempt time limit and caller cancellation during forward or backward routing.
// Called by Docking::TerminalSearch::enter(), TraceRouteBackward::next(), TraceRouteBackward::tryBlockedTakeoff() and TraceRouteForward::next().
bool Docking::searchStopped() const
{
    return search_cancel && *search_cancel && (*search_cancel)();
}

// Look up the saved Crossbar state for this driver placement probe.
// Called by Docking::driverState().
const fpga::CBState *Docking::driverStateOverride(fpga::Tile &tile) const
{
    if (!driver_state)
        return nullptr;
    const auto found = driver_state->find(&tile);
    return found == driver_state->end() ? nullptr : &found->second;
}

// Read the driver's saved Crossbar state when present, otherwise the live Tile state.
// Called by Docking::TerminalSearch::consider(), Docking::recordBackwardDstBlock() and Docking::visitBackwardTerminals().
const fpga::CBState &Docking::driverState(fpga::Tile &tile) const
{
    if (const auto *state = driverStateOverride(tile))
        return *state;
    return tile.cb;
}

// Count physical entrances to each Crossbar on the active path and reject the fourth.
// Called by dockGroundingFromSink(), materializeDockingBridge() and routeBackwardToTakeoff(), with calls in docking_test.cpp.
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
bool materializeDockingBridge(const DockingBridgeBlocker &bridge,
                              DockingResult &result)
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
    const std::function<bool(const fpga::Coord &)> &include_source,
    BackwardResolveCache *shared_cache)
{
    BackwardResolveIndex result;
    result.center = center;
    result.radius = radius;
    result.shared_cache = shared_cache;
    auto &incoming_jumps = shared_cache ? shared_cache->incoming : result.sources;
    for (int y = center.y - radius; y <= center.y + radius; ++y)
    {
        for (int x = center.x - radius; x <= center.x + radius; ++x)
        {
            fpga::Coord source_coord{x, y};
            if (!withinSearchWindow(source_coord, center, radius) ||
                (include_source && !include_source(source_coord)))
            {
                continue;
            }

            fpga::Tile *source_tile = device.getTile(x, y);
            if (!source_tile || !source_tile->cb_type)
            {
                continue;
            }

            // Match Device::resolveLocalTargets exactly. Dedicated links are
            // tied to physical grid coordinates, including resource-side views
            // that the generic jump index redirects below. Build them once with
            // that index.
            if (!shared_cache ||
                shared_cache->processed_local_tiles.insert(source_tile).second)
            {
                auto &incoming = shared_cache ? shared_cache->local_incoming
                                              : result.local_incoming;
                for (const auto &[local, entries] :
                     source_tile->cb_type->local_by_local.values)
                {
                    if (entries.empty())
                        continue;
                    for (const auto &target :
                         device.resolveLocalTargets(*source_tile, local))
                    {
                        if (!target.tile)
                            continue;
                        const auto c = target.tile->coord;
                        incoming[{c.x, c.y, target.node_type, target.node}]
                            .push_back({source_tile, int(local)});
                    }

                }

            }

            // Resource-side tile views can alias the same physical switchbox.
            // Reverse routing indexes only the tile that owns the lease state.
            if (device.routeTile(*source_tile) != source_tile)
            {
                continue;
            }

            if (shared_cache &&
                !shared_cache->processed_tiles.insert(source_tile).second)
            {
                continue;
            }

            if (shared_cache)
                shared_cache->trace.prepared = false;

            for (const auto &[src, entries] : source_tile->cb_type->dst_by_src.values)
            {
                ++result.mapping_scan_count;
                if (entries.empty())
                    continue;

                // Matching source Crossbars can face different destination
                // subtypes, each with its own valid numeric DSTs.
                Device::JumpTargetCursor cursor;
                TileJumpTarget target;
                while (device.nextJumpTarget(*source_tile, src, cursor, target))
                {
                    const Coord at = target.tile->coord;
                    if (!shared_cache && !withinSearchWindow(at, center, radius))
                        continue;
                    auto &sources = incoming_jumps[{at.x, at.y, target.dst_node}];
                    if (std::ranges::any_of(sources, [&](const auto &source)
                        { return source.tile == source_tile && source.src == src; }))
                        continue;
                    insertBackwardSource(sources, {source_tile, int(src), target.jump_node}, at);
                    if (!shared_cache)
                        ++result.mapping_reaches_count;
                }
            }

        }

    }

    if (!include_source &&
        withinSearchWindow({0, 0}, center, radius) &&
        withinSearchWindow({device.size_width - 1, device.size_height - 1}, center, radius))
        (shared_cache ? shared_cache->trace : result.trace).complete_local_topology = true;
    return result;
}
// Index numeric jumps from each physical source and resolved LOCAL links by destination node.
// Called by RouteDesign::backwardDockingIndex(), dockGrounding() and routeBackwardToTakeoff(), with calls in
// 1.1_start_from_local_also_preemption.cpp, 1.2_trace_backward.cpp, 4.1_fixed_driver_takeoff.cpp,
// backwards_resolve.cpp, docking_test.cpp, fanout_gap_replay.cpp, source_candidate_inputs.cpp and
// subtype_test.cpp.

// Materialize one numeric destination's incoming sources from a shared cache into its bounded reverse-index view and return the resulting source list.
// Called by Docking::TerminalSearch::enter(), Docking::visitBackwardTerminals(), dockGroundingFromSink(),
// dumpBackwardTerminalReport(), routeBackwardToTakeoff() and visitBackwardPhysicalSources(), with calls in
// backwards_resolve.cpp, docking_test.cpp, moving_test.cpp and subtype_test.cpp.
// Each resolved source has its own physical coordinates and node identity.
const std::vector<BackwardResolveSource> *
resolveBackwardSources(BackwardResolveIndex &index,
                       const BackwardResolveKey &key,
                       bool include_external_sources)
{
    if (index.shared_cache && include_external_sources)
    {
        // Do not populate/reuse the radius-filtered view for this lookup. A
        // prior bounded lookup can legitimately be empty for an existing
        // incoming wire.
        auto incoming = index.shared_cache->incoming.find(key);
        return incoming == index.shared_cache->incoming.end()
                   ? nullptr
                   : &incoming->second;
    }

    if (index.shared_cache && index.resolved_keys.insert(key).second)
    {
        auto incoming = index.shared_cache->incoming.find(key);
        if (incoming != index.shared_cache->incoming.end())
        {
            for (const BackwardResolveSource &source : incoming->second)
            {
                if (!source.tile || !withinSearchWindow(source.tile->coord,
                                                  index.center, index.radius))
                {
                    continue;
                }

                index.sources[key].push_back(source);
                ++index.mapping_reaches_count;
            }

        }

    }

    auto sources = index.sources.find(key);
    return sources == index.sources.end() ? nullptr : &sources->second;
}

// Ground a forward trace using one search from the sink back to its anchor.
// Called by RouteDesign::routeDesign(), dockIOB(), traceFixedConnection() and traceMovingConnection(), with
// calls in 3.1_start_grounding_within_five.cpp, 3.3_endpoint_preemption_proof.cpp and docking_test.cpp.
DockingResult dockGrounding(fpga::Tile &anchor_tile, int anchor_node,
                            const std::string &anchor_wire, fpga::Tile &target_tile,
                            NodeMask pin_nodes, int max_depth, int radius,
                            bool trace_backward_attempts, NodeMask reserved_terminal_joints,
                            BackwardResolveIndex *backward_index, bool source_local,
                            bool allow_takeoff_preemption, size_t *expansions_left)
{
    if (max_depth < 0)
        max_depth = dockingHopLimit(radius);
    BackwardResolveIndex standalone_index;
    if (!backward_index)
    {
        auto &device = fpga::Device::current();
        standalone_index = buildBackwardResolveIndex(
            device, {device.size_width / 2, device.size_height / 2},
            std::max(device.size_width, device.size_height));
        backward_index = &standalone_index;
    }

    RouteSearchBudget budget{"fastSearchGrounding"};
    RouteSearchBudget::enterSearch(&budget);
    auto result = dockGroundingFromSink(
        anchor_tile, anchor_node, anchor_wire, target_tile, pin_nodes,
        DockingOptions{max_depth, radius, trace_backward_attempts,
                       reserved_terminal_joints, backward_index, source_local,
                       allow_takeoff_preemption, expansions_left, &budget});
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

// Dock a fixed output to the exact traced DST through free arcs or one eligible occupied Takeoff.
// Called by TraceRouteBackward::tryFixedDriverDocking(), backwards_resolve.cpp and checkDirectionPriority().
bool dockTakeoffFromDriver(fpga::Tile &driver_tile, const NodeMask &output_locals,
                           fpga::Tile &anchor_tile, int anchor_dst,
                           std::vector<fpga::Wire> &prefix, size_t &expansions_left,
                           const BackwardTakeoffCancel *cancel,
                           const FixedTakeoffPreemptionProbe &occupied_takeoff)
{
    if (!driver_tile.cb_type || !anchor_tile.cb_type ||
        anchor_dst < 0 || anchor_dst >= CB_MAX_NODES ||
        !withinSearchWindow(anchor_tile.coord, driver_tile.coord, fpga::FULL_SEARCH_START_RADIUS))
        return false;

    if (occupied_takeoff)
        driver_tile.cb_type->ensureDerivedMasks();
    const bool shared_anchor = RouteTileVisit::visits(anchor_tile) != 0;
    const RouteTileVisit start{shared_anchor && &driver_tile == &anchor_tile ? nullptr : &driver_tile};
    if (!start.accepted)
        return false;
    RouteSearchBudget budget{"fastSearchTakeoff"};
    RouteSearchBudget::enterSearch(&budget);
    DriverDockingSearch search{driver_tile, anchor_tile, anchor_dst,
                               expansions_left, cancel, prefix, shared_anchor, &budget};
    bool joined = false;
    const size_t original_prefix_size = prefix.size();
    visitSearchNodes(*driver_tile.cb_type, fpga::CB_NODE_LOCAL, output_locals, [&](int local)
    {
        if (search.stopped())
            return true;
        joined = occupied_takeoff
            ? search.blockedStart(local, occupied_takeoff)
            : search.next(driver_tile, fpga::CB_NODE_LOCAL, local, 0, nullptr);
        return joined;
    });
    if (RouteSearchBudget::expired(&budget))
    {
        prefix.resize(original_prefix_size);
        return false;
    }
    return joined;
}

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

    BackwardDockingPath active_path;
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
        local_index = buildBackwardResolveIndex(fpga::Device::current(),
                                                target_tile.coord, radius);
        index = &local_index;
    }

    auto accept_takeoff = [&](const BackwardResolveSource &source,
                              const DockingHop &node,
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
        [&](const BackwardResolveSource &source, const DockingHop &node)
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
    using InternalInputs =
        std::unordered_map<unsigned, std::vector<InternalNode>>;
    std::unordered_map<const fpga::CBType *, InternalInputs> bridge_inputs;
    using InternalPath = DockingPathLink<InternalNode>;
    // Search typed LOCAL relays with their scratch masks outside the compact-hop frame.
    // Called by walk() after testing the physical source's compact predecessors.
    const auto visit_local_bridges = [&] [[gnu::noinline]] (
        fpga::Tile &tile, int src, absl::FunctionRef<bool(const InternalPath &)> visit)
    {
        const auto &live = state(tile);
        if (live.src_busy.nodes.testBit(src))
            return false;
        auto [cache, inserted] = bridge_inputs.try_emplace(tile.cb_type);
        auto key = [](fpga::CBNodeNameType kind, int node)
        { return (unsigned(kind) << 16) | unsigned(node); };
        if (inserted)
        {
            const auto &cb = *tile.cb_type;
            auto invert = [&](const fpga::CBType::StateTable &table,
                              fpga::CBNodeNameType from,
                              fpga::CBNodeNameType to)
            {
                for (const auto &[node, row] : table.values)
                    row.nodes.for_each_set_bit(
                        [&](int next)
                        {
                            cache->second[key(to, next)].emplace_back(from,
                                                                      node);
                            return false;
                        });
            };

            invert(cb.local_src, fpga::CB_NODE_LOCAL, fpga::CB_NODE_SRC);
            invert(cb.joint_src, fpga::CB_NODE_JOINT, fpga::CB_NODE_SRC);
            invert(cb.local_local, fpga::CB_NODE_LOCAL,
                   fpga::CB_NODE_LOCAL);
            invert(cb.joint_local, fpga::CB_NODE_JOINT,
                   fpga::CB_NODE_LOCAL);
            invert(cb.dst_local, fpga::CB_NODE_DST,
                   fpga::CB_NODE_LOCAL);
            invert(cb.local_joint, fpga::CB_NODE_LOCAL,
                   fpga::CB_NODE_JOINT);
            invert(cb.joint_joint, fpga::CB_NODE_JOINT,
                   fpga::CB_NODE_JOINT);
            invert(cb.dst_joint, fpga::CB_NODE_DST,
                   fpga::CB_NODE_JOINT);
            invert(cb.src_joint, fpga::CB_NODE_SRC,
                   fpga::CB_NODE_JOINT);
        }

        const auto &inputs = cache->second;
        const auto reserved = fpga::packedInputJointReservations(tile);
        const auto search = [&](const auto &self, const InternalPath &current,
                                bool has_local) -> bool
        {
            if (RouteSearchBudget::expired(&budget) || (cancel && cancel()))
                return false;
            countRouteSearchExpansion(RouteSearchEngine::docking_backward);
            auto predecessors = inputs.find(key(current.value.first, current.value.second));
            if (predecessors == inputs.end())
                return false;

            const auto &choices = predecessors->second;
            const bool found = visitSearchRange(0, choices.size(), [&](size_t choice)
            {
                const auto [kind, node] = choices[choice];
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
                const BackwardDockingPath::NodeMark path_node{active_path, tile, kind, node};
                if (!path_node)
                    return false;
                if (kind == fpga::CB_NODE_DST)
                    return visit(child);
                return self(self, child, has_local || kind == fpga::CB_NODE_LOCAL);
            });
            if (!found && &live == &tile.cb && current.value.first == fpga::CB_NODE_JOINT &&
                !(cancel && cancel()))
                markJointDstDeadend(tile, current.value.second, index, &budget);
            return found;
        };

        const BackwardDockingPath::TileScope tile_path{active_path, tile};
        const BackwardDockingPath::NodeMark path_src{active_path, tile, fpga::CB_NODE_SRC, src};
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
                                   const DockingHop &node)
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

    const auto walk = [&](const auto &self, const DockingHop &node) -> bool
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
        countRouteSearchExpansion(RouteSearchEngine::docking_backward);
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
            result.diagnostic_cached_sources = 0;
            result.diagnostic_window_sources = 0;
            result.diagnostic_previous_dsts = 0;
            result.diagnostic_free_previous_dsts = 0;
            result.diagnostic_children = 0;
            result.diagnostic_key_was_resolved = index->resolved_keys.contains(key);
            if (!has_blocked_path)
            {
                result.failure_tile = node.tile;
                result.failure_dst = node.dst;
            }

            if (index->shared_cache)
            {
                const auto cached = index->shared_cache->incoming.find(key);
                if (cached != index->shared_cache->incoming.end())
                {
                    result.diagnostic_cached_sources = cached->second.size();
                    result.diagnostic_window_sources = std::count_if(
                        cached->second.begin(), cached->second.end(),
                        [&](const BackwardResolveSource &source)
                        {
                            return source.tile && withinSearchWindow(
                                source.tile->coord, index->center, index->radius);
                        });
                }

            }

        }

        const auto finish_walk = [&](bool stopped)
        {
            if (deepest && node.depth == result.diagnostic_depth && !has_blocked_path)
                result.diagnostic_fragments = node.suffix();
            return stopped;
        };
        // Materialize the deepest diagnostic suffix while its recursive links are live.
        // Called when this backward Docking frame finishes examining its predecessors.

        const auto *incoming = resolveBackwardSources(*index, key);
        if (!incoming)
            return finish_walk(false);
        if (deepest)
            result.diagnostic_incoming_sources = incoming->size();
        if (max_depth > 0 && node.depth >= max_depth)
        {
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
            if (!source.tile || !source.tile->cb_type ||
                active_path.contains(*source.tile, fpga::CB_NODE_SRC, source.src))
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
                const auto edge = dockingEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const DockingHop previous{&tile, dst, name, &node, edge, {},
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
                const BackwardDockingPath::TileScope tile_path{active_path, tile};
                const BackwardDockingPath::NodeMark path_src{active_path, tile, fpga::CB_NODE_SRC, source.src};
                const BackwardDockingPath::NodeMark path_dst{active_path, tile, fpga::CB_NODE_DST, dst};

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
                    internal_edges.push_back(typedDockingEdge(
                        {&tile, hop.value.first, hop.value.second},
                        {&tile, hop.parent->value.first, hop.parent->value.second}));
                    self(self, *hop.parent);
                };

                append(append, path);
                const auto physical = typedDockingEdge(
                    {&tile, fpga::CB_NODE_SRC, source.src},
                    {node.tile, fpga::CB_NODE_DST, node.dst});
                const DockingHop previous{&tile, dst, dstName(tile, dst),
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
    visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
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
            const DockingHop root{&target_tile, entry.dst, terminal[0].dst_wire_name,
                                  nullptr, {}, terminal};
            const BackwardDockingPath::TileScope tile_path{active_path, target_tile};
            const BackwardDockingPath::NodeMark path_dst{active_path, target_tile, fpga::CB_NODE_DST, entry.dst};
            return walk(walk, root);
        });
        if (compact_finished || result.success || !anchors_only || state_view || stopped_by_caller() ||
            target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
            return compact_finished;

        // The typed chain stays on the recursion stack while its free ingress
        // is traced to a retained branch. Charge both searches to the same allowance.
        size_t work_left = max_expansions - std::min(max_expansions, result.expanded);
        const DockingOptions grounding{.radius = 0,
            .reserved_terminal_joints = reserved_terminal_joints,
            .expansions_left = max_expansions ? &work_left : nullptr, .net_budget = &budget};
        int ingress_expansions = 0;
        const bool typed_finished = visitTypedGroundingEntries(target_tile, pin, grounding, ingress_expansions,
            [&](const DockingHop &arrival)
            {
                result.expanded += ingress_expansions;
                ingress_expansions = 0;
                if (arrival.tile->cb.dst_busy.nodes.testBit(arrival.dst))
                    return false;
                const BackwardDockingPath::TileScope tile_path{active_path, *arrival.tile};
                const BackwardDockingPath::NodeMark path_dst{active_path, *arrival.tile, fpga::CB_NODE_DST, arrival.dst};
                const bool finished = walk(walk, arrival);
                work_left = max_expansions - std::min(max_expansions, result.expanded);
                return finished;
            });
        result.expanded += ingress_expansions;
        return typed_finished;
    });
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
// Trace backward from the input to a mapped Takeoff or a retained arrival.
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

// Ground a trace at an I/O sink within the full-search window.
// Called by traceFixedConnection() and traceMovingConnection(), with calls in 3.4_io_grounding.cpp and docking_test.cpp.
DockingResult dockIOB(fpga::Tile &anchor_tile, int anchor_dst,
                      const std::string &anchor_wire, fpga::Tile &target_tile,
                      NodeMask pin_nodes, bool trace_backward_attempts,
                      NodeMask reserved_terminal_joints, size_t *expansions_left)
{
    constexpr int radius = fpga::FULL_SEARCH_RADIUS;
    return dockGrounding(anchor_tile, anchor_dst, anchor_wire, target_tile,
                         pin_nodes, dockingHopLimit(radius), radius,
                         trace_backward_attempts, reserved_terminal_joints,
                         nullptr, false, false, expansions_left);
}

// Retain the first nonempty cut reported by backward Docking.
// Called by Docking::recordBackwardDstBlock() and Docking::recordBackwardSourceBlock().
void Docking::retainBackwardBlocked(BackwardTakeoffRoute &result,
                                    const std::vector<fpga::RouteCutNode> &cuts)
{
    if (cuts.empty() || !result.blocked_reverse_cut.empty())
        return;
    result.blocked_reverse_cut = cuts;
    ++result.blocked_reverse_edges;
}

// Append terminal nodes from the root through the selected entry.
// Called by Docking::TerminalSearch::enter() and recursively by appendNodes().
void Docking::TerminalSearch::appendNodes(
    const TypedGroundingPath &path, std::vector<BackwardTerminalNode> &nodes)
{
    if (path.parent)
        appendNodes(*path.parent, nodes);
    nodes.push_back(path.node);
}

// Emit each directed edge from the selected entry to the mapped input pin.
// Called by Docking::TerminalSearch::enter() and retainTypedDiagnostic().
// Each edge connects a distinct pair of consecutive nodes on the selected path.
void Docking::TerminalSearch::appendSuffix(
    const TypedGroundingPath &path, fpga::Tile &target, int pin,
    std::vector<fpga::Wire> &suffix)
{
    for (auto *step = &path; step->parent; step = step->parent)
        suffix.push_back(typedDockingEdge(step->node, step->parent->node));

    fpga::Wire endpoint;
    endpoint.type = fpga::Wire::WIRE_TILE_PIN;
    endpoint.from = endpoint.to = target.coord;
    endpoint.local = pin;
    endpoint.setPinDirection(fpga::TILE_PIN_INPUT);
    suffix.push_back(endpoint);
}

// Keep the longest diagnostic fragment sequence reached by this terminal search.
// Called by Docking::TerminalSearch::run() and its predecessor callback.
void Docking::TerminalSearch::retainTypedDiagnostic(
    const TypedGroundingPath &path, const BackwardTerminalNode *blocked,
    fpga::Tile &target, int pin, BackwardTakeoffRoute &result)
{
    if ((path.size == 1 && !blocked) ||
        path.size + (blocked ? 1 : 0) < result.diagnostic_fragments.size())
        return;
    auto &diagnostic = result.diagnostic_fragments;
    diagnostic.clear();
    if (blocked)
        diagnostic.push_back(typedDockingEdge(*blocked, path.node));
    appendSuffix(path, target, pin, diagnostic);
    const auto &failure = blocked ? *blocked : path.node;
    result.failure_tile = failure.tile;
    result.failure_dst = failure.type == fpga::CB_NODE_DST ? failure.node : -1;
}

// Match a typed ingress against the already tried compact paths.
// Called by Docking::TerminalSearch::run().
// An exact match requires the DST and both ordered JOINT identities.
bool Docking::TerminalSearch::triedCompactPath(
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
// Called by Docking::TerminalSearch::run().
bool Docking::TerminalSearch::available(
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

// Log the Tile and typed node at a backward ingress.
// Called by Docking::TerminalSearch::enter().
void Docking::TerminalSearch::debug_ingress(std::ostream *out, fpga::Tile &tile,
                                            fpga::CBNodeNameType type, int node)
{
    if (out)
        *out << "BACKWARD_INGRESS tile=(" << tile.coord.x << ',' << tile.coord.y
             << ") type=" << static_cast<int>(type) << " node=" << node << '\n';
}

// Offer a physical DST entry to the reverse trace and charge the search budget.
// Called by Docking::TerminalSearch::run().
SearchStep Docking::TerminalSearch::enter(
    const TypedGroundingPath &path, fpga::Tile &target, BackwardResolveIndex &index,
    std::ostream *decisions, BackwardTakeoffRoute &result, bool &stopped, int pin) const
{
    if (docking->searchStopped() ||
        remaining_expansions == 0)
    {
        result.expansion_limit_reached = remaining_expansions == 0;
        stopped = true;
        return SearchStep::done;
    }

    --remaining_expansions;
    countRouteSearchExpansion(RouteSearchEngine::docking_backward);
    const auto &current = path.node;
    if (path.parent)
        debug_ingress(decisions, *current.tile, current.type, current.node);
    if (current.type != fpga::CB_NODE_DST)
        return SearchStep::expand;

    const auto at = current.tile->coord;
    const auto *incoming = resolveBackwardSources(index, {at.x, at.y, current.node}, true);
    if ((incoming && !incoming->empty()) || current.tile->incoming_dst_nodes.testBit(current.node))
    {
        BackwardTerminalIngress ingress{current.tile, current.node, pin};
        ingress.nodes.reserve(path.size);
        ingress.suffix.reserve(path.size);
        appendNodes(path, ingress.nodes);
        appendSuffix(path, target, pin, ingress.suffix);
        if (docking->visitLeasedIngress(ingress, target, visitor))
            return SearchStep::done;
    }

    // Offer a marked DST only for an exact source landing.
    return current.tile->cb.dst_deadend.nodes.testBit(current.node)
               ? SearchStep::stop : SearchStep::expand;
}

// Hand the mapped input to bounded combinational Grounding search.
// Called by Docking::visitBackwardTerminals().
bool Docking::TerminalSearch::run(
    fpga::Tile &target, BackwardResolveIndex &index, std::ostream *decisions,
    BackwardTakeoffRoute &result, bool &stopped, int pin) const
{
    if (target.isPinNodeLeased(pin))
        return false;
    // Keep room in the shared trace allowance to prove an occupied Grounding.
    size_t remaining_ingress_expansions =
        route_detail::full_search_states_per_hop * dockingHopLimit(fpga::FULL_SEARCH_RADIUS);
    const auto enter_path = [&](const TypedGroundingPath &path)
    {
        if (remaining_ingress_expansions == 0)
            return SearchStep::done;
        --remaining_ingress_expansions;
        return enter(path, target, index, decisions, result, stopped, pin);
    };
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
        if (available(node, target, pin))
            return true;
        retainTypedDiagnostic(path, &node, target, pin, result);
        return false;
    };
    const auto exhausted = [&](const TypedGroundingPath &path)
    {
        retainTypedDiagnostic(path, nullptr, target, pin, result);
    };
    const auto stop_learning = [&]
    {
        return docking->searchStopped() || remaining_ingress_expansions == 0 ||
               remaining_expansions == 0;
    };
    // This ingress walk leaves a Crossbar only through resolved LOCAL links.
    // The reverse trace begins once the walk reaches a physical DST.
    const auto &device = fpga::Device::current();
    const int local_link_range = std::max(device.size_width, device.size_height);
    const TypedGroundingSearch search{
        target.coord, local_link_range, &index, enter_path, can_follow, exhausted,
        true, false, stop_learning, &reserved_terminal_joints};
    const bool joined = fastSearch(search, {{&target, fpga::CB_NODE_LOCAL, pin}, nullptr});
    if (!joined && result.success)
    {
        result.success = false;
        result.fragments.clear();
    }
    return joined;
}
// Trace alternate Grounding paths through Crossbar arcs and resolved LOCAL links within the ingress allowance.
// Called by Docking::visitBackwardTerminals() after the compact entries.

// Present the caller's explicit driver view only at the Docking boundary.
// Called by Docking::visitLeasedIngress().
// Every saved state belongs to a different Tile whose leases must be installed.
Docking::DriverStateScope::DriverStateScope(const Docking &docking)
{
    if (docking.driver_state)
        for (const auto &[tile, state] : *docking.driver_state)
            if (tile)
            {
                saved.emplace_back(tile, tile->cb);
                tile->cb.restoreLeases(state);
            }

}

// Restore the saved driver Tile leases in reverse order.
// Called on scope exit in Docking::visitLeasedIngress().
// Restore operations follow the reverse order of the saved Tile states.
Docking::DriverStateScope::~DriverStateScope()
{
    for (auto at = saved.rbegin(); at != saved.rend(); ++at)
        at->first->cb.restoreLeases(at->second);
}

// Access the exact typed occupancy bit used by an ingress path.
// Called by Docking::TerminalLeaseScope::~TerminalLeaseScope(), Docking::visitLeasedIngress() and DriverDockingSearch::next().
NodeMask &Docking::terminalMask(fpga::Tile &tile, fpga::CBNodeNameType type)
{
    return terminalMask(tile.cb, type);
}

// Access a typed node mask in a caller-supplied occupancy view.
// Called by terminalMask() and RouteDesign::routeOutTry().
NodeMask &Docking::terminalMask(fpga::CBState &state, fpga::CBNodeNameType type)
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
// Called on scope exit in Docking::visitLeasedIngress().
// Each lease refers to a specific Tile, node type and bit.
Docking::TerminalLeaseScope::~TerminalLeaseScope()
{
    if (leased)
        for (const auto &node : nodes)
            terminalMask(*node.tile, node.type).clearBit(node.node);
}

// Lease only the selected ingress nodes; the recursive trace leases each hop.
// Called by Docking::TerminalSearch::enter(), Docking::visitBackwardTerminals() and TraceRouteBackward::run().
// Each ingress node has its own lease mask and must be checked before the branch is claimed.
bool Docking::visitLeasedIngress(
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
    return visitor(ingress);
}

// Describe one compact DST-to-LOCAL connection and the nodes it must lease.
// Called by Docking::visitBackwardTerminals() and visitTrunkGrounding().
BackwardTerminalIngress Docking::compactIngress(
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
                                  const BackwardResolveIndex &index)
{
    using namespace fpga;
    auto &crossbar = *target.cb_type;
    crossbar.ensureDerivedMasks();
    std::array<NodeMask, CB_NODE_DST + 1> reachable;
    const auto mark = [&](auto &visit, CBNodeNameType type, int node) -> void
    {
        auto &nodes = reachable[type];
        if (nodes.testBit(node))
            return;
        nodes.setBit(node);
        CrossbarTraversal::visitSuccessors(crossbar, type, node,
            [&](CBNodeNameType next_type, int next_node)
            {
                visit(visit, next_type, next_node);
                return false;
            });
    };
    crossbar.valid_dst_nodes.for_each_set_bit([&](int dst)
    {
        mark(mark, CB_NODE_DST, dst);
        return false;
    });
    const auto &incoming = index.shared_cache ? index.shared_cache->local_incoming
                                              : index.local_incoming;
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
// Mark the target Crossbar nodes reachable from DSTs and resolved LOCAL ingress.
// Called by Docking::visitBackwardTerminals() for noncompact ingress.

void Docking::visitBackwardTerminals(
    fpga::Tile &target, NodeMask pins, fpga::Coord source_hint,
    BackwardResolveIndex &index, std::ostream *decisions,
    BackwardTakeoffRoute &result, bool &stopped, size_t &remaining_expansions,
    const NodeMask &reserved_terminal_joints,
    const std::function<bool(const BackwardTerminalIngress &)> &visitor) const
{
    const auto &trace = index.shared_cache ? index.shared_cache->trace : index.trace;
    const auto directions = trace.dst_directions.find(&target);
    const auto *direction_masks = directions == trace.dst_directions.end()
        ? nullptr : &directions->second;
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
            const auto *incoming = resolveBackwardSources(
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
                if (visitLeasedIngress(ingress, target, visitor))
                    return true;
            }

        }

        return false;
    });

    if (result.success || stopped)
        return;

    const auto reachable = terminalNodesReachableFromIngress(target, pins, index);
    TerminalSearch typed_walk{this, visitor, remaining_expansions, reserved_terminal_joints, reachable};
    visitSearchNodes(*target.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
    {
        return typed_walk.run(target, index, decisions, result, stopped, pin);
    });
}
// Try live compact entries and bounded typed ingress paths while preserving packed reservations.
// Called by TraceRouteBackward::run() and moveTrunkSink().

// Visit the exact incoming physical arcs used by reverse tracing.
// Called by Docking::TerminalSearch::enter() and RouteDesign::repairTaskGapsImpl(), with calls in
// 6.1_close_nearby_gap.cpp, backwards_resolve.cpp and source_candidate_inputs.cpp.
void visitBackwardPhysicalSources(
    BackwardResolveIndex &index, fpga::Coord at, fpga::CBNodeNameType type,
    int node, const fpga::RepairIncomingSourceVisitor &visit)
{
    if (type == fpga::CB_NODE_DST)
    {
        if (const auto *sources =
                resolveBackwardSources(index, {at.x, at.y, node}, true))
            visitSearchRange(0, sources->size(), [&](size_t at)
            {
                const auto &source = (*sources)[at];
                if (source.tile)
                    visit(source.tile->coord, fpga::CB_NODE_SRC, source.src);
                return false;
            });
    }

    const auto &locals = index.shared_cache ? index.shared_cache->local_incoming
                                            : index.local_incoming;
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
