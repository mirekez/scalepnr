#include "FullSearch.h"
#include "RouteSearchBudget.h"
#include "FastSearch.h"
#include "Docking.h"
#include "LocalSearch.h"
#include "SearchNodeMask.h"

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
#include "Device.h"
#include "RouteTileVisit.h"
#include "TraceRouteCommon.h"
#include "Wire.h"
#include <absl/container/flat_hash_map.h>
#include <absl/container/flat_hash_set.h>
#endif

#include <bit>
#include <numeric>

#include <algorithm>
#include <array>
#include <cstdlib>

namespace pnr
{
using namespace fpga;

// Check whether both coordinate offsets fit the square search radius.
// Called by DriverDockingSearch::land(), DriverDockingSearch::visitBlockedJumps(),
// TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryFixedDriverDocking(),
// buildBackwardResolveIndex(), dockGroundingFromSink(), dockTakeoffFromDriver(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), routeBackwardToTakeoff(), traceFixedConnection() and withinRepairFullSearch().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius)
{
    return std::abs(candidate.x - target.x) <= radius &&
           std::abs(candidate.y - target.y) <= radius;
}

// Exhaust numeric alternatives in order.
// Called by Docking::TerminalSearch::trace(), Docking::TerminalSearch::tried_compact_path(),
// DriverDockingSearch::blockedStart(), dockGroundingFromSink(), fullSearch(),
// routeBackwardToTakeoff() and visitBackwardPhysicalSources().
// Each visitor result determines whether the remaining numeric interval must be searched.
//
// A successful visitor ends the scan.
bool fullSearch(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit)
{
    if (begin >= end)
        return false;
    if (end - begin == 1)
        return visit(begin);
    const size_t middle = begin + (end - begin) / 2;
    return fullSearch(begin, middle, visit) || fullSearch(middle, end, visit);
}

// Visit set bits recursively within one mask range.
// Called by both numeric fullSearch() overloads and recursively by itself.
template<typename Mask, typename Visit>
static bool searchMaskRange(const Mask &mask, int begin, int end, const Visit &visit)
{
    const int first = mask.nextSetBit(begin);
    if (first < 0 || first >= end)
        return false;
    const int second = mask.nextSetBit(first + 1);
    if (second < 0 || second >= end)
        return visit(first);
    const int middle = first + (end - first) / 2;
    return searchMaskRange(mask, first, middle, visit) ||
           searchMaskRange(mask, middle, end, visit);
}

// Search raw numeric mask ranges supplied without Crossbar type information.
// Called by the compatibility numeric search and range-based tests.
bool fullSearch(const NodeMask &mask, int begin, int end,
                absl::FunctionRef<bool(int)> visit)
{
    return searchMaskRange(mask, begin, end, visit);
}

// Search the selected 256-bit or 1024-bit bank in external numeric order.
// Called by FullSearch traversals, Docking and Repair.
bool fullSearch(const CBType &type, CBNodeNameType kind, const NodeMask &mask,
                absl::FunctionRef<bool(int)> visit)
{
    return visitSearchMask(type, kind, mask, 0, CB_MAX_NODES,
        [&](const auto &packed, int begin, int end, const auto &decode)
        {
            return searchMaskRange(packed, begin, end, [&](int bit) { return visit(decode(bit)); });
        });
}

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
// Track typed node visits in two independently sized banks for each Tile.
// Created by fullSearch() and markJointDstDeadend().
class TypedSearchNodes
{
    std::unordered_map<const Tile *, std::array<NodeMask256, 2>> small;
    std::unordered_map<const Tile *, std::array<NodeMask1024, 2>> large;
    std::unordered_map<const Tile *, std::unordered_set<uint64_t>> sparse;

public:
    using Banks = std::array<__uint128_t *, 2>;

    // Get stable mask storage for the Tile's two banks.
    // Called by fullSearch(), visitTypedGroundingPath() and markJointDstDeadend().
    Banks banks(Tile &tile)
    {
        auto &type = *tile.cb_type;
        if (!type.node_banks_valid) type.rebuildNodeBanks();
        if (type.size == 0)
        {
            auto &masks = small[&tile];
            return {masks[0].words.data(), masks[1].words.data()};
        }
        auto &masks = large[&tile];
        return {masks[0].words.data(), masks[1].words.data()};
    }

    // Visit an exact typed node once along a path or across a whole predecessor component.
    // Called by fullSearch(), visitTypedGroundingPath() and markJointDstDeadend().
    template<bool ClearOnReturn = true, typename Visit>
    bool visit(const BackwardTerminalNode &node, const Banks &masks, Visit &&then)
    {
        const int index = node.tile->cb_type->bankNodeNumber(node.type, node.node);
        if (index < 0)
        {
            // Old replay fixtures can introduce nodes outside the declared topology.
            auto &legacy = sparse[node.tile];
            const auto key = (uint64_t(node.type) << 32) | uint32_t(node.node);
            if (!legacy.insert(key).second) return false;
            const bool found = then();
            if constexpr (ClearOnReturn) legacy.erase(key);
            return found;
        }
        const bool jump = node.type == CB_NODE_SRC || node.type == CB_NODE_DST;
        auto &word = masks[jump][index / 128];
        const auto bit = __uint128_t{1} << (index % 128);
        if (word & bit) return false;
        word |= bit;
        const bool found = then();
        if constexpr (ClearOnReturn) word &= ~bit;
        return found;
    }
};

void markJointDstDeadend(Tile &tile, int joint, const BackwardResolveIndex *index,
                        RouteSearchBudget *budget, const NodeMask *reserved_joints,
                        uint8_t typed_visits)
{
    auto &deadends = tile.cb.joint_dst_deadend.nodes;
    if (!index || deadends.testBit(joint) || RouteSearchBudget::expired(budget))
        return;
    const auto &trace = index->shared_cache ? index->shared_cache->trace : index->trace;
    if (!trace.complete_local_topology)
        return;
    const auto &incoming = index->shared_cache ? index->shared_cache->local_incoming
                                              : index->local_incoming;
    TypedSearchNodes visited;
    const auto may_reach_dst = [&](const auto &self, Tile &current,
                                   CBNodeNameType type, int node,
                                   const TypedSearchNodes::Banks &banks) -> bool
    {
        // A landed DST can be the retained anchor or an endpoint eligible for a cut.
        if (type == CB_NODE_DST || RouteSearchBudget::expired(budget))
            return true;
        const auto at = current.coord;
        const bool start_tile = &current == &tile;
        return visited.visit<false>({&current, type, node}, banks, [&]
        {
            const auto &known_deadends = current.cb.joint_dst_deadend.nodes;
            if (type == CB_NODE_JOINT && known_deadends.testBit(node))
                return false;
            const bool occupied_by_path = current.route_visits > (start_tile ? typed_visits : 0);
            const auto *reserved = start_tile ? reserved_joints : nullptr;
            if (!occupied_by_path &&
                (congestionNodeMask(current.cb, type).testBit(node) ||
                 (type == CB_NODE_LOCAL && (current.isPinNodeLeased(node) || inputLocalReserved(current, node))) ||
                 (type == CB_NODE_JOINT && (reserved ? reserved->testBit(node) : inputJointReserved(current, node)))))
            {
                // The root's own lease or reservation cannot prove anything
                // about its predecessors. Treat that proof as inconclusive.
                return start_tile && type == CB_NODE_JOINT && node == joint;
            }

            if (FullSearch::predecessors(*current.cb_type, type, node,
                    [&](CBNodeNameType previous_type, int previous)
                    { return self(self, current, previous_type, previous, banks); }, known_deadends))
                return true;
            const auto links = incoming.find({at.x, at.y, type, node});
            return links != incoming.end() &&
                std::ranges::any_of(links->second, [&](const auto &source)
                {
                    const auto source_banks = source.tile == &current ? banks : visited.banks(*source.tile);
                    return self(self, *source.tile, CB_NODE_LOCAL, source.local, source_banks);
                });
        });
    };
    if (!may_reach_dst(may_reach_dst, tile, CB_NODE_JOINT, joint, visited.banks(tile)))
        deadends.setBit(joint);
}
// Mark a reverse JOINT deadend after checking its remaining predecessor component.
// Called by visitTypedGroundingPath(), TraceRouteBackward::next(), reverse Docking and traceMovingConnection().

static bool visitTypedGroundingPath(const TypedGroundingSearch &search,
                                    const TypedGroundingPath &path, RouteSearchBudget &budget,
                                    bool &reached_dst, TypedSearchNodes &active,
                                    const TypedSearchNodes::Banks &banks,
                                    std::optional<unsigned> intermediate_nodes_left)
{
    if (RouteSearchBudget::expired(&budget))
        return false;
    const auto &current = path.node;
    const RouteTileVisit entrance{
        (path.parent ? current.tile != path.parent->node.tile : search.count_root)
            ? current.tile : nullptr};
    if (!entrance.accepted)
        return false;
    bool found_dst = current.type == CB_NODE_DST;
    const SearchStep step = search.enter(path);
    if (step == SearchStep::done)
        return true;
    if (step == SearchStep::stop)
    {
        reached_dst |= found_dst;
        return false;
    }

    const auto follow = [&](const BackwardTerminalNode &previous)
    {
        if (!previous.tile || !previous.tile->cb_type ||
            !withinSearchWindow(previous.tile->coord, search.target, search.radius))
            return false;
        auto remaining = intermediate_nodes_left;
        if (remaining && (previous.type == CB_NODE_LOCAL || previous.type == CB_NODE_JOINT))
        {
            if (*remaining == 0)
                return false;
            --*remaining;
        }
        const auto next_banks = previous.tile == current.tile ? banks : active.banks(*previous.tile);
        return active.visit(previous, next_banks, [&]
        {
            return search.available(path, previous) &&
                   visitTypedGroundingPath(search, {previous, &path}, budget,
                                           found_dst, active, next_banks, remaining);
        });
    };
    const auto visit = [&](CBNodeNameType kind, int id)
    {
        return follow({current.tile, kind, id});
    };
    const auto &crossbar = *current.tile->cb_type;
    static const NodeMask no_deadends;
    const auto &joint_deadends = search.check_joint_deadends
        ? current.tile->cb.joint_dst_deadend.nodes : no_deadends;
    if (search.forward ? FullSearch::visitSuccessors(crossbar, current.type, current.node, visit)
                       : FullSearch::predecessors(crossbar, current.type, current.node, visit, joint_deadends))
        return true;

    if (search.incoming)
    {
        const auto &index = *search.incoming;
        const auto &locals = index.shared_cache ? index.shared_cache->local_incoming
                                                : index.local_incoming;
        const auto at = current.tile->coord;
        const auto incoming = locals.find({at.x, at.y, current.type, current.node});
        if (incoming != locals.end() && fullSearch(0, incoming->second.size(), [&](size_t i)
            {
                const auto &source = incoming->second[i];
                return follow({source.tile, CB_NODE_LOCAL, source.local});
            }))
            return true;
    }

    reached_dst |= found_dst;
    if (!search.forward && search.check_joint_deadends && search.incoming && current.type == CB_NODE_JOINT &&
        !found_dst && !search.stopped())
    {
        // This typed walk tracks its own Tile entrances without leasing them.
        const bool target = current.tile->coord == search.target;
        uint8_t typed_visits = target ? search.unleased_target_visits : 0;
        for (auto *hop = &path; hop; hop = hop->parent)
            if (hop->node.tile == current.tile &&
                (hop->parent ? hop->parent->node.tile != current.tile : search.count_root))
                ++typed_visits;
        markJointDstDeadend(*current.tile, current.node, search.incoming, &budget,
                            target ? search.root_reserved_joints : nullptr,
                            typed_visits);
    }
    search.exhausted(path);
    return false;
}
// Follow typed Grounding arcs with live leases and the caller's reverse dead-end policy.
// Called by fullSearch() and recursively by visitTypedGroundingPath().

// Start a typed search at a mapped LOCAL with the caller's endpoint depth and search timer.
// Called by fastSearch(), Docking::visitLocalEndpoint(), Docking::TerminalSearch::run() and visitTypedGroundingEntries().
bool fullSearch(const TypedGroundingSearch &search, const TypedGroundingPath &path,
                std::optional<unsigned> intermediate_nodes_left)
{
    RouteSearchBudget budget{intermediate_nodes_left
        ? (search.forward ? "fastSearchLocalForward" : "fastSearchLocalBackward")
        : (search.forward ? "fullSearchLocalForward" : "fullSearchLocalBackward")};
    RouteSearchBudget::enterSearch(&budget);
    bool reached_dst = false;
    TypedSearchNodes active;
    const auto with_prefix = [&](const auto &self, const TypedGroundingPath &prefix,
                                 absl::FunctionRef<bool()> next) -> bool
    {
        const auto with_node = [&]
        {
            return active.visit(prefix.node, active.banks(*prefix.node.tile), next);
        };
        return prefix.parent ? self(self, *prefix.parent, with_node) : with_node();
    };
    const auto banks = active.banks(*path.node.tile);
    const auto start = [&]
    {
        return active.visit(path.node, banks, [&]
        {
            return visitTypedGroundingPath(search, path, budget, reached_dst, active, banks,
                                           intermediate_nodes_left);
        });
    };
    const bool joined = path.parent ? with_prefix(with_prefix, *path.parent, start) : start();
    return !RouteSearchBudget::expired(&budget) && joined;
}

// Enumerate direct and bridged departures, with an optional already-owned exact SRC.
// Called by fastSearch(), visitReverseRoute() and RouteRepair's GAP searches.
bool fullSearch(Tile &tile, int dst, const CrossbarSearchLimits &limits,
                absl::FunctionRef<bool(CrossbarExit)> visit, int exact_src, bool retained_src)
{
    auto &type = *tile.cb_type;
    type.ensureDerivedMasks();
    NodeMask blocked = tile.cb.src_busy.nodes;
    if (retained_src && exact_src >= 0)
        blocked.clearBit(exact_src);
    blocked |= limits.used_sources;
    const auto offer = [&](NodeMask sources, CrossbarExit exit)
    {
        sources &= ~blocked;
        if (exact_src >= 0)
        {
            exit.src = exact_src;
            return sources.testBit(exact_src) && visit(exit);
        }

        return fullSearch(type, CB_NODE_SRC, sources, [&](int src)
        {
            exit.src = src;
            return visit(exit);
        });
    };
    if (exact_src < 0 && fullSearch(type, CB_NODE_SRC, limits.shared_sources & ~limits.used_sources, [&](int src) { return visit({src}); }))
        return true;
    if (offer(type.dst_src.get(dst).nodes, {-1}))
        return true;

    const NodeMask free_joints = ~(tile.cb.joint_busy.nodes | limits.used_joints);
    const NodeMask entry_joints = type.dst_joint.get(dst).nodes & free_joints;
    if (fullSearch(type, CB_NODE_JOINT, entry_joints, [&](int first)
        {
            if (offer(type.joint_src.get(first).nodes, {-1, -1, first}))
                return true;
            return fullSearch(type, CB_NODE_JOINT, type.joint_joint.get(first).nodes & free_joints, [&](int second)
                {
                    return second != first &&
                           offer(type.joint_src.get(second).nodes, {-1, -1, second, first});
                });
        }))
        return true;

    const NodeMask locals = type.dst_local.get(dst).nodes &
        ~(tile.cb.local_busy.nodes | tile.pin_state.leased_nodes | limits.used_locals);
    return fullSearch(type, CB_NODE_LOCAL, locals, [&](int local)
    {
        return !inputLocalReserved(tile, local) &&
               offer(type.local_src.get(local).nodes, {-1, local});
    });
}

NodeMask candidateDstsForSrc(Tile &tile, int src)
{
    auto &type = *tile.cb_type;
    type.ensureDerivedMasks();
    NodeMask predecessors = type.dsts_reaching_src.get(src).nodes;
    for (const auto &[local, exits] : type.local_src.values)
        if (exits.nodes.testBit(src) && !tile.cb.local_busy.nodes.testBit(local) &&
            !tile.isPinNodeLeased(local) && !inputLocalReserved(tile, local))
            predecessors |= type.dsts_reaching_local.get(local).nodes;
    return predecessors;
}
// Gather the DST candidates for one SRC, accounting for unavailable LOCAL relays.
// Called by visitReverseRoute() and RouteRepair::run() before testing exact paths.
// Inspect each LOCAL relay because its pin lease and packed-input reservation are separate checks.

static bool visitReverseRoute(
    const ReverseRouteSearch &search, Tile &landing, int dst, int hops,
    const SearchJump *suffix,
    absl::flat_hash_set<std::tuple<int, int, int>> &active, RouteSearchBudget &budget)
{
    if (RouteSearchBudget::expired(&budget) || search.stopped())
        return false;
    if (search.join(landing, dst, suffix))
        return true;
    if (hops == 0 || (suffix && landing.cb.dst_deadend.nodes.testBit(dst)))
        return false;
    const RouteTileVisit entrance{suffix && &suffix->landing == &landing ? nullptr : &landing};
    if (!entrance.accepted)
        return false;
    const auto key = std::tuple{landing.coord.x, landing.coord.y, dst};
    if (active.contains(key))
        return false;
    if (!search.expand(landing, dst))
        return false;

    active.insert(key);
    bool joined = false;
    const auto visit_incoming = [&](auto &&visit)
    {
        search.incoming(landing.coord, CB_NODE_DST, dst, [&](Coord at, CBNodeNameType kind, int src)
        {
            if (joined || RouteSearchBudget::expired(&budget) || search.stopped() || kind != CB_NODE_SRC || src < 0)
                return;
            auto *tile = Device::current().getTile(at.x, at.y);
            if (tile && tile->cb_type && !tile->cb.src_busy.nodes.testBit(src))
                visit(*tile, src);
        });
    };
    // Visit the free physical sources that can supply this exact landing.
    // Called for the immediate joins and recursive predecessors in visitReverseRoute().

    if (search.forward_arrivals)
        visit_incoming([&](Tile &tile, int src)
        {
            const auto *arrivals = (*search.forward_arrivals)(tile);
            if (!arrivals)
                return;
            const NodeMask matches = candidateDstsForSrc(tile, src) & *arrivals;
            joined = fullSearch(*tile.cb_type, CB_NODE_DST, matches, [&](int previous)
            {
                return fullSearch(tile, previous, {}, [&](CrossbarExit exit)
                {
                    const SearchJump hop{exit, landing, dst, suffix};
                    return search.join(tile, previous, &hop);
                }, src);
            });
        });

    const auto follow_predecessors = [&](Tile &tile, int src)
    {
        const auto visit_previous = [&](int previous)
        {
            if (RouteSearchBudget::expired(&budget) || search.stopped())
                return true;
            return fullSearch(tile, previous, {}, [&](CrossbarExit exit)
            {
                const SearchJump hop{exit, landing, dst, suffix};
                joined = tile.cb.dst_busy.nodes.testBit(previous)
                    ? search.join(tile, previous, &hop)
                    : visitReverseRoute(search, tile, previous, hops - 1, &hop, active, budget);
                return joined;
            }, src);
        };
        // With one hop left, the predecessor has to be a join. Skip other
        // Crossbars and try the exact DST without walking their LOCAL rows.
        if (hops == 1 && search.sole_join_tile)
        {
            if (&tile == search.sole_join_tile)
                visit_previous(search.sole_join_dst);
            return;
        }

        const NodeMask predecessors = candidateDstsForSrc(tile, src);
        const DirectionMasks *directions = nullptr;
        if (search.prepared_trace)
        {
            const auto &by_tile = search.prepared_trace->dst_directions;
            const auto found = by_tile.find(&tile);
            if (found != by_tile.end())
                directions = &found->second;
        }
        if (directions)
        {
            const Coord angle = search.anchor - tile.coord;
            BackwardDstCursor order;
            for (int previous; (previous = fastSearch(*tile.cb_type, directions, angle, order, predecessors)) >= 0;)
                if (visit_previous(previous))
                    break;
        }
        else
            fullSearch(*tile.cb_type, CB_NODE_DST, predecessors, visit_previous);
    };
    // Follow the angle-ranked predecessors after the exact joins have been checked.
    // Passed to visit_incoming() for the recursive phase of visitReverseRoute().
    // Each DST has a separate ordered path and its own active Tile visits.
    if (!joined)
        visit_incoming(follow_predecessors);
    active.erase(key);
    return joined;
}
// Check exact forward arrivals across every incoming jump before descending into any predecessor.
// Called by fullSearch() and recursively by visitReverseRoute().

bool fullSearch(const ReverseRouteSearch &search, Tile &tile, int dst, int max_hops)
{
    if (max_hops <= 0)
        return false;
    RouteSearchBudget budget{"fullSearchGapBackward"};
    RouteSearchBudget::enterSearch(&budget);
    absl::flat_hash_set<std::tuple<int, int, int>> active;
    const bool joined = visitReverseRoute(search, tile, dst, max_hops, nullptr, active, budget);
    return !RouteSearchBudget::expired(&budget) && joined;
}
// Trace incoming paths to an exact join once within the supplied hop limit.
// Called by RouteRepair::joinGapBackward().

bool findGapBridge(const ReverseRouteSearch &search, const SearchPosition &start,
                   Tile &finish, const NodeMask &finish_dsts, int max_hops, size_t max_labels,
                   std::optional<absl::FunctionRef<void(Tile &, int, CrossbarSearchLimits &)>> shared_departures)
{
    if (finish_dsts == NodeMask{} || max_labels <= 2 ||
        (&start.tile != &finish && !RouteTileVisit::available(&finish)))
        return false;

    RouteSearchBudget budget{"fullSearchGapBridge"};
    RouteSearchBudget::enterSearch(&budget);
    const auto stopped = [&] { return RouteSearchBudget::expired(&budget) || search.stopped(); };
    using Arrival = std::pair<Tile *, int>;
    struct Hop
    {
        Arrival arrival;
        size_t parent;
        CrossbarExit exit;
        int depth;
    };
    struct Frontier
    {
        std::vector<Hop> hops;
        absl::flat_hash_map<Arrival, size_t> by_arrival;
        size_t next = 0;
    };

    const Arrival first{&start.tile, start.dst};
    CrossbarSearchLimits start_limits;
    if (shared_departures && start.tile.cb.dst_busy.nodes.testBit(start.dst))
        (*shared_departures)(start.tile, start.dst, start_limits);
    Frontier forward{{{first, 0, {-1}, 0}}, {{first, 0}}};
    Frontier backward;
    fullSearch(*finish.cb_type, CB_NODE_DST, finish_dsts, [&](int dst)
    {
        const Arrival last{&finish, dst};
        const size_t label = backward.hops.size();
        backward.by_arrival.emplace(last, label);
        backward.hops.push_back({last, label, {-1}, 0});
        return label + 2 >= max_labels;
    });
    const auto replay_prefix = [&](const auto &replay, size_t label, const SearchJump *suffix) -> bool
    {
        if (!label)
            return search.join(start.tile, start.dst, suffix);
        const Hop &hop = forward.hops[label];
        const auto [tile, dst] = hop.arrival;
        const RouteTileVisit entrance{tile == forward.hops[hop.parent].arrival.first ? nullptr : tile};
        const SearchJump edge{hop.exit, *tile, dst, suffix};
        return entrance.accepted && replay(replay, hop.parent, &edge);
    };
    // Rebuild the forward part on the stack with its physical Tile visits held.
    // Called by the suffix replay and recursively from the meeting to the start.

    const auto replay_suffix = [&](const auto &replay, size_t label,
                                   absl::FunctionRef<bool(const SearchJump *)> accept) -> bool
    {
        const Hop &hop = backward.hops[label];
        if (hop.parent == label)
            return accept(nullptr);
        const auto [tile, dst] = backward.hops[hop.parent].arrival;
        const RouteTileVisit entrance{tile == hop.arrival.first ? nullptr : tile};
        return entrance.accepted && replay(replay, hop.parent, [&](const SearchJump *tail)
        {
            const SearchJump edge{hop.exit, *tile, dst, tail};
            return accept(&edge);
        });
    };
    // Hold visits in the reverse part while assembling the exact suffix for the join.
    // Called by findGapBridge() and recursively from the meeting to the retained end.
    bool joined = false;
    const auto full = [&] { return forward.hops.size() + backward.hops.size() >= max_labels; };
    const auto record = [&](Frontier &frontier, const Frontier &opposite, bool reversing,
                            size_t parent, Arrival arrival, CrossbarExit exit)
    {
        const size_t label = frontier.hops.size();
        if (frontier.by_arrival.try_emplace(arrival, label).second)
        {
            const int depth = frontier.hops[parent].depth + 1;
            frontier.hops.push_back({arrival, parent, exit, depth});
            const auto other = opposite.by_arrival.find(arrival);
            if (other != opposite.by_arrival.end() && depth + opposite.hops[other->second].depth <= max_hops)
            {
                const size_t prefix = reversing ? other->second : label;
                const size_t suffix = reversing ? label : other->second;
                joined = replay_suffix(replay_suffix, suffix, [&](const SearchJump *tail)
                {
                    return replay_prefix(replay_prefix, prefix, tail);
                });
            }
        }
        return joined || full();
    };
    // Keep one shortest arrival from each end and recognize an exact physical meeting.
    // Called by both directions of the free GAP search.

    const CrossbarSearchLimits free_exits;
    const auto forward_step = [&](const Hop &hop, size_t parent)
    {
        auto &[tile, dst] = hop.arrival;
        std::optional<CrossbarSearchLimits> shared;
        if (parent != 0 && shared_departures && tile->cb.dst_busy.nodes.testBit(dst))
            (*shared_departures)(*tile, dst, shared.emplace());
        const auto &limits = parent == 0 ? start_limits : shared ? *shared : free_exits;
        fullSearch(*tile, dst, limits, [&](CrossbarExit exit)
        {
            Device::JumpTargetCursor cursor;
            TileJumpTarget target;
            const auto [first, last] = limits.shared_jumps.equal_range(exit.src);
            const bool source_leased = tile->cb.src_busy.nodes.testBit(exit.src);
            while (!stopped() && Device::current().nextJumpTarget(*tile, exit.src, cursor, target))
            {
                if (source_leased && std::none_of(first, last, [&](const auto &entry)
                {
                    return entry.second.to == target.tile->coord && entry.second.dst == target.dst_node;
                }))
                    continue;
                const Arrival arrival{target.tile, target.dst_node};
                if (target.tile != tile && !RouteTileVisit::available(target.tile))
                    continue;
                const bool is_end = target.tile == &finish && finish_dsts.testBit(target.dst_node);
                if (!is_end && (!target.tile->cb_type ||
                    (!source_leased && target.tile->cb.dst_busy.nodes.testBit(target.dst_node)) ||
                    target.tile->cb.dst_deadend.nodes.testBit(target.dst_node)))
                    continue;
                if (target.tile != &finish && tile->cb.src_deadend.nodes.testBit(exit.src))
                    continue;
                if (record(forward, backward, false, parent, arrival, exit))
                    return true;
            }
            return false;
        });
    };
    // Follow free exits and the exact shared landings of the current DST.
    // Called by the recursive frontier search.
    // Each SRC can land on several physical DSTs with different leases.

    const auto backward_step = [&](const Hop &hop, size_t parent)
    {
        auto &[landing, dst] = hop.arrival;
        search.incoming(landing->coord, CB_NODE_DST, dst, [&](Coord at, CBNodeNameType kind, int src)
        {
            if (joined || full() || stopped() || kind != CB_NODE_SRC || src < 0 || src >= CB_MAX_NODES)
                return;
            auto *tile = Device::current().getTile(at.x, at.y);
            if (!tile || !tile->cb_type || tile->cb.src_busy.nodes.testBit(src) ||
                (landing != &finish && tile->cb.src_deadend.nodes.testBit(src)))
                return;
            // An intermediate Tile must have an entrance left under the
            // retained path. The forward anchor already holds its own visit.
            if (tile != landing && tile != &start.tile && !RouteTileVisit::available(tile))
                return;
            const NodeMask candidates = candidateDstsForSrc(*tile, src);
            NodeMask predecessors = candidates & ~(tile->cb.dst_busy.nodes | tile->cb.dst_deadend.nodes);
            if (tile == &start.tile)
                predecessors.setBit(start.dst);
            for (const auto &[opening_src, opening] : start_limits.shared_jumps)
                if (opening.to == at && candidates.testBit(opening.dst) &&
                    forward.by_arrival.contains({tile, opening.dst}))
                    predecessors.setBit(opening.dst);
            fullSearch(*tile->cb_type, CB_NODE_DST, predecessors, [&](int previous)
            {
                const Arrival arrival{tile, previous};
                if (backward.by_arrival.contains(arrival))
                    return false;
                fullSearch(*tile, previous, {}, [&](CrossbarExit exit)
                {
                    record(backward, forward, true, parent, arrival, exit);
                    return true;
                }, src);
                return joined || full();
            });
        });
    };
    // Follow live incoming SRCs and allow a join at a proved shared opening's arrival.
    // Called by the recursive frontier search.

    const auto visit_layer = [&](const auto &visit) -> void
    {
        const size_t forward_count = forward.hops.size() - forward.next;
        const size_t backward_count = backward.hops.size() - backward.next;
        if (joined || full() || !forward_count || !backward_count || stopped())
            return;
        const bool opening_shared_jumps = forward.next == 0 && start_limits.shared_sources != NodeMask{};
        const bool reversing = !opening_shared_jumps && backward_count <= forward_count;
        auto &frontier = reversing ? backward : forward;
        const size_t end = frontier.hops.size();
        for (; frontier.next < end && !joined && !full() && !stopped(); ++frontier.next)
        {
            const Hop hop = frontier.hops[frontier.next];
            const auto [tile, dst] = hop.arrival;
            if (hop.depth >= max_hops || !search.expand(*tile, dst))
                return;
            if (reversing)
                backward_step(hop, frontier.next);
            else
                forward_step(hop, frontier.next);
        }
        visit(visit);
    };
    // Expand the smaller pending layer before increasing either side's hop depth.
    // Called from findGapBridge() and recursively for each subsequent layer.
    // Each arrival needs its own physical and lease checks before generating neighbors.
    visit_layer(visit_layer);
    return !RouteSearchBudget::expired(&budget) && joined;
}
// Search from both ends and replay each exact meeting through the live route checks.
// Called by RouteRepair::searchGap() and RouteRepair::joinGapBackward().

// Replay an already routed prefix in front of a reverse proof.
// Called by RouteRepair::joinGapBackward() and recursively by fullSearch().
bool fullSearch(std::span<const Wire> prefix, const SearchJump *suffix,
                absl::FunctionRef<bool(const SearchJump *)> join)
{
    if (prefix.empty())
        return join(suffix);
    const auto &wire = prefix.back();
    auto *landing = Device::current().getTile(wire.to.x, wire.to.y);
    auto *from = Device::current().getTile(wire.from.x, wire.from.y);
    if (!landing || !from)
        return false;
    const RouteTileVisit entrance{from == landing || prefix.size() == 1 ? nullptr : from};
    if (!entrance.accepted)
        return false;
    const SearchJump hop{{wire.jump, -1, wire.joint, wire.joint2}, *landing, wire.dst, suffix};
    return fullSearch(prefix.first(prefix.size() - 1), &hop, join);
}
#endif

// Return the first alias for Docking's route fragments and route tests; delegates the lookup to FullSearch::connNames.
// Called by Docking::connName().
const CBConnName *FullSearch::connName(const CBType &type,
                                       CBNodeNameType from_type, int from_value,
                                       CBNodeNameType to_type, int to_value)
{
    const std::vector<CBConnName> *conns =
        connNames(type, from_type, from_value, to_type, to_value);
    if (!conns || conns->empty())
    {
        return nullptr;
    }

    return &conns->front();
}

// Return aliases to Tech's selectConcreteConn, RouteDesign's route validation, and FullSearch::connName.
// Called by Docking::connNames() and FullSearch::connName().
const std::vector<CBConnName> *
FullSearch::connNames(const CBType &type, CBNodeNameType from_type,
                      int from_value, CBNodeNameType to_type, int to_value)
{
    if (from_value < 0 || from_value >= CB_MAX_NODES || to_value < 0 ||
        to_value >= CB_MAX_NODES)
    {
        return nullptr;
    }

    CBConnNameKey key{
        static_cast<uint16_t>(from_type), static_cast<uint16_t>(from_value),
        static_cast<uint16_t>(to_type), static_cast<uint16_t>(to_value)};
    auto it = type.conn_names.find(key);
    return it == type.conn_names.end() ? nullptr : &it->second;
}

// Read the loaded SRC candidates reachable from a typed Crossbar node.
// Called by Docking::srcNodes(), FullSearch::orderedSrcNodes(), RouteRepair::run(), with calls in fanout_gap_replay.cpp.
const std::vector<uint16_t> *FullSearch::srcNodes(const CBType &type,
                                                  CBNodeNameType from_type,
                                                  int from_value)
{
    if (from_type == CB_NODE_LOCAL)
        return localSearchOutputs(type, from_value);

    if (from_value < 0 || from_value >= CB_MAX_NODES)
    {
        return nullptr;
    }

    CBNodeNameKey key{static_cast<uint16_t>(from_type),
                      static_cast<uint16_t>(from_value)};
    auto it = type.outgoing_srcs.find(key);
    return it == type.outgoing_srcs.end() ? nullptr : &it->second;
}

// Enumerate the mask selector's complete order for bounded Docking callers.
// Called by Docking::orderedSrcNodes() and FullSearch::orderedSrcNodes().
// Sparse SRC and jump records contribute distinct offsets to the angle ordering.
const std::vector<uint16_t> &FullSearch::orderedSrcNodes(CBType &type,
                                                         Coord angle)
{
    const uint16_t key = CBType::directionIndex(angle);
    auto known = type.ordered_srcs_by_target.find(key);
    if (known != type.ordered_srcs_by_target.end())
        return known->second;
    type.ensureDerivedMasks();
    NodeMask valid;
    for (const auto &[src, entries] : type.dst_by_src.values)
        if (!entries.empty())
            valid.setBit(src);
    for (const auto &[node, sources] : type.outgoing_srcs)
        for (uint16_t src : sources)
            valid.setBit(src);
    auto &ordered = type.ordered_srcs_by_target[key];
    FastSearchCursor cursor;
    for (int src; (src = fastSearch(type, angle, cursor, valid)) >= 0;)
        ordered.push_back(static_cast<uint16_t>(src));
    return ordered;
}

// Filter the complete numeric order for Docking's typed-node enumeration.
// Called by Docking::orderedSrcNodes().
// Reachability must be combined with the order of the angle-ranked SRC list.
const std::vector<uint16_t> &
FullSearch::orderedSrcNodes(CBType &type, CBNodeNameType from_type,
                            int from_value, Coord angle)
{
    static const std::vector<uint16_t> empty;
    if (from_value < 0 || from_value >= CB_MAX_NODES)
        return empty;
    type.ensureDerivedMasks();
    const uint32_t key = (uint32_t(CBType::directionIndex(angle)) << 15) |
                         (uint32_t(from_type) << 12) | uint32_t(from_value);
    auto known = type.ordered_node_srcs_by_target.find(key);
    if (known != type.ordered_node_srcs_by_target.end())
        return known->second;
    auto &filtered = type.ordered_node_srcs_by_target[key];
    const auto *reachable = srcNodes(type, from_type, from_value);
    if (!reachable)
        return filtered;
    NodeMask allowed;
    for (uint16_t src : *reachable)
        allowed.setBit(src);
    for (uint16_t src : orderedSrcNodes(type, angle))
        if (allowed.testBit(src))
            filtered.push_back(src);
    return filtered;
}

// Sparse rank lookup keeps direction groups compact and access constant-time.
// Called by fastSearch().
const BackwardHopChoices::Range *
BackwardHopChoices::range(uint16_t direction) const
{
    const unsigned page = direction / 16, bit = direction % 16;
    const uint16_t present = directions[page];
    if (!(present & (uint16_t(1) << bit)))
        return nullptr;
    return &ranges[page_offsets[page] +
                   std::popcount(
                       uint16_t(present & ((uint16_t(1) << bit) - 1)))];
}

// Build immutable physical-hop groups once, outside recursive trace calls.
// Called by Docking::prepareBackwardTrace().
// The sorted source records must be grouped into contiguous runs of equal rank.
BackwardHopChoices
FullSearch::backwardHopChoices(std::span<const BackwardResolveSource> sources,
                               Coord target)
{
    BackwardHopChoices result;
    result.sources = sources;
    for (uint32_t at = 0; at < sources.size(); ++at)
        if (sources[at].tile && sources[at].tile->cb_type)
            result.source_indices.push_back(at);
    const auto direction = [&](uint32_t at)
    {
        return CBType::hopDirectionIndex(sources[at].tile->coord - target);
    };

    std::stable_sort(result.source_indices.begin(), result.source_indices.end(),
                     [&](uint32_t left, uint32_t right)
                     {
                         return direction(left) < direction(right);
                     });
    for (uint32_t begin = 0; begin < result.source_indices.size();)
    {
        const uint16_t bucket = direction(result.source_indices[begin]);
        uint32_t end = begin + 1;
        while (end < result.source_indices.size() &&
               direction(result.source_indices[end]) == bucket)
            ++end;
        result.directions[bucket / 16] |= uint16_t(1) << (bucket % 16);
        result.ranges.push_back({begin, end});
        begin = end;
    }

    uint32_t offset = 0;
    for (size_t page = 0; page < result.directions.size(); ++page)
    {
        result.page_offsets[page] = offset;
        offset += std::popcount(result.directions[page]);
    }

    return result;
}

// Invert only direct numeric arcs; backward hops do not enumerate CB paths.
// Called by Docking::prepareBackwardTrace().
// Each typed adjacency row contributes different reverse links to the destination masks.
BackwardCrossbarMasks FullSearch::backwardMasks(const CBType &type)
{
    BackwardCrossbarMasks result;
    for (const auto &[dst, row] : type.dst_src.values)
        row.nodes.for_each_set_bit(
            [&](int src)
            {
                result.source_dsts[src].nodes.setBit(dst);
                return false;
            });
    for (const auto &[local, row] : type.local_src.values)
        row.nodes.for_each_set_bit(
            [&](int src)
            {
                result.source_locals[src].nodes.setBit(local);
                return false;
            });
    for (const auto &[joint, row] : type.joint_src.values)
        row.nodes.for_each_set_bit(
            [&](int src)
            {
                result.source_joints[src].nodes.setBit(joint);
                return false;
            });
    for (const auto &[dst, row] : type.dst_local.values)
        row.nodes.for_each_set_bit(
            [&](int local)
            {
                result.local_dsts[local].nodes.setBit(dst);
                return false;
            });
    for (const auto &[dst, row] : type.dst_joint.values)
        row.nodes.for_each_set_bit(
            [&](int joint)
            {
                result.joint_dsts[joint].nodes.setBit(dst);
                return false;
            });
    return result;
}

// Visit direct CB arcs in typed numeric order until a candidate is accepted.
// Called by DriverDockingSearch::next() and RouteRepair::RepairSuccessorSearch::visitSuccessors().
bool FullSearch::visitSuccessors(
    const fpga::CBType &cb, fpga::CBNodeNameType kind, int id,
    absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit)
{
    if (id < 0 || id >= CB_MAX_NODES)
        return false;
    auto mask = [&](const NodeMask &bits, fpga::CBNodeNameType type)
    {
        return forEachSearchNode(cb, type, bits, [&](int node) { return visit(type, node); });
    };

    switch (kind)
    {
    case CB_NODE_LOCAL:
        return mask(cb.local_src[id].nodes, CB_NODE_SRC) ||
               mask(cb.local_joint[id].nodes, CB_NODE_JOINT) ||
               mask(cb.local_local[id].nodes, CB_NODE_LOCAL);
    case CB_NODE_DST:
        return mask(cb.dst_src[id].nodes, CB_NODE_SRC) ||
               mask(cb.dst_joint[id].nodes, CB_NODE_JOINT) ||
               mask(cb.dst_local[id].nodes, CB_NODE_LOCAL);
    case CB_NODE_JOINT:
        return mask(cb.joint_src[id].nodes, CB_NODE_SRC) ||
               mask(cb.joint_joint[id].nodes, CB_NODE_JOINT) ||
               mask(cb.joint_local[id].nodes, CB_NODE_LOCAL);
    case CB_NODE_SRC:
        return mask(cb.src_joint[id].nodes, CB_NODE_JOINT);
    case CB_NODE_JUMP:
        break;
    }

    return false;
}

// Check the output LOCAL can reach a resolved SRC through the Crossbar topology.
// Called by RouteDesign::routePlacedConnection(), anyRoutableOutputCandidate() and supportsOutputLocalNodes().
bool isRoutableOutputLocal(const fpga::Tile &tile, int local)
{
    using namespace fpga;
    if (!tile.cb_type || local < 0 || local >= CB_MAX_NODES)
        return false;
    const auto &crossbar = *tile.cb_type;
    if (localSearchOutputs(crossbar, local))
        return true;

    std::array<NodeMask, CB_NODE_DST + 1> visited;
    const auto reaches_source = [&](const auto &next, CBNodeNameType type, int node) -> bool
    {
        auto &seen = visited[type];
        if (seen.testBit(node))
            return false;
        seen.setBit(node);
        if (type == CB_NODE_SRC && !crossbar.dst_by_src.get(node).empty())
            return true;
        return FullSearch::visitSuccessors(crossbar, type, node,
            [&](CBNodeNameType kind, int successor) { return next(next, kind, successor); });
    };
    return reaches_source(reaches_source, CB_NODE_LOCAL, local);
}

// Visit every directed predecessor inside the Crossbar, stopping on acceptance.
// Called by typed Grounding, reverse Docking, Moving reachability and input support checks.
// Reverse lookup must inspect the source rows containing this destination bit.
bool FullSearch::predecessors(
    const CBType &cb, CBNodeNameType kind, int id,
    const std::function<bool(CBNodeNameType, int)> &visit,
    const NodeMask &excluded_joints)
{
    auto from = [&](const CBType::StateTable &table, CBNodeNameType type)
    {
        for (const auto &[node, row] : table.values)
            if ((type != CB_NODE_JOINT || !excluded_joints.testBit(node)) &&
                row.nodes.testBit(id) && visit(type, node))
                return true;
        return false;
    };

    switch (kind)
    {
    case CB_NODE_SRC:
        return from(cb.dst_src, CB_NODE_DST) ||
               from(cb.local_src, CB_NODE_LOCAL) ||
               from(cb.joint_src, CB_NODE_JOINT);
    case CB_NODE_LOCAL:
        return from(cb.dst_local, CB_NODE_DST) ||
               from(cb.joint_local,
                    CB_NODE_JOINT) ||
               from(cb.local_local, CB_NODE_LOCAL);
    case CB_NODE_JOINT:
        return from(cb.dst_joint, CB_NODE_DST) ||
               from(cb.joint_joint,
                    CB_NODE_JOINT) ||
               from(cb.local_joint, CB_NODE_LOCAL) ||
               from(cb.src_joint, CB_NODE_SRC);
    case CB_NODE_DST:
    case CB_NODE_JUMP:
        return false;
    }

    return false;
}

} // namespace pnr
