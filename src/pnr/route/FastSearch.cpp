#include "FastSearch.h"
#include "JumpEncoding.h"
#include "Tile.h"
#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
#include "TraceRouteCommon.h"
#include "FastSearchTree.h"
#include <deque>
#endif

#include <algorithm>
#include <bit>
#include <numeric>

namespace pnr
{
using namespace fpga;

namespace
{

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
};

// Seed a hop's compact mask, or remove candidates that became unavailable.
// Called by the forward and backward fastSearch() selectors.
// Each remaining candidate can have become occupied since the previous call.
template <typename Cursor, typename AvailableWord>
void keepAvailable(const fpga::CBType &type, fpga::CBNodeNameType role,
                   Cursor &cursor, AvailableWord available)
{
    if (!cursor.initialized)
    {
        NodeMask source;
        for (int word = 0; word < NodeMask::words_count; ++word)
            source.words[word] = available(word);
        cursor.remaining.assign(type, role, source);
        cursor.initialized = true;
        return;
    }

    int cached_word = -1;
    __uint128_t allowed = 0;
    cursor.remaining.forEach([&](int node, int)
    {
        const int word = node / 128;
        if (word != cached_word)
        {
            cached_word = word;
            allowed = available(word);
        }
        if (!(allowed & (__uint128_t{1} << (node % 128))))
            cursor.remaining.clear(node);
        return false;
    });
}

// Consume a single candidate after its rank has been selected.
// Called by nextDestination() and nextSource().
template <typename Cursor>
int consume(Cursor &cursor, int node)
{
    cursor.remaining.clear(node);
    return node;
}

// Find the first remaining node, optionally intersecting a direction mask.
// Called by nextDestination().
template <typename Cursor>
int firstRemaining(const Cursor &cursor, const NodeMask *direction = nullptr)
{
    int first = -1;
    cursor.remaining.forEach([&](int node, int)
    {
        if (direction && !direction->testBit(node))
            return false;
        first = node;
        return true;
    });
    return first;
}

// Read SRC priority ranks indexed by the encoded offset bits of a node ID.
// Called by nextSource().
// Building the inverse requires one write per offset at its distinct rank.
const std::array<uint8_t, 256> &encodedOffsetRanks(fpga::Coord angle)
{
    static const auto tables = []
    {
        std::array<std::array<uint8_t, 256>, 225> result{};
        for (int x = -7; x <= 7; ++x)
            for (int y = -7; y <= 7; ++y)
            {
                const fpga::Coord target{x, y};
                const auto &order = fpga::CBType::angleOrder(target);
                auto &ranks = result[fpga::CBType::directionIndex(target)];
                ranks.fill(static_cast<uint8_t>(order.size()));
                for (size_t rank = 0; rank < order.size(); ++rank)
                    ranks[order[rank].first_src >> 4] = static_cast<uint8_t>(rank);
            }

        return result;
    }();

    return tables[fpga::CBType::directionIndex(angle)];
}

// Pick the SRC with the best encoded offset, breaking ties by lane and ID.
// Called by selectSource().
// Each live offset has an independent rank, so compare its lowest live lane once.
int nextSource(const fpga::CBType &type, fpga::Coord angle, FastSearchCursor &cursor)
{
    if (cursor.remaining.empty())
        return -1;

    constexpr int lane_bits = 4;
    const auto &ranks = encodedOffsetRanks(angle);
    int best_src = -1;
    int best_rank = 256;
    int previous_offset = -1;
    cursor.remaining.forEach([&](int src, int bit)
    {
        int offset;
        if (bit >= 0)
        {
            const auto &jump = type.node_to_deltanum[bit];
            offset = fpga::jumpIndexForDelta(jump.delta_x, jump.delta_y, 0) >> lane_bits;
        }
        else
        {
            offset = src >> lane_bits;
        }
        if (offset == previous_offset)
            return false;
        previous_offset = offset;
        const int rank = ranks[offset];
        if (rank >= best_rank)
            return false;
        best_src = src;
        best_rank = rank;
        return rank == 0;
    });

    return consume(cursor, best_src);
}

int selectSource(const CBType &type, Coord angle, FastSearchCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(type, CB_NODE_SRC, cursor, [&](int word) { return allowed.words[word]; });
    return nextSource(type, angle, cursor);
}
// Consume one live SRC inside the blocking search.
// Called by fastForwardSearch() and the Takeoff and transit overloads of fastSearch().

} // namespace

[[gnu::noinline]] static bool visitWideSources(Coord angle, const NodeMask &allowed,
    absl::FunctionRef<bool(int)> visit, absl::FunctionRef<bool()> stopped)
{
    // Wide Crossbars can have hundreds of SRCs. Walk each offset once
    // and select the next live lane directly from its sixteen bits.
    NodeMask remaining = allowed;
    const auto &order = CBType::angleOrder(angle);
    size_t rank = 0;
    while (!stopped())
    {
        remaining &= allowed;
        if (remaining == NodeMask{})
            break;
        int src = -1;
        while (rank < order.size())
        {
            const int base = order[rank].first_src;
            const auto lanes = static_cast<uint16_t>(remaining.words[base / 128] >> (base % 128));
            if (lanes)
            {
                src = base + std::countr_zero(lanes);
                break;
            }
            ++rank;
        }
        if (src < 0)
            src = remaining.firstSetBit();
        remaining.clearBit(src);
        if (visit(src))
            return true;
    }
    return false;
}
// Scan wide Crossbars by direction without reserving wide masks on the ordinary recursive path.
// Called by fastForwardSearch() for a wide Crossbar with eligible JUMPs.
// Each live lane needs its own callback, which can change the remaining leases.

bool fastForwardSearch(const CBType &type, Coord angle, const NodeMask &allowed,
                       absl::FunctionRef<bool(int)> visit, absl::FunctionRef<bool()> stopped)
{
    if (type.size)
        return visitWideSources(angle, allowed, visit, stopped);
    FastSearchCursor cursor;
    while (!stopped())
    {
        const int src = selectSource(type, angle, cursor, allowed);
        if (src < 0)
            break;
        if (visit(src))
            return true;
    }
    return false;
}
// Run direct exits in order until one continuation accepts or search stops.
// Called by forward trace, orderedSrcNodes() and angle_priority.
// Each callback can change the remaining live exits and stop the search.

bool fastSearch(Tile &tile, CBNodeNameType kind, int node, Coord angle,
                const NodeMask &excluded_srcs, int required_src,
                absl::FunctionRef<bool()> stopped,
                absl::FunctionRef<TakeoffDecision(int, LocalPath)> visit,
                const NodeMask &reserved_joints)
{
    FastSearchCursor exits;
    return localSearch(tile, kind, node, excluded_srcs, [&](const NodeMask &remaining)
    {
        if (stopped())
            return -1;
        if (required_src >= 0)
            return remaining.testBit(required_src) ? required_src : -1;
        return selectSource(*tile.cb_type, angle, exits, remaining);
    }, visit, reserved_joints);
}
// Rank available departures while localSearch owns the paths and rejection masks.
// Called by routeOutTry() and the physical JUMP overload of fastSearch().

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
bool fastForwardSearch(const Device &device, const Tile &tile, int src,
                       absl::FunctionRef<bool(const TileJumpTarget &)> visit,
                       absl::FunctionRef<bool()> stopped)
{
    Device::JumpTargetCursor cursor;
    TileJumpTarget target;
    while (!stopped() && device.nextJumpTarget(tile, src, cursor, target))
        if (visit(target))
            return true;
    return false;
}
// Run each physical JUMP continuation with the departure still leased.
// Called by forward trace, ForwardJoinSearch, Moving, preemption and Takeoff search.
// Multiple targets of a single SRC have different occupancy and route continuations.

void fastForwardSearch(const Device &device, const Tile &tile,
                       absl::FunctionRef<void(const Tile *)> visit)
{
    if (const auto neighbors = device.routingTileNeighbors(tile))
    {
        for (const auto *arrival : neighbors->jumps)
            visit(arrival);
        for (const auto *arrival : neighbors->locals)
            visit(arrival);
        return;
    }
    if (!tile.cb_type)
        return;
    for (const auto &[src, links] : tile.cb_type->dst_by_src.values)
        fastForwardSearch(device, tile, src, [&](const TileJumpTarget &arrival)
        {
            visit(arrival.tile);
            return false;
        }, [] { return false; });
    for (const auto &[local, links] : tile.cb_type->local_by_local.values)
        device.visitLocalTargets(tile, local, [&](const TileLocalTarget &arrival)
        {
            visit(arrival.tile);
            return false;
        });
}
// Visit exact Tile neighbors through indexed or explicitly resolved physical links.
// Called by TraceRouteBackward::run() to bound the minimum number of Tile transitions.
// Different mappings reach distinct Tiles, which a Crossbar node mask cannot identify.

bool fastForwardSearch(const Device &device, const TreeSearchNode &node,
                       absl::FunctionRef<bool(const TreeSearchNode &)> visit)
{
    if (!node.tile || !node.tile->cb_type || node.value < 0)
        return false;
    if (localSearch(*node.tile->cb_type, LocalSearchDirection::output, {node.type, node.value},
            [&](CBNodeNameType kind, int id) { return visit({node.tile, kind, id}); }, true))
        return true;
    if (node.type == CB_NODE_LOCAL)
        return device.visitLocalTargets(*node.tile, node.value, [&](const TileLocalTarget &target)
        {
            return visit({target.tile, target.node_type, target.node});
        });
    if (node.type != CB_NODE_SRC)
        return false;
    return fastForwardSearch(device, *node.tile, node.value, [&](const TileJumpTarget &target)
    {
        return target.tile && target.dst_node >= 0 && visit({target.tile, CB_NODE_DST, target.dst_node});
    }, [] { return false; });
}
// Offer each outgoing clock arc immediately, preserving the local-first tree order.
// Called by the multi-root fastForwardSearch(), extendTree() and routeTaskTree().

bool fastForwardSearch(const Device &device, std::span<const TreeSearchNode> roots,
                       absl::FunctionRef<SearchStep(const TreeSearchNode &)> reached,
                       absl::FunctionRef<bool(const TreeSearchNode &, const TreeSearchNode &)> admit)
{
    std::deque<TreeSearchNode> frontier(roots.begin(), roots.end());
    while (!frontier.empty())
    {
        const auto current = frontier.front();
        frontier.pop_front();
        const auto step = reached(current);
        if (step == SearchStep::done)
            return true;
        if (step == SearchStep::stop)
            continue;
        fastForwardSearch(device, current, [&](const TreeSearchNode &next)
        {
            if (admit(current, next))
                frontier.push_back(next);
            return false;
        });
    }
    return false;
}
// Search all clock roots in one call with the caller's parent and lease checks.
// Called by extendTree() and routeTaskTreeBatch().
// The nearest target can be reached from any root, so all nodes at each distance precede the next layer.

bool fastForwardSearch(const LocalSearchNode &from, Coord angle,
                       absl::FunctionRef<bool(CBNodeNameType, int)> follow,
                       absl::FunctionRef<bool()> stopped)
{
    FastSearchCursor cursor;
    return localSearch(from, [&](const NodeMask &sources)
    {
        return selectSource(*from.tile->cb_type, angle, cursor, sources);
    }, follow, stopped);
}
// Keep the departure order private while localSearch follows the typed Crossbar arcs.
// Called by ForwardJoinSearch::next().

bool fastForwardSearch(const LocalSearchNode &from, Coord angle,
                       const NodeMask &busy, const NodeMask &excluded,
                       bool exact_first, bool direct_only, LocalSearchDepth depth,
                       absl::FunctionRef<DepartureResult(int, const CrossbarPath *, bool, bool)> depart,
                       std::optional<absl::FunctionRef<bool(int)>> terminal,
                       absl::FunctionRef<bool()> stopped)
{
    auto &tile = *from.tile;
    const auto &type = *tile.cb_type;
    const auto masks = forwardSearchMasks(type, from.type, from.node);
    const auto direct = [&](bool exact)
    {
        const auto sources = masks.sources & ~busy & ~excluded;
        auto untried = sources;
        return fastForwardSearch(type, angle, sources, [&](int src)
        {
            untried.clearBit(src);
            return depart(src, nullptr, exact, untried != NodeMask{}) == DepartureResult::accepted;
        }, stopped);
    };
    // Offer other physical targets of the exact SRC during the ordinary pass.
    // Called by fastForwardSearch() for exact and general departures.
    if (from.type == CB_NODE_SRC)
    {
        if (!stopped() && depart(from.node, nullptr, false, false) == DepartureResult::accepted)
            return true;
    }
    else if ((exact_first && direct(true)) || direct(false))
        return true;
    if (direct_only || stopped())
        return false;
    bool terminal_accepted = false;
    if (terminal && visitSearchNodes(type, CB_NODE_LOCAL,
            masks.locals & ~(tile.cb.local_busy.nodes | tile.pin_state.leased_nodes),
            [&](int local)
            {
                if (stopped())
                    return true;
                terminal_accepted = (from.type != CB_NODE_LOCAL || from.node != local) && (*terminal)(local);
                return terminal_accepted;
            }))
        return terminal_accepted;
    if (type.dst_by_src.values.empty())
        return false;
    return fastSearch(type, angle, from.type, from.node, blockedTransitLocals(tile),
        tile.cb.joint_busy.nodes | packedInputJointReservations(tile), busy | excluded,
        [&](int src, const CrossbarPath *path)
        {
            const auto result = depart(src, path, false, false);
            if (result != DepartureResult::change_path)
                return result == DepartureResult::accepted;
            for (auto *step = path; step && !stopped(); step = step->previous)
            {
                auto locals = blockedTransitLocals(tile);
                auto joints = tile.cb.joint_busy.nodes | packedInputJointReservations(tile);
                (step->bridge.type == CB_NODE_LOCAL ? locals : joints).setBit(step->bridge.node);
                if (localSearch(type, nullptr, from.type, from.node, locals, joints,
                        [&](const NodeMask &exits, bool) { return exits.testBit(src) ? src : -1; },
                        [&](int exit, const CrossbarPath *alternative)
                        {
                            return depart(exit, alternative, false, false) == DepartureResult::accepted;
                        }, stopped, CrossbarTransit::bridged, std::nullopt, depth))
                    return true;
            }
            return false;
        }, stopped, CrossbarTransit::bridged, depth);
        // Exclude one conflicting relay only when a Landing depended on that path.
        // Called by localSearch() through the bridged departure search.
        // Each relay exclusion can expose a different internal path to the same SRC.
}
// Run one forward transit in the original heading with the same STEP and callbacks.
// Called by TraceRouteForward::fastSearch().

bool fastSearch(Tile &tile, CBNodeNameType kind, int node, Coord aim,
                absl::FunctionRef<bool()> stopped,
                absl::FunctionRef<TakeoffDecision(const Wire &, Tile &)> visit,
                const NodeMask &reserved_joints, int overshoot_tiles)
{
    const Coord angle = aim.x >= 0 && aim.y >= 0 ? aim - tile.coord : Coord{0, 0};
    return fastSearch(tile, kind, node, angle, {}, -1, stopped, [&](int src, LocalPath path)
    {
        auto decision = TakeoffDecision::skip;
        fastForwardSearch(Device::current(), tile, src, [&](const TileJumpTarget &target)
        {
            if (!target.tile || !target.tile->cb_type || target.dst_node < 0 ||
                jumpOvershootsTarget(tile.coord, target.tile->coord, aim, overshoot_tiles) ||
                (kind == fpga::CB_NODE_DST && target.tile == &tile && target.dst_node == node))
                return false;
            Wire takeoff;
            takeoff.from = tile.coord;
            takeoff.to = target.tile->coord;
            takeoff.local = node;
            takeoff.jump = src;
            takeoff.route_jump = target.jump_node;
            takeoff.dst = target.dst_node;
            takeoff.joint = path.joint;
            takeoff.joint2 = path.joint2;
            takeoff.pos = kind == fpga::CB_NODE_DST ? route_detail::ROUTE_POS_FORK : route_detail::ROUTE_POS_SOURCE;
            takeoff.owns_dst = kind != fpga::CB_NODE_DST;
            if (const auto *name = tile.cb_type->nodeName(kind, node))
                takeoff.from_wire_name = *name;
            takeoff.src_wire_name = srcWireName(tile, kind, node, src, path.joint,
                                                std::string(takeoff.from_wire_name));
            takeoff.dst_wire_name = target.dst_wire;
            decision = visit(takeoff, *target.tile);
            return decision != TakeoffDecision::skip;
        }, stopped);
        // Materialize the exact Takeoff selected by localSearch().
        // Called by fastForwardSearch() while its departure remains active.
        return decision;
    }, reserved_joints);
}
// Resolve each Takeoff in angle order until the caller accepts a route or cancels.
// Called by sinkMoving(), traceMovingConnectionImpl(), routeFanoutConnection() and ForwardJoinSearch::blockedStart(), with calls in case42().
// One SRC can have several Tile targets with different reachability and occupancy.
#endif

// Read one backward rank from the direction order selected for this scan.
// Called by orderBackwardIncoming() and nextDestination().
static uint16_t backwardDirection(const std::array<fpga::CBType::AngleBucket, 224> &order,
                                  bool zero_angle, uint16_t rank)
{
    constexpr uint16_t zero_direction = 7 * 15 + 7;
    if (zero_angle)
    {
        if (rank == 0)
            return zero_direction;
        --rank;
    }

    if (rank >= order.size())
        return zero_direction;
    const auto bucket = order[rank];
    return static_cast<uint16_t>((bucket.dx + 7) * 15 + bucket.dy + 7);
}

static int nextDestination(const DirectionMasks *directions, fpga::Coord angle,
                           BackwardDstCursor &cursor)
{
    if (cursor.remaining.empty())
        return -1;

    if (cursor.bucket)
    {
        const int dst = firstRemaining(cursor, cursor.bucket);
        if (dst >= 0)
            return consume(cursor, dst);
        cursor.bucket = nullptr;
    }

    if (directions && cursor.angle_rank < 225)
    {
        int only = -1;
        const bool has_another = cursor.remaining.forEach([&](int dst, int)
        {
            if (only >= 0)
                return true;
            only = dst;
            return false;
        });
        // Stop after two live DSTs. A single candidate needs no angle comparison.
        // Called by the remaining mask scan before reading direction buckets.
        if (!has_another)
            return consume(cursor, only);

        const auto &order = fpga::CBType::angleOrder(angle);
        const bool zero_angle = angle.x == 0 && angle.y == 0;
        const auto &entries = directions->values.read();
        while (cursor.angle_rank < 225)
        {
            const auto direction = backwardDirection(order, zero_angle, cursor.angle_rank++);
            const auto entry = entries.find(direction);
            if (entry == entries.end())
                continue;
            const int dst = firstRemaining(cursor, &entry->second.nodes);
            if (dst >= 0)
            {
                cursor.bucket = &entry->second.nodes;
                return consume(cursor, dst);
            }

        }

    }

    return consume(cursor, firstRemaining(cursor));
}
// Select the next eligible DST by angle, using the numeric fallback for unranked nodes.
// Called by both backward fastSearch() overloads.
// Directions have distinct angle ranks and each can contain different remaining DSTs.

static int selectDestination(const CBType &type, const DirectionMasks *directions, Coord angle,
                             BackwardDstCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(type, CB_NODE_DST, cursor, [&](int word) { return allowed.words[word]; });
    return nextDestination(directions, angle, cursor);
}
// Consume one eligible predecessor inside the blocking search.
// Called by fastBackwardSearch() and visitBackwardTransit().

[[gnu::noinline]] static bool visitWideDestinations(const DirectionMasks *directions, Coord angle,
    const NodeMask &allowed, absl::FunctionRef<bool(int)> visit,
    absl::FunctionRef<bool()> stopped)
{
    // Intersect whole direction masks on wide Crossbars. A DST can
    // appear in several directions, so remove it before the callback.
    NodeMask remaining = allowed;
    const auto &order = CBType::angleOrder(angle);
    uint16_t rank = 0;
    while (!stopped())
    {
        remaining &= allowed;
        if (remaining == NodeMask{})
            break;
        int dst = -1;
        while (directions && rank <= order.size())
        {
            const auto key = backwardDirection(order, angle == Coord{0, 0}, rank);
            const auto &entries = directions->values.read();
            const auto it = entries.find(key);
            if (it != entries.end())
            {
                dst = (remaining & it->second.nodes).firstSetBit();
                if (dst >= 0)
                    break;
            }
            ++rank;
        }
        if (dst < 0)
            dst = remaining.firstSetBit();
        remaining.clearBit(dst);
        if (visit(dst))
            return true;
    }
    return false;
}
// Scan wide Crossbars by direction without reserving wide masks on the ordinary recursive path.
// Called by fastBackwardSearch() for a wide Crossbar with eligible JUMPs.
// Each live lane needs its own callback, which can change the remaining leases.

bool fastBackwardSearch(const CBType &type, const DirectionMasks *directions, Coord angle,
                        const NodeMask &allowed, absl::FunctionRef<bool(int)> visit,
                        absl::FunctionRef<bool()> stopped)
{
    if (type.size)
        return visitWideDestinations(directions, angle, allowed, visit, stopped);
    BackwardDstCursor cursor;
    while (!stopped())
    {
        const int dst = selectDestination(type, directions, angle, cursor, allowed);
        if (dst < 0)
            break;
        if (visit(dst))
            return true;
    }
    return false;
}
// Offer each eligible reverse DST while its caller's path remains live.
// Called by reverseFastSearchToAnchor() and RouteEndpoints::visitBackwardTerminals().
// Each predecessor can accept, reject or cancel the recursive continuation independently.

// Return the row's angle rank and physical distance within that direction.
// Called by orderBackwardIncoming().
static std::pair<int, int64_t> incomingRank(
    fpga::Coord offset, const std::array<uint8_t, 256> &ranks)
{
    const int direction = fpga::CBType::hopDirectionIndex(offset);
    const int encoded = fpga::jumpIndexForDelta(direction / 15 - 7, direction % 15 - 7, 0);
    const int rank = offset == fpga::Coord{0, 0} ? -1 : ranks[encoded >> 4];
    return {rank, int64_t(offset.x) * offset.x + int64_t(offset.y) * offset.y};
}

static void orderBackwardIncoming(const BackwardIncoming &incoming, Coord angle, std::span<size_t> order)
{
    if (order.size() < 2)
        return;
    std::iota(order.begin(), order.end(), size_t{0});
    const auto &ranks = encodedOffsetRanks(angle);
    const auto key = [&](size_t at)
    {
        if (!incoming.jumps.empty())
            return incomingRank(incoming.jumps[at].delta, ranks);
        const auto *tile = incoming.indexed_sources[at].tile;
        return incomingRank(tile ? tile->coord - incoming.arrival : fpga::Coord{0, 0}, ranks);
    };
    std::ranges::sort(order, [&](size_t left, size_t right)
    {
        return std::pair{key(left), left} < std::pair{key(right), right};
    });
}

// Rank the physical incoming offsets once for both transit passes.
// Called by fastBackwardSearch().

bool fastBackwardSearch(const BackwardIncoming &incoming, Coord angle,
                        absl::FunctionRef<bool(const BackwardResolveSource &, CrossbarTransit)> visit,
                        absl::FunctionRef<bool()> stopped, CrossbarTransit transit)
{
    const size_t count = incoming.jumps.empty() ? incoming.indexed_sources.size() : incoming.jumps.size();
    if (!count || stopped())
        return false;
    std::array<size_t, 4> small{};
    std::vector<size_t> large;
    if (count > small.size())
        large.resize(count);
    const auto order = large.empty() ? std::span(small).first(count) : std::span(large);
    orderBackwardIncoming(incoming, angle, order);
    const auto search = [&](CrossbarTransit pass)
    {
        for (const size_t row : order)
        {
            if (stopped())
                return false;
            BackwardResolveSource source;
            if (incoming.jumps.empty())
                source = incoming.indexed_sources[row];
            else
            {
                const auto &jump = incoming.jumps[row];
                source = {incoming.tile_at(incoming.device, incoming.arrival + jump.delta), jump.node, jump.node};
            }
            if (source.tile && source.tile->cb_type && visit(source, pass))
                return true;
        }
        return false;
    };
    // Keep the resolved source on the stack until the entire continuation returns.
    // Called by fastBackwardSearch() for direct and bridged transit.
    // Distinct physical JUMPs can share one direction and have independent continuations.
    return (transit != CrossbarTransit::bridged && search(CrossbarTransit::direct)) ||
           (transit != CrossbarTransit::direct && search(CrossbarTransit::bridged));
}
// Traverse incoming JUMPs in angle order and propagate acceptance through both passes.
// Called by backward trace, blocked Takeoff, reverse Landing and angle_priority.

// Visit angle-ranked departures and only build internal chains for eligible bridged exits.
// Called by fastSearch() and fastForwardSearch().
bool fastSearch(const CBType &type, Coord angle, CBNodeNameType arrival_type, int arrival,
                const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                const NodeMask &blocked_sources,
                absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit, LocalSearchDepth depth)
{
    std::array<FastSearchCursor, 2> order;
    return localSearch(type, nullptr, arrival_type, arrival, blocked_locals, blocked_joints,
        [&](const NodeMask &endpoints, bool bridged)
        {
            return selectSource(type, angle, order[bridged], endpoints & ~blocked_sources);
        }, visit, stopped, transit, allow_bridged_exit, depth);
}
// Offer each forward SRC once in angle order after filtering blocked exits.
// Called by fastForwardSearch(), fastSearch() below and the transit regressions.

// Visit angle-ranked departures through free internal nodes.
// Called by TraceRouteForward::fastSearch() and angle_priority.cpp.
bool fastSearch(const CBType &type, Coord angle, CBNodeNameType arrival_type, int arrival,
                const NodeMask &blocked_locals, const NodeMask &blocked_joints, const NodeMask &blocked_sources,
                absl::FunctionRef<bool(int, const CrossbarPath *)> visit, absl::FunctionRef<bool()> stopped,
                CrossbarTransit transit, LocalSearchDepth depth)
{
    return fastSearch(type, angle, arrival_type, arrival, blocked_locals, blocked_joints, blocked_sources,
                      visit, stopped, transit, std::nullopt, depth);
}
// Delegate forward departure selection without an additional eligibility filter.
// Called by TraceRouteForward::fastSearch() and the angle priority tests.

// Visit exact routes to reverse DSTs ordered by their incoming directions.
// Called by fastBackwardSearch(), angle_priority.cpp and the reverse transit tests 1.2 and 1.4.
bool visitBackwardTransit(const CBType &type, const BackwardCrossbarMasks &masks,
                          const DirectionMasks *directions, Coord angle, int src,
                          const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                          absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                          absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                          LocalSearchDepth depth)
{
    std::array<BackwardDstCursor, 2> order;
    return localSearch(type, &masks, CB_NODE_SRC, src, blocked_locals, blocked_joints,
        [&](const NodeMask &endpoints, bool bridged)
        {
            return selectDestination(type, directions, angle, order[bridged], endpoints);
        }, visit, stopped, transit, std::nullopt, depth);
}
// Offer each incoming DST once in angle order.
// Called by fastBackwardSearch(), angle_priority.cpp and the reverse transit tests 1.2 and 1.4.

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
bool fastBackwardSearch(const LocalSearchNode &from, const BackwardCrossbarMasks &masks,
                        const DirectionMasks *directions, Coord angle, int preferred,
                        const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                        absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                        absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                        LocalSearchDepth depth, const BackwardResolveIndex &index, RouteSearchBudget *budget)
{
    auto &tile = *from.tile;
    if (preferred >= 0 && !stopped() && visit(preferred, nullptr))
        return true;
    if (visitBackwardTransit(*tile.cb_type, masks, directions, angle, from.node,
            blocked_locals, blocked_joints, [&](int dst, const CrossbarPath *path)
            {
                return dst != preferred && visit(dst, path);
            }, stopped, transit, depth))
        return true;
    if (transit == CrossbarTransit::bridged && !stopped())
    {
        const auto unchecked = masks.source_joints.get(from.node).nodes & ~blocked_joints;
        visitSearchNodes(*tile.cb_type, CB_NODE_JOINT, unchecked, [&](int joint)
        {
            if (stopped())
                return true;
            if (masks.joint_dsts.get(joint).nodes == NodeMask{})
                markJointDstDeadend(tile, joint, &index, budget);
            return false;
        });
    }
    return false;
}
// Run each reverse continuation inside the active SRC scan, including the retained preference.
// Called by TraceRouteBackward::fastSearch() for direct and bridged transit.
#endif

// Estimate the hop increment from the current Tile to the target.
// Called by both trace roots and iterativeFastSearch().
size_t fastSearchStep(fpga::Coord from, fpga::Coord destination)
{
    const size_t distance = std::max(std::abs(from.x - destination.x),
                                     std::abs(from.y - destination.y));
    return std::max<size_t>(1, distance + (distance + 1) / 2);
}

// Reject a JUMP past the configured allowance from the start or target on either axis.
// Called by forward and backward traces, endpoint joins and preemption replacement search.
bool jumpOvershootsTarget(fpga::Coord from, fpga::Coord to, fpga::Coord destination,
                         int overshoot_tiles)
{
    if (destination.x < 0 || destination.y < 0)
        return false;
    const auto goes_too_far = [&](int start, int end, int aim)
    {
        return end < std::min(start, aim) - overshoot_tiles ||
               end > std::max(start, aim) + overshoot_tiles;
    };
    return goes_too_far(from.x, to.x, destination.x) ||
           goes_too_far(from.y, to.y, destination.y);
}

// Keep resolved JUMPs within the root and hop bounds, plus the held endpoints when joining.
// Called by TraceRouteForward::fastSearch(), TraceRouteBackward::fastSearch() and mayFeedTakeoffAnchor().
bool RouteOvershoot::rejects(fpga::Coord root, fpga::Coord from, fpga::Coord to,
                             fpga::Coord target) const
{
    const auto outside = [&](int limit)
    {
        return jumpOvershootsTarget(root, to, target, limit) ||
               jumpOvershootsTarget(from, to, target, limit) ||
               (held_sink && jumpOvershootsTarget(root, to, *held_sink, limit));
    };
    // Apply the same bounds when deciding whether a wider retry can help.
    // Called for the active allowance and the optional wider retry.
    if (!outside(tiles))
        return false;
    if (wider_anchor_seen && !*wider_anchor_seen && !outside(held_route_overshoot_tiles))
        *wider_anchor_seen = true;
    return true;
}

// Continue from the first STEP pass that covers the requested depth under the same root timer.
// Called by TraceRouteForward::run(), TraceRouteBackward::IngressVisitor and the endpoint and replacement searches.
// Each pass reports whether any live branch reached its depth boundary before the next pass can run.
bool iterativeFastSearch(fpga::Coord from, fpga::Coord destination, size_t max_depth,
                         absl::FunctionRef<bool(size_t, bool &)> attempt,
                         absl::FunctionRef<bool()> stopped, size_t initial_depth)
{
    const size_t step = fastSearchStep(from, destination);
    const size_t start_depth = std::min(initial_depth, max_depth);
    const size_t first_pass = start_depth ? std::min((start_depth - 1) / step + 1, size_t{10}) : 1;
    for (size_t pass = first_pass; pass <= 10 && !stopped(); ++pass)
    {
        const size_t limit = std::min(pass * step, max_depth);
        bool cutoff = false;
        if (attempt(limit, cutoff))
            return true;
        if (!cutoff || limit == max_depth)
            break;
    }
    return false;
}

// Check whether both coordinate offsets fit the square search radius.
// Called by ForwardJoinSearch::land(),
// TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryForwardJoin(),
// buildBackwardResolveIndex(), reverseFastSearchToAnchor(), fastSearchToTakeoffAnchor(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), routeBackwardToTakeoff(), traceFixedConnection() and withinEndpointSearchStart().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius)
{
    return std::abs(candidate.x - target.x) <= radius &&
           std::abs(candidate.y - target.y) <= radius;
}

// Enumerate the mask selector's complete order for bounded RouteEndpoints callers.
// Called by RouteEndpoints::orderedSrcNodes() and CrossbarTraversal::orderedSrcNodes().
// Sparse SRC and jump records contribute distinct offsets to the angle ordering.
const std::vector<uint16_t> &CrossbarTraversal::orderedSrcNodes(CBType &type,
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
    fastForwardSearch(type, angle, valid, [&](int src)
    {
        ordered.push_back(static_cast<uint16_t>(src));
        return false;
    }, [] { return false; });
    return ordered;
}

} // namespace pnr
