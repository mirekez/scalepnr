#include "FastSearch.h"
#include "JumpEncoding.h"
#include "Tile.h"
#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
#include "TraceRouteCommon.h"
#endif

#include <algorithm>
#include <numeric>

namespace pnr
{
using namespace fpga;

namespace
{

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
// Called by fastSearch().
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

} // namespace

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
        return fastSearch(*tile.cb_type, angle, exits, remaining);
    }, visit, reserved_joints);
}
// Rank available departures while localSearch owns the paths and rejection masks.
// Called by routeOutTry() and the physical JUMP overload of fastSearch().

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
bool fastSearch(Tile &tile, CBNodeNameType kind, int node, Coord aim,
                absl::FunctionRef<bool()> stopped,
                absl::FunctionRef<TakeoffDecision(const Wire &, Tile &)> visit,
                const NodeMask &reserved_joints, int overshoot_tiles)
{
    const Coord angle = aim.x >= 0 && aim.y >= 0 ? aim - tile.coord : Coord{0, 0};
    return fastSearch(tile, kind, node, angle, {}, -1, stopped, [&](int src, LocalPath path)
    {
        fpga::Device::JumpTargetCursor anchors;
        fpga::TileJumpTarget target;
        while (!stopped() && fpga::Device::current().nextJumpTarget(tile, src, anchors, target))
        {
            if (!target.tile || !target.tile->cb_type || target.dst_node < 0 ||
                jumpOvershootsTarget(tile.coord, target.tile->coord, aim, overshoot_tiles) ||
                (kind == fpga::CB_NODE_DST && target.tile == &tile && target.dst_node == node))
                continue;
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
            const auto decision = visit(takeoff, *target.tile);
            if (decision != TakeoffDecision::skip)
                return decision;
        }
        return TakeoffDecision::skip;
    }, reserved_joints);
}
// Resolve each Takeoff in angle order until the caller accepts a route or cancels.
// Called by sinkMoving(), traceMovingConnectionImpl(), routeFanoutConnection() and ForwardJoinSearch::blockedStart(), with calls in case42().
// One SRC can have several Tile targets with different reachability and occupancy.
#endif

// Select one available SRC in angle order from the caller's live mask.
// Called by CrossbarTraversal::orderedSrcNodes(),
// TraceRouteForward::candidates() and fastSearch(), with calls in angle_priority.cpp.
int fastSearch(const fpga::CBType &type, fpga::Coord angle,
               FastSearchCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(type, fpga::CB_NODE_SRC, cursor, [&](int word) { return allowed.words[word]; });
    return nextSource(type, angle, cursor);
}

// Read one backward rank from the direction order selected for this scan.
// Called by fastSearch(BackwardIncomingCursor&, fpga::Coord) and nextDestination().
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

// Select a reverse DST using an already filtered mask.
// Called by RouteEndpoints::visitBackwardTerminals().
int fastSearch(const fpga::CBType &type, const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(type, fpga::CB_NODE_DST, cursor, [&](int word) { return allowed.words[word]; });
    return nextDestination(directions, angle, cursor);
}

// Select a reverse DST by applying the live occupancy to its direct mask.
// Called by TraceRouteBackward::fastSearch().
int fastSearch(const fpga::CBType &type, const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &connected,
               const NodeMask &occupied)
{
    keepAvailable(type, fpga::CB_NODE_DST, cursor, [&](int word)
    {
        return connected.words[word] & ~occupied.words[word];
    });
    return nextDestination(directions, angle, cursor);
}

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

// Rank this DST's incoming offsets once for the current heading.
// Called by fastSearch(BackwardIncomingCursor&, fpga::Coord).
// The angle and physical distance of each offset determine its position in the order.
static void orderBackwardIncoming(BackwardIncomingCursor &cursor, fpga::Coord angle, size_t size)
{
    if (size < 2)
        return;
    std::span<size_t> order;
    if (size <= cursor.short_order.size())
        order = std::span(cursor.short_order).first(size);
    else
    {
        cursor.long_order.resize(size);
        order = cursor.long_order;
    }
    std::iota(order.begin(), order.end(), size_t{0});
    const auto &ranks = encodedOffsetRanks(angle);
    const auto key = [&](size_t at)
    {
        if (!cursor.jumps.empty())
            return incomingRank(cursor.jumps[at].delta, ranks);
        const auto *tile = cursor.indexed_sources[at].tile;
        return incomingRank(tile ? tile->coord - cursor.arrival : fpga::Coord{0, 0}, ranks);
    };
    std::ranges::sort(order, [&](size_t left, size_t right)
    {
        return std::pair{key(left), left} < std::pair{key(right), right};
    });
}

// Return one upstream SRC from the angle-ranked incoming JUMPs for this DST.
// Called by TraceRouteBackward::isDeadend(), next(), tryBlockedTakeoff() and angle_priority.cpp.
// Each record may resolve to a different source Tile.
const BackwardResolveSource *fastSearch(BackwardIncomingCursor &cursor,
                                        fpga::Coord angle)
{
    const auto size = cursor.jumps.empty() ? cursor.indexed_sources.size() : cursor.jumps.size();
    if (!cursor.initialized)
    {
        orderBackwardIncoming(cursor, angle, size);
        cursor.initialized = true;
    }
    const auto next_row = [&]
    {
        const size_t next = cursor.next++;
        if (size == 1)
            return next;
        return size <= cursor.short_order.size() ? cursor.short_order[next] : cursor.long_order[next];
    };
    // Read the next position in the order, including the single-row case.
    // Called for both the loaded rows and topology indexed by the caller.

    if (cursor.jumps.empty())
    {
        while (cursor.next < size)
        {
            const auto &source = cursor.indexed_sources[next_row()];
            if (source.tile && source.tile->cb_type)
                return &source;
        }
        return nullptr;
    }

    while (cursor.next < size)
    {
        const auto &jump = cursor.jumps[next_row()];
        auto *source = cursor.tile_at(cursor.device, cursor.arrival + jump.delta);
        if (source && source->cb_type)
        {
            cursor.source = {source, jump.node, jump.node};
            return &cursor.source;
        }
    }
    return nullptr;
}

// Visit angle-ranked departures and only build internal chains for eligible bridged exits.
// Called by fastSearch() and proveReplacementSuffix().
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
            return fastSearch(type, angle, order[bridged], endpoints & ~blocked_sources);
        }, visit, stopped, transit, allow_bridged_exit, depth);
}
// Offer each forward SRC once in angle order after filtering blocked exits.
// Called by proveReplacementSuffix(), fastSearch() below and the transit regressions.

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
// Called by TraceRouteBackward::fastSearch(), with coverage in angle_priority.cpp.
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
            return fastSearch(type, directions, angle, order[bridged], endpoints);
        }, visit, stopped, transit, std::nullopt, depth);
}
// Offer each incoming DST once in angle order.
// Called by TraceRouteBackward::fastSearch() and the reverse transit regressions.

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
    FastSearchCursor cursor;
    for (int src; (src = fastSearch(type, angle, cursor, valid)) >= 0;)
        ordered.push_back(static_cast<uint16_t>(src));
    return ordered;
}

} // namespace pnr
