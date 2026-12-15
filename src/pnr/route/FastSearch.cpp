#include "FastSearch.h"
#include "JumpEncoding.h"
#include "RouteEndpoints.h"
#include "LocalSearch.h"
#include "RouteSearchStack.h"

#include <absl/container/inlined_vector.h>
#include <algorithm>
#include <numeric>
#include <limits>

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
#include <absl/container/flat_hash_map.h>
#include <absl/container/flat_hash_set.h>
#include "Device.h"
#include "RouteSearchBudget.h"
#include "RouteTileVisit.h"
#include "TraceRouteCommon.h"
#include "Wire.h"
#endif

namespace pnr
{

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

// Select one available SRC in angle order from the caller's live mask.
// Called by CrossbarTraversal::orderedSrcNodes(), RouteDesign::routeOutTry(), RouteDesign::visitTakeoffJumps(),
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors(),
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

// Find the next angle-ranked exit reachable from the specified typed Crossbar node.
// Used in angle_priority.cpp and fanout_gap_replay.cpp.
int fastSearch(fpga::CBType &type, fpga::Coord angle, FastSearchCursor &cursor,
               fpga::CBNodeNameType from_type, int from_node)
{
    type.ensureDerivedMasks();
    return fastSearch(type, angle, cursor, type.sourceMask(from_type, from_node));
}

// Select a DST from the current direction before advancing the reverse rank.
// Called by fastSearch().
// Occupancy can empty a direction, so advance until a live DST is found.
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

// Select a reverse DST using an already filtered mask.
// Called by RouteEndpoints::visitBackwardTerminals().
int fastSearch(const fpga::CBType &type, const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(type, fpga::CB_NODE_DST, cursor, [&](int word) { return allowed.words[word]; });
    return nextDestination(directions, angle, cursor);
}

// Select a reverse DST by applying the live occupancy to its direct mask.
// Called by TraceRouteBackward::next().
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
// Return one upstream SRC from the angle-ranked incoming JUMPs for this DST.
// Called by TraceRouteBackward::isDeadend(), next(), tryBlockedTakeoff() and angle_priority.cpp.
// Each record may resolve to a different source Tile.

// Borrow the three direct-connectivity masks for this arrival node.
// Called by TraceRouteForward::next() and fastSearch(), with calls in angle_priority.cpp.
ForwardSearchMasks forwardSearchMasks(const fpga::CBType &type,
                                      fpga::CBNodeNameType arrival, int node)
{
    static const NodeMask empty;
    switch (arrival)
    {
    case fpga::CB_NODE_DST:
        return {type.dst_src.get(node).nodes, type.dst_local.get(node).nodes,
                type.dst_joint.get(node).nodes};
    case fpga::CB_NODE_LOCAL:
        return {type.local_src.get(node).nodes, type.local_local.get(node).nodes,
                type.local_joint.get(node).nodes};
    case fpga::CB_NODE_JOINT:
        return {type.joint_src.get(node).nodes, type.joint_local.get(node).nodes,
                type.joint_joint.get(node).nodes};
    default:
        return {empty, empty, empty};
    }

}

namespace
{
using namespace fpga;

struct TransitShortcuts
{
    NodeMask locals;
    NodeMask joints;
};

// Bound the sparse scan using the largest saved ID in either internal node range.
// Called by fastSearch(), visitBackwardTransit() and freeTransitSources().
int transitWordCount(const CBType &type)
{
    const auto &internal = type.bank_node_ids[0];
    if (!type.derived_masks_valid || !type.node_banks_valid || internal.empty() ||
        (type.size != 0 && (type.first_joint_num == 0 || internal.size() == NodeMask1024::bit_count)))
        return NodeMask::words_count;
    // Bank IDs are sorted within each type. A small bank with a zero split
    // contains only one type, including the case of exactly 256 LOCALs.
    int last = internal.back();
    if (type.first_joint_num != 0)
        last = std::max(last, int(internal[type.first_joint_num - 1]));
    return last / 128 + 1;
}

// Visit an internal adjacency row using the range populated by its Crossbar.
// Called by both modes of tryJoint().
// A callback can accept one candidate and terminate the scan.
template<typename Visit>
bool forEachTransitNode(const NodeMask &row, const NodeMask &blocked,
                        const NodeMask &seen, const NodeMask *bypass, int words, Visit &&visit)
{
    for (int word = 0; word < words; ++word)
    {
        auto eligible = row.words[word] & ~(blocked.words[word] | seen.words[word]);
        if (bypass)
            eligible &= ~bypass->words[word];
        if (row.for_each_set_bit128(eligible, word * 128, visit))
            return true;
    }
    return false;
}

// Explore free internal paths and omit chains with a directed shortcut from an earlier node.
// Called by visitTransitPaths() and recursively by tryJoint().
template<bool Discover>
bool tryJoint(const ForwardSearchMasks &links, int words,
              const NodeMask &blocked_locals, const NodeMask &blocked_joints,
              NodeMask &seen_locals, NodeMask &seen_joints,
              const CrossbarPath *path, TransitShortcuts *shortcuts,
              absl::FunctionRef<ForwardSearchMasks(CBNodeNameType, int)> adjacency,
              absl::FunctionRef<bool(const NodeMask &, const CrossbarPath *)> visit,
              absl::FunctionRef<bool()> stopped, int exact_exit)
{
    if (!routeSearchHasStackRoom())
        return false;
    if (stopped())
        return true;
    if constexpr (Discover)
        visit(links.sources, path);
    else if (links.sources.testBit(exact_exit))
        return visit(links.sources, path);

    if constexpr (Discover)
    {
        const auto discover = [&](CBNodeNameType kind, const NodeMask &edges,
                                  const NodeMask &blocked, NodeMask &seen)
        {
            return forEachTransitNode(edges, blocked, seen, nullptr, words, [&](int node)
            {
                // Visiting an earlier candidate can discover another node in this word.
                if (seen.testBit(node))
                    return false;
                seen.setBit(node);
                return tryJoint<true>(adjacency(kind, node), words, blocked_locals, blocked_joints,
                                      seen_locals, seen_joints, nullptr, nullptr,
                                      adjacency, visit, stopped, exact_exit);
            });
        };
        return discover(CB_NODE_LOCAL, links.locals, blocked_locals, seen_locals) ||
               discover(CB_NODE_JOINT, links.joints, blocked_joints, seen_joints);
    }
    else
    {
        using Candidates = absl::InlinedVector<int, 16>;
        const auto collect = [words](const NodeMask &edges, const NodeMask &blocked,
                                const NodeMask &seen, NodeMask &bypass, Candidates &candidates)
        {
            forEachTransitNode(edges, blocked, seen, &bypass, words, [&](int node)
            {
                candidates.push_back(node);
                bypass.setBit(node);
                return false;
            });
        };
        // Each candidate is also a shortcut from this frame for all its
        // children. Record just the bits that this frame must undo on return.
        Candidates locals, joints;
        collect(links.locals, blocked_locals, seen_locals, shortcuts->locals, locals);
        collect(links.joints, blocked_joints, seen_joints, shortcuts->joints, joints);
        const auto trace = [&](CBNodeNameType kind, const Candidates &candidates, NodeMask &seen)
        {
            for (int node : candidates)
            {
                seen.setBit(node);
                const CrossbarPath next{{kind, node}, path};
                const bool done = tryJoint<false>(adjacency(kind, node), words, blocked_locals, blocked_joints,
                                                  seen_locals, seen_joints, &next, shortcuts,
                                                  adjacency, visit, stopped, exact_exit);
                seen.clearBit(node);
                if (done)
                    return true;
            }
            return false;
        };
        const bool done = trace(CB_NODE_LOCAL, locals, seen_locals) ||
                          trace(CB_NODE_JOINT, joints, seen_joints);
        for (int node : locals)
            shortcuts->locals.clearBit(node);
        for (int node : joints)
            shortcuts->joints.clearBit(node);
        return done;
    }
}

// Collect the set of exits with one visit to each eligible internal node.
// Called by visitTransitPaths() and freeTransitSources().
NodeMask reachableTransitExits(const ForwardSearchMasks &links, int words,
                               const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                               absl::FunctionRef<ForwardSearchMasks(CBNodeNameType, int)> adjacency,
                               absl::FunctionRef<bool()> stopped)
{
    NodeMask endpoints, seen_locals, seen_joints;
    tryJoint<true>(links, words, blocked_locals, blocked_joints, seen_locals, seen_joints, nullptr,
             nullptr, adjacency, [&](const NodeMask &found, const CrossbarPath *)
             {
                 endpoints |= found;
                 return false;
             }, stopped, -1);
    return endpoints;
}

// Test whether a Crossbar row contains an unblocked internal node.
// Called by visitTransitPaths() before scanning internal chains.
// Each word covers a separate range of node IDs and can end the scan early.
bool hasUnblockedTransit(const NodeMask &links, const NodeMask &blocked, int words)
{
    for (int word = 0; word < words; ++word)
        if (links.words[word] & ~blocked.words[word])
            return true;
    return false;
}

// Try all direct exits first, then walk the internal chains to remaining exits.
// Called by the forward fastSearch() selector and visitBackwardTransit().
// Each exit has its own downstream routing attempt, whose result controls backtracking.
bool visitTransitPaths(const ForwardSearchMasks &links, int words,
                       const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                       absl::FunctionRef<ForwardSearchMasks(CBNodeNameType, int)> adjacency,
                       absl::FunctionRef<int(const NodeMask &, bool)> next,
                       absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                       absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                       absl::FunctionRef<bool()> retry_bridge,
                       std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit = std::nullopt)
{
    if (transit != CrossbarTransit::bridged)
        for (int node; !stopped() && (node = next(links.sources, false)) >= 0;)
            if (visit(node, nullptr))
                return true;
    if (transit == CrossbarTransit::direct || stopped() ||
        !(hasUnblockedTransit(links.locals, blocked_locals, words) ||
          hasUnblockedTransit(links.joints, blocked_joints, words)))
        return false;

    const NodeMask endpoints = reachableTransitExits(links, words, blocked_locals, blocked_joints,
                                                    adjacency, stopped) & ~links.sources;
    TransitShortcuts shortcuts;
    NodeMask seen_locals, seen_joints;
    bool joined = false;
    for (int node; !stopped() && (node = next(endpoints, true)) >= 0;)
    {
        if (allow_bridged_exit && !(*allow_bridged_exit)(node))
            continue;
        tryJoint<false>(links, words, blocked_locals, blocked_joints, seen_locals, seen_joints, nullptr,
                 &shortcuts, adjacency, [&](const NodeMask &, const CrossbarPath *path)
                 {
                     joined = visit(node, path);
                     return joined || !retry_bridge();
                 }, stopped, node);
        if (joined)
            return true;
    }
    return false;
}

} // namespace

// Visit angle-ranked departures and only build internal chains for eligible bridged exits.
// Called by fastSearch() and proveReplacementSuffix().
bool fastSearch(const CBType &type, Coord angle, CBNodeNameType arrival_type, int arrival,
                const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                const NodeMask &blocked_sources,
                absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                absl::FunctionRef<bool()> retry_bridge,
                std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit)
{
    if (arrival_type == CB_NODE_SRC)
        return transit != CrossbarTransit::bridged && !stopped() && visit(arrival, nullptr);
    NodeMask locals = blocked_locals;
    NodeMask joints = blocked_joints;
    if (arrival_type == CB_NODE_LOCAL)
        locals.setBit(arrival);
    else if (arrival_type == CB_NODE_JOINT)
        joints.setBit(arrival);

    std::array<FastSearchCursor, 2> order;
    return visitTransitPaths(forwardSearchMasks(type, arrival_type, arrival), transitWordCount(type),
        locals, joints,
        [&](CBNodeNameType kind, int node) { return forwardSearchMasks(type, kind, node); },
        [&](const NodeMask &endpoints, bool bridged)
        {
            return fastSearch(type, angle, order[bridged], endpoints & ~blocked_sources);
        }, visit, stopped, transit, retry_bridge, allow_bridged_exit);
}

// Visit angle-ranked departures through free internal nodes.
// Called by TraceRouteForward::next() and angle_priority.cpp.
bool fastSearch(const CBType &type, Coord angle, CBNodeNameType arrival_type, int arrival,
                const NodeMask &blocked_locals, const NodeMask &blocked_joints, const NodeMask &blocked_sources,
                absl::FunctionRef<bool(int, const CrossbarPath *)> visit, absl::FunctionRef<bool()> stopped,
                CrossbarTransit transit, absl::FunctionRef<bool()> retry_bridge)
{
    return fastSearch(type, angle, arrival_type, arrival, blocked_locals, blocked_joints, blocked_sources,
                      visit, stopped, transit, retry_bridge, std::nullopt);
}

// Visit exact routes to reverse DSTs ordered by their incoming directions.
// Called by TraceRouteBackward::next(), with coverage in angle_priority.cpp.
bool visitBackwardTransit(const CBType &type, const BackwardCrossbarMasks &masks,
                          const DirectionMasks *directions, Coord angle, int src,
                          const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                          absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                          absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                          absl::FunctionRef<bool()> retry_bridge)
{
    std::array<BackwardDstCursor, 2> order;
    const int words = &masks == type.backward_masks.get() ? transitWordCount(type) : NodeMask::words_count;
    return visitTransitPaths(
        {masks.source_dsts.get(src).nodes, masks.source_locals.get(src).nodes,
         masks.source_joints.get(src).nodes}, words, blocked_locals, blocked_joints,
        [&](CBNodeNameType kind, int node) -> ForwardSearchMasks
        {
            if (kind == CB_NODE_LOCAL)
                return {masks.local_dsts.get(node).nodes, masks.local_locals.get(node).nodes,
                        masks.local_joints.get(node).nodes};
            return {masks.joint_dsts.get(node).nodes, masks.joint_locals.get(node).nodes,
                    masks.joint_joints.get(node).nodes};
        },
        [&](const NodeMask &endpoints, bool bridged)
        {
            return fastSearch(type, directions, angle, order[bridged], endpoints);
        }, visit, stopped, transit, retry_bridge);
}

// Estimate the hop increment from the current Tile to the target.
// Called by both trace roots, GAP search and iterativeFastSearch().
size_t fastSearchStep(fpga::Coord from, fpga::Coord destination)
{
    const size_t distance = std::max(std::abs(from.x - destination.x),
                                     std::abs(from.y - destination.y));
    return std::max<size_t>(1, distance + (distance + 1) / 2);
}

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
// Reject a JUMP past the configured allowance from the start or target on either axis.
// Called by forward and backward traces, endpoint joins and preemption replacement search.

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
    if (wider_landing_seen && !*wider_landing_seen && !outside(held_route_overshoot_tiles))
        *wider_landing_seen = true;
    return true;
}
// Keep resolved JUMPs within the root and hop bounds, plus the held endpoints when joining.
// Called by TraceRouteForward::next(), TraceRouteBackward::next() and mayFeedTakeoffAnchor().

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
// Continue from the first STEP pass that covers the requested depth under the same root timer.
// Called by TraceRouteForward::run(), TraceRouteBackward::IngressVisitor and the endpoint and replacement searches.
// Each pass reports whether any live branch reached its depth boundary before the next pass can run.

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
// Exclude live LOCAL leases and mapped input reservations from transit.
// Called by forward and backward tracing, Moving and the free-transit helpers.
// Each packed input contributes a numeric LOCAL in the sparse reservation map.
NodeMask blockedTransitLocals(fpga::Tile &tile)
{
    if (!tile.input_joint_reservations_initialized)
        fpga::packedInputJointReservations(tile);
    NodeMask blocked = tile.cb.local_busy.nodes | tile.pin_state.leased_nodes;
    for (const auto &reservation : tile.input_local_reservations)
        blocked.setBit(reservation.first);
    return blocked;
}

// Discover the distinct free exits from the Fanout's retained arrival.
// Called by countAvailableForkExits() before ranking branch points.
NodeMask freeTransitSources(fpga::Tile &tile, int dst)
{
    auto &type = *tile.cb_type;
    type.ensureDerivedMasks();
    const auto reserved_joints = fpga::packedInputJointReservations(tile);
    return reachableTransitExits(forwardSearchMasks(type, fpga::CB_NODE_DST, dst), transitWordCount(type),
        blockedTransitLocals(tile), tile.cb.joint_busy.nodes | reserved_joints,
        [&](fpga::CBNodeNameType kind, int node) { return forwardSearchMasks(type, kind, node); },
        [] { return false; }) & ~tile.cb.src_busy.nodes;
}

// Keep this intermediate node's lease until the remaining path and physical hop return.
// Called by the trace frames and recursively by withTransitLeases().
bool withTransitLeases(fpga::Tile &tile, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit)
{
    return withTransitLeases(tile.cb, path, visit);
}
// Keep the intermediate node marks on the live Crossbar through a physical hop.
// Called by TraceRouteForward::next().

bool withTransitLeases(fpga::CBState &state, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit)
{
    if (!routeSearchHasStackRoom())
        return false;
    if (!path)
        return visit();
    auto &occupied = path->bridge.type == fpga::CB_NODE_LOCAL
        ? state.local_busy.nodes : state.joint_busy.nodes;
    const int node = path->bridge.node;
    struct IntermediateLease
    {
        NodeMask &occupied;
        int node;
        bool was_leased;

        // Release this node when the recursive hop returns.
        // Called on scope exit from withTransitLeases().
        ~IntermediateLease()
        {
            if (!was_leased)
                occupied.clearBit(node);
        }
    };
    const IntermediateLease lease{occupied, node, occupied.testBit(node)};
    occupied.setBit(node);
    return withTransitLeases(state, path->previous, visit);
}
// Keep intermediate node marks in the selected Crossbar state until the hop returns.
// Called by TraceRouteBackward::next(), the Tile overload and recursively for each intermediate node.


#endif

using namespace fpga;

// Check whether both coordinate offsets fit the square search radius.
// Called by ForwardJoinSearch::land(), ForwardJoinSearch::visitBlockedJumps(),
// TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryForwardJoin(),
// buildBackwardResolveIndex(), reverseFastSearchToAnchor(), fastSearchToTakeoffAnchor(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), routeBackwardToTakeoff(), traceFixedConnection() and withinEndpointSearchStart().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius)
{
    return std::abs(candidate.x - target.x) <= radius &&
           std::abs(candidate.y - target.y) <= radius;
}

// Exhaust numeric alternatives in order.
// Called by RouteEndpoints::TerminalSearch::trace(), RouteEndpoints::TerminalSearch::tried_compact_path(),
// ForwardJoinSearch::blockedStart(), reverseFastSearchToAnchor(), fastSearch(),
// routeBackwardToTakeoff() and visitBackwardPhysicalSources().
// Test the callback in numeric order because each candidate can end the scan.
bool visitSearchRange(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit)
{
    for (size_t index = begin; index < end; ++index)
        if (visit(index))
            return true;
    return false;
}

// Search raw numeric mask ranges supplied without Crossbar type information.
// Called by the compatibility numeric search and range-based tests.
// Each set bit represents a candidate whose callback can finish the search.
bool visitSearchNodes(const NodeMask &mask, int begin, int end,
                absl::FunctionRef<bool(int)> visit)
{
    for (int node = mask.nextSetBit(begin); node >= 0 && node < end;
         node = mask.nextSetBit(node + 1))
        if (visit(node))
            return true;
    return false;
}

// Search the selected 256-bit or 1024-bit bank in external numeric order.
// Called by fastSearch(), RouteEndpoints and Repair.
bool visitSearchNodes(const CBType &type, CBNodeNameType kind, const NodeMask &mask,
                absl::FunctionRef<bool(int)> visit)
{
    return forEachSearchNode(type, kind, mask, visit);
}

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
// Track typed node visits in two independently sized banks for each Tile.
// Created by fastSearch() and markJointDstDeadend().
class TypedSearchNodes
{
    std::unordered_map<const Tile *, std::array<NodeMask256, 2>> small;
    std::unordered_map<const Tile *, std::array<NodeMask1024, 2>> large;
    std::unordered_map<const Tile *, std::unordered_set<uint64_t>> sparse;

public:
    using Banks = std::array<__uint128_t *, 2>;

    // Get stable mask storage for the Tile's two banks.
    // Called by fastSearch(), visitTypedGroundingPath() and markJointDstDeadend().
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
    // Called by fastSearch(), visitTypedGroundingPath() and markJointDstDeadend().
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
    if (!index->completeTopology())
        return;
    const auto &incoming = index->incomingLocals();
    TypedSearchNodes visited;
    const auto may_reach_dst = [&](const auto &self, Tile &current,
                                   CBNodeNameType type, int node,
                                   const TypedSearchNodes::Banks &banks) -> bool
    {
        // A landed DST can be the retained anchor or an endpoint eligible for a cut.
        if (type == CB_NODE_DST || !routeSearchHasStackRoom() || RouteSearchBudget::expired(budget))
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

            if (CrossbarTraversal::predecessors(*current.cb_type, type, node,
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
// Called by visitTypedGroundingPath(), TraceRouteBackward::next(), reverse RouteEndpoints and traceMovingConnection().

static bool visitTypedGroundingPath(const TypedGroundingSearch &search,
                                    const TypedGroundingPath &path, RouteSearchBudget &budget,
                                    RouteSearchBudget::ProbeTimer &timer,
                                    bool &reached_dst, TypedSearchNodes &active,
                                    const TypedSearchNodes::Banks &banks)
{
    if (!routeSearchHasStackRoom() ||
        timer.expired(&budget, search.depth ? search.depth->budget : nullptr))
    {
        if (search.interrupted)
            *search.interrupted = true;
        return false;
    }
    const auto &current = path.node;
    const RouteTileVisit entrance{
        (path.parent ? current.tile != path.parent->node.tile : search.count_root)
            ? current.tile : nullptr};
    if (!entrance.accepted)
        return false;
    bool found_dst = current.type == CB_NODE_DST;
    const SearchStep step = [&]
    {
        const RouteSearchBudget::Pause pause{
            found_dst && search.dst_callback_runs_nested_search ? &budget : nullptr};
        return search.enter(path);
    }();
    // Give the visitor its own time when it starts a new backward trace.
    // Called when this typed search offers a node to its caller.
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
        const auto next_banks = previous.tile == current.tile ? banks : active.banks(*previous.tile);
        return active.visit(previous, next_banks, [&]
        {
            if (!search.available(path, previous))
                return false;
            if (search.depth)
            {
                const auto &bounds = search.depth->distance_to_dst;
                const auto remaining = bounds.find({previous.tile, previous.type, previous.node});
                if (remaining != bounds.end() && remaining->second == std::numeric_limits<size_t>::max())
                    return false;
                // Leave one fragment for Takeoff after reaching a Grounding DST.
                if (path.size >= search.depth->fragments ||
                    (remaining != bounds.end() &&
                     remaining->second >= search.depth->fragments - path.size))
                {
                    search.depth->cutoff = true;
                    found_dst = true;
                    return false;
                }
            }
            return visitTypedGroundingPath(search, {previous, &path}, budget, timer,
                                          found_dst, active, next_banks);
        });
    };
    const auto &crossbar = *current.tile->cb_type;
    static const NodeMask no_deadends;
    const auto &joint_deadends = search.check_joint_deadends
        ? current.tile->cb.joint_dst_deadend.nodes : no_deadends;
    const auto *physical_joints = current.tile->coord == search.target
        ? search.physical_target_joints : nullptr;
    const auto visit = [&](CBNodeNameType kind, int id)
    {
        if (physical_joints && kind == CB_NODE_JOINT && joint_deadends.testBit(id) &&
            !physical_joints->testBit(id))
            return false;
        return follow({current.tile, kind, id});
    };
    // Check live Grounding for a marked JOINT when a free physical DST reaches it.
    // Called for each typed predecessor of the current node.
    const auto &pruned_deadends = physical_joints ? no_deadends : joint_deadends;
    if (search.forward ? CrossbarTraversal::visitSuccessors(crossbar, current.type, current.node, visit)
                       : CrossbarTraversal::predecessors(crossbar, current.type, current.node, visit, pruned_deadends))
        return true;

    if (search.incoming)
    {
        const auto &index = *search.incoming;
        const auto &locals = index.incomingLocals();
        const auto at = current.tile->coord;
        const auto incoming = locals.find({at.x, at.y, current.type, current.node});
        if (incoming != locals.end() && visitSearchRange(0, incoming->second.size(), [&](size_t i)
            {
                const auto &source = incoming->second[i];
                return follow({source.tile, CB_NODE_LOCAL, source.local});
            }))
            return true;
    }

    reached_dst |= found_dst;
    if (!search.forward && search.check_joint_deadends && search.incoming && current.type == CB_NODE_JOINT &&
        (!physical_joints || !physical_joints->testBit(current.node)) &&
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
// Called by fastSearch() and recursively by visitTypedGroundingPath().

bool fastSearch(const TypedGroundingSearch &search, const TypedGroundingPath &path)
{
    RouteSearchBudget budget{search.forward ? "fastSearchLocalForward" : "fastSearchLocalBackward"};
    RouteSearchBudget::enterSearch(&budget);
    bool reached_dst = false;
    RouteSearchBudget::ProbeTimer timer;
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
            return visitTypedGroundingPath(search, path, budget, timer, reached_dst, active, banks);
        });
    };
    const bool joined = path.parent ? with_prefix(with_prefix, *path.parent, start) : start();
    const bool expired = RouteSearchBudget::expired(&budget, search.depth ? search.depth->budget : nullptr);
    if (expired && search.interrupted)
        *search.interrupted = true;
    return !expired && joined;
}
// Start a typed search at a mapped LOCAL with the caller's endpoint depth and search timer.
// Called by fastSearch(), RouteEndpoints::visitLocalEndpoint(), RouteEndpoints::TerminalSearch::run() and visitTypedGroundingEntries().

// Enumerate direct and bridged departures, with an optional already-owned exact SRC.
// Called by fastSearch(), visitReverseRoute() and RouteRepair's GAP searches.
bool fastSearch(Tile &tile, int dst, const CrossbarSearchLimits &limits,
                absl::FunctionRef<bool(CrossbarExit)> visit, int exact_src,
                bool retained_src, Coord angle, absl::FunctionRef<bool()> stopped,
                CrossbarTransit transit)
{
    auto &type = *tile.cb_type;
    type.ensureDerivedMasks();
    NodeMask blocked = tile.cb.src_busy.nodes | limits.used_sources;
    if (retained_src && exact_src >= 0 && !limits.used_sources.testBit(exact_src))
        blocked.clearBit(exact_src);
    NodeMask blocked_locals, blocked_joints;
    if (transit != CrossbarTransit::direct)
    {
        blocked_joints = tile.cb.joint_busy.nodes | limits.used_joints | packedInputJointReservations(tile);
        blocked_locals = blockedTransitLocals(tile) | limits.used_locals;
    }

    if (exact_src >= 0 && (exact_src >= CB_MAX_NODES || blocked.testBit(exact_src)))
        return false;
    if (exact_src < 0 && transit != CrossbarTransit::bridged)
    {
        FastSearchCursor shared_order;
        const auto shared = limits.shared_sources & ~limits.used_sources;
        for (int src; !stopped() && (src = fastSearch(type, angle, shared_order, shared)) >= 0;)
            if (visit({src}))
                return true;
    }
    if (exact_src >= 0)
    {
        NodeMask exact;
        exact.setBit(exact_src);
        blocked |= ~exact;
    }

    return fastSearch(type, angle, CB_NODE_DST, dst, blocked_locals, blocked_joints, blocked,
        [&](int src, const CrossbarPath *path)
        {
            CrossbarExit exit{src};
            if (path && !path->previous)
            {
                if (path->bridge.type == CB_NODE_JOINT)
                    exit.joint = path->bridge.node;
                else
                    exit.local = path->bridge.node;
            }
            else if (path && !path->previous->previous && path->bridge.type == CB_NODE_JOINT &&
                     path->previous->bridge.type == CB_NODE_JOINT)
            {
                exit.joint = path->bridge.node;
                exit.joint2 = path->previous->bridge.node;
            }
            else
            {
                for (auto *node = path; node; node = node->previous)
                    exit.bridges.push_back(node->bridge);
                std::reverse(exit.bridges.begin(), exit.bridges.end());
            }
            return visit(std::move(exit));
        }, stopped, transit);
}
// Convert the selected transit path into a GAP departure while retaining explicit long chains.
// Called by the forward GAP trace, reverse GAP search and Repair's connectivity checks.

NodeMask candidateDstsForSrc(Tile &tile, int src, bool ignore_reverse_joint_deadends)
{
    const auto &type = *tile.cb_type;
    const auto reserved = packedInputJointReservations(tile);
    NodeMask dsts;
    NodeMask seen_locals = blockedTransitLocals(tile);
    NodeMask seen_joints = tile.cb.joint_busy.nodes | reserved;
    if (!ignore_reverse_joint_deadends)
        seen_joints |= tile.cb.joint_dst_deadend.nodes;
    const auto visit = [&](const auto &self, CBNodeNameType kind, int node) -> bool
    {
        if (kind == CB_NODE_DST)
        {
            dsts.setBit(node);
            return false;
        }
        if (kind == CB_NODE_LOCAL || kind == CB_NODE_JOINT)
        {
            auto &seen = kind == CB_NODE_LOCAL ? seen_locals : seen_joints;
            if (seen.testBit(node))
                return false;
            seen.setBit(node);
        }
        if (kind != CB_NODE_SRC || node == src)
            CrossbarTraversal::predecessors(type, kind, node,
                [&](CBNodeNameType previous, int id) { return self(self, previous, id); });
        return false;
    };
    visit(visit, CB_NODE_SRC, src);
    return dsts;
}
// Gather the DSTs with a free Crossbar path to this SRC using the caller's direction.
// Called by reverse GAP searches, RouteRepair::run() and collectSmallFreeGapComponent().


#endif

// Return the first alias for RouteEndpoints's route fragments and route tests; delegates the lookup to CrossbarTraversal::connNames.
// Called by RouteEndpoints::connName().
const CBConnName *CrossbarTraversal::connName(const CBType &type,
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

// Return aliases to Tech's selectConcreteConn, RouteDesign's route validation, and CrossbarTraversal::connName.
// Called by RouteEndpoints::connNames() and CrossbarTraversal::connName().
const std::vector<CBConnName> *
CrossbarTraversal::connNames(const CBType &type, CBNodeNameType from_type,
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
// Called by RouteEndpoints::srcNodes(), CrossbarTraversal::orderedSrcNodes(), RouteRepair::run(), with calls in fanout_gap_replay.cpp.
const std::vector<uint16_t> *CrossbarTraversal::srcNodes(const CBType &type,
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

// Filter the complete numeric order for RouteEndpoints's typed-node enumeration.
// Called by RouteEndpoints::orderedSrcNodes().
// Reachability must be combined with the order of the angle-ranked SRC list.
const std::vector<uint16_t> &
CrossbarTraversal::orderedSrcNodes(CBType &type, CBNodeNameType from_type,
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

// Build inverse Crossbar masks for callers that construct numeric topology explicitly.
// Called by RouteEndpoints::prepareBackwardTrace() and the angle and stack regressions.
BackwardCrossbarMasks CrossbarTraversal::backwardMasks(const CBType &type)
{
    return type.buildBackwardMasks();
}

// Visit direct CB arcs in typed numeric order until a candidate is accepted.
// Called by ForwardJoinSearch::next() and RouteRepair::RepairSuccessorSearch::visitSuccessors().
bool CrossbarTraversal::visitSuccessors(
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
        return CrossbarTraversal::visitSuccessors(crossbar, type, node,
            [&](CBNodeNameType kind, int successor) { return next(next, kind, successor); });
    };
    return reaches_source(reaches_source, CB_NODE_LOCAL, local);
}

// Visit every directed predecessor inside the Crossbar, stopping on acceptance.
// Called by typed Grounding, reverse RouteEndpoints, Moving reachability and input support checks.
// Each ordered predecessor carries a distinct typed node and has its own lease.
bool CrossbarTraversal::predecessors(
    const CBType &cb, CBNodeNameType kind, int id,
    absl::FunctionRef<bool(CBNodeNameType, int)> visit,
    const NodeMask &excluded_joints)
{
    if (id < 0 || id >= CB_MAX_NODES)
        return false;
    if (const auto &backward = cb.backward_masks; backward && cb.derived_masks_valid)
    {
        const auto &rows = backward->ordered_predecessors;
        const auto found = rows.find((int(kind) << 12) | id);
        if (found == rows.end())
            return false;
        for (const uint16_t entry : found->second)
        {
            const auto type = static_cast<CBNodeNameType>(entry >> 12);
            const int node = entry & (CB_MAX_NODES - 1);
            if ((type != CB_NODE_JOINT || !excluded_joints.testBit(node)) && visit(type, node))
                return true;
        }
        return false;
    }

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
