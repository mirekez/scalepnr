#include "FastSearch.h"
#include "JumpEncoding.h"
#include "Tile.h"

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

// Seed a hop's compact mask, or remove candidates that became unavailable.
// Called by selectSource().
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
// Called by nextSource().
template <typename Cursor>
int consume(Cursor &cursor, int node)
{
    cursor.remaining.clear(node);
    return node;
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

// Read one backward rank from the direction order selected for this scan.
// Called by fastBackwardSearch() when a DST row has several candidates.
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

static bool fastBackwardSearch(const DirectionMasks *directions, Coord angle, const NodeMask &row,
                               const NodeMask *direct,
                               absl::FunctionRef<bool(int)> visit, absl::FunctionRef<bool()> stopped)
{
    NodeMask tried;
    const auto available = [&](int word)
    {
        return row.words[word] & ~tried.words[word] & ~(direct ? direct->words[word] : 0);
    };
    // Read the current connectivity word without copying the row into an iterator.
    // Called by fastBackwardSearch() before and after each continuation.
    int first_word = 0;
    const auto scan = [&](const NodeMask *bucket) -> std::optional<bool>
    {
        for (int word = first_word; word < NodeMask::words_count; ++word)
        {
            const auto direction = bucket ? bucket->words[word] : ~__uint128_t{0};
            while (const auto live = available(word) & direction)
            {
                const int dst = word * 128 + NodeMask::ctz128(live);
                if (stopped())
                    return false;
                tried.setBit(dst);
                if (visit(dst))
                    return true;
            }
        }
        return std::nullopt;
    };
    // A value ends the search. An exhausted bucket yields to the next direction.
    // Called by fastBackwardSearch() for ranked DSTs and the unranked remainder.
    // The callback may clear later candidates or finish the entire route.
    const int first = row.firstSetBit();
    if (first < 0)
        return false;
    if (directions && row.nextSetBit(first + 1) >= 0)
    {
        const auto &order = CBType::angleOrder(angle);
        const auto &entries = directions->values.read();
        for (uint16_t rank = 0; rank <= order.size(); ++rank)
        {
            while (first_word < NodeMask::words_count && !available(first_word))
                ++first_word;
            if (first_word == NodeMask::words_count)
                return false;
            const auto entry = entries.find(backwardDirection(order, angle == Coord{0, 0}, rank));
            if (entry != entries.end())
                if (const auto result = scan(&entry->second.nodes))
                    return *result;
        }
    }
    return scan(nullptr).value_or(false);
}
// Read the shared DST row in angle order and call each continuation immediately.
// Called by visitBackwardTransit() and the terminal fastBackwardSearch() overload.
// Direction buckets overlap and a caller can reject one DST while accepting the next.

bool fastBackwardSearch(const CBType &, const DirectionMasks *directions, Coord angle,
                        const NodeMask &allowed, absl::FunctionRef<bool(int)> visit,
                        absl::FunctionRef<bool()> stopped)
{
    return fastBackwardSearch(directions, angle, allowed, nullptr, visit, stopped);
}
// Track refused terminal DSTs for just this search.
// Called by preferredRetainedPredecessor() and the compact Landing fastBackwardSearch() overload.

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
    return localSearch(type, arrival_type, arrival, blocked_locals, blocked_joints,
        [&](const NodeMask &endpoints, bool bridged)
        {
            return selectSource(type, angle, order[bridged], endpoints & ~blocked_sources);
        }, visit, stopped, transit, allow_bridged_exit, depth);
}
// Offer each eligible forward SRC directly from the arrival row or through a relay.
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

bool visitBackwardTransit(const CBType &type, const BackwardCrossbarMasks &masks,
                          const DirectionMasks *directions, Coord angle, int src,
                          const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                          absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                          absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                          LocalSearchDepth depth)
{
    const auto &direct = masks.source_dsts.get(src).nodes;
    if (transit != CrossbarTransit::bridged &&
        fastBackwardSearch(type, directions, angle, direct,
                           [&](int dst) { return visit(dst, nullptr); }, stopped))
        return true;
    if (transit == CrossbarTransit::direct || stopped())
        return false;
    const auto &locals = masks.source_locals.get(src).nodes;
    const auto &joints = masks.source_joints.get(src).nodes;
    if ((locals & ~blocked_locals) == NodeMask{} && (joints & ~blocked_joints) == NodeMask{})
        return false;
    if (!depth.allows(1))
        return false;
    const auto try_dst = [&](int dst)
    {
        return localBackwardSearch(type, masks, src, dst, blocked_locals, blocked_joints, visit, stopped, depth);
    };
    // Search only the selected arrival, retaining each recursive relay through its callback.
    // Called by fastBackwardSearch() for indirect transit.
    const auto &arrivals = type.dsts_reaching_src.get(src).nodes;
    return fastBackwardSearch(directions, angle, arrivals, &direct, try_dst, stopped);
}
// Select the DST by angle before entering the reverse Crossbar path.
// Called by fastBackwardSearch(), angle_priority.cpp and the reverse transit tests 1.2 and 1.4.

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
