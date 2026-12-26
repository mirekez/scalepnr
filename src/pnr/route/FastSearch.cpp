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

uint16_t sourceLanes(const NodeMask &sources, unsigned offset)
{
    return static_cast<uint16_t>(sources.words[offset / 8] >> (offset % 8 * 16));
}
// Read the live lanes for one offset without copying the complete SRC mask.
// Called by the direct and typed fastForwardSearch() loops.

} // namespace

bool fastForwardSearch(const CBType &type, Coord angle, const NodeMask &allowed,
                       absl::FunctionRef<bool(int)> visit, absl::FunctionRef<bool()> stopped)
{
    if (stopped())
        return false;
    const int first = allowed.firstSetBit();
    if (first < 0)
        return false;
    const auto &order = CBType::orderedJumpIds(angle);
    NodeMask256 ranks;
    if (!type.size)
    {
        // Most compact rows use only a few directions. Skip the other offsets.
        for (int src = first; src >= 0; src = allowed.nextSetBit((src | 15) + 1))
        {
            const unsigned rank = order.src_ranks[src / 16];
            ranks.words[rank / 128] |= __uint128_t{1} << (rank % 128);
        }
    }
    for (int rank = 0; rank < std::ssize(order.src_offsets); ++rank)
    {
        if (!type.size)
        {
            rank = ranks.nextSetBit(rank);
            if (rank < 0)
                break;
        }
        const int offset = order.src_offsets[rank];
        for (auto lanes = sourceLanes(allowed, offset); lanes; lanes &= lanes - 1)
        {
            const int src = offset * 16 + std::countr_zero(lanes);
            if (!allowed.testBit(src))
                continue;
            if (visit(src))
                return true;
            if (stopped())
                return false;
        }
    }
    return false;
}
// Run each live SRC continuation in angle order, checking changes after each refusal.
// Called by forward trace, Takeoff, localSearch(), Moving, orderedSrcNodes() and angle_priority.
// Each departure can change live leases, cancel the search or finish a route.

bool fastSearch(Tile &tile, CBNodeNameType kind, int node, Coord angle,
                const NodeMask &excluded_srcs, int required_src,
                absl::FunctionRef<bool()> stopped,
                absl::FunctionRef<TakeoffDecision(int, LocalPath)> visit,
                const NodeMask &reserved_joints)
{
    if (!tile.cb_type || node < 0 || node >= CB_MAX_NODES || stopped())
        return false;
    tile.cb_type->ensureDerivedMasks();
    const auto *connected = CrossbarTraversal::srcNodes(*tile.cb_type, kind, node);
    if (!connected)
        return false;
    NodeMask rejected = reserved_joints;
    const auto try_src = [&](int src)
    {
        const auto path = localSearch(tile, kind, node, src, rejected, true);
        if (!path)
            return false;
        const auto &busy = tile.cb.joint_busy.nodes;
        const bool occupied = path->joint >= 0 && busy.testBit(path->joint);
        const bool occupied2 = path->joint2 >= 0 && busy.testBit(path->joint2);
        const auto decision = visit(src, *path);
        if (decision == TakeoffDecision::reject)
        {
            if (occupied)
                rejected.setBit(path->joint);
            if (occupied2)
                rejected.setBit(path->joint2);
        }
        return decision == TakeoffDecision::accept;
    };
    // Exclude occupied JOINTs only after a rejected replacement proof.
    // Called for the requested SRC or by the angle-ordered loop below.
    if (required_src >= 0)
        return !excluded_srcs.testBit(required_src) && std::ranges::find(*connected, required_src) != connected->end()
            && try_src(required_src);
    NodeMask sources;
    for (int src : *connected)
        if (!excluded_srcs.testBit(src))
            sources.setBit(src);
    return fastForwardSearch(*tile.cb_type, angle, sources, try_src, stopped);
}
// Try a fixed Takeoff or follow each angle-ordered SRC through its exact local path.
// Called by routeOutTry() and the physical JUMP overload of fastSearch().
// The compact connectivity list contains individual SRC IDs at unrelated mask positions.

bool fastForwardSearch(const LocalSearchNode &from, Coord angle,
                       absl::FunctionRef<bool(CBNodeNameType, int)> follow,
                       absl::FunctionRef<bool()> stopped)
{
    const auto &tile = *from.tile;
    const auto links = forwardSearchMasks(*tile.cb_type, from.type, from.node);
    if (stopped())
        return false;
    if (links.sources.firstSetBit() >= 0)
    {
        for (const int offset : CBType::orderedJumpIds(angle).src_offsets)
        {
            for (auto lanes = sourceLanes(links.sources, offset); lanes; lanes &= lanes - 1)
            {
                const int src = offset * 16 + std::countr_zero(lanes);
                if (tile.cb.src_busy.nodes.testBit(src))
                    continue;
                if (follow(CB_NODE_SRC, src))
                    return true;
                if (stopped())
                    return false;
            }
        }
    }
    return localSearch(from, links, follow, stopped);
}
// Follow direct SRCs first, then try intermediate JOINTs and LOCALs.
// Called by ForwardJoinSearch::next().
// Each SRC runs a separate recursive continuation that can accept, reject or cancel.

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
        const auto &order = CBType::orderedJumpIds(angle).dst_directions;
        const auto &entries = directions->values.read();
        for (const auto direction : order)
        {
            while (first_word < NodeMask::words_count && !available(first_word))
                ++first_word;
            if (first_word == NodeMask::words_count)
                return false;
            const auto entry = entries.find(direction);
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
    const auto &ranks = CBType::orderedJumpIds(angle).src_ranks;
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

bool fastSearch(const CBType &type, Coord angle, CBNodeNameType arrival_type, int arrival,
                const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                const NodeMask &blocked_sources,
                absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit, LocalSearchDepth depth)
{
    if (arrival_type == CB_NODE_SRC)
        return transit != CrossbarTransit::bridged && !stopped() && visit(arrival, nullptr);
    const auto links = forwardSearchMasks(type, arrival_type, arrival);
    if (transit != CrossbarTransit::bridged && fastForwardSearch(type, angle, links.sources,
            [&](int src) { return !blocked_sources.testBit(src) && visit(src, nullptr); }, stopped))
        return true;
    if (transit == CrossbarTransit::direct || stopped())
        return false;
    return localSearch(type, arrival_type, arrival, blocked_locals, blocked_joints, angle,
                       blocked_sources, visit, stopped, allow_bridged_exit, depth);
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
