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

// Read the live lanes for one offset without copying the complete SRC mask.
// Called by visitAllSourcesByAngle() and visitAllForwardJoinNodes().
uint16_t sourceLanes(const NodeMask &sources, unsigned offset)
{
    return static_cast<uint16_t>(sources.words[offset / 8] >> (offset % 8 * 16));
}

} // namespace

// Run each live SRC continuation in angle order, checking changes after each refusal.
// Called by visitAllForwardCrossbarPaths(), visitTakeoffSources(), visitAllForwardTransit(), visitAllLocalForward(), endpoint joins, Moving and SRC order tests.
// Each departure can change live leases, cancel the search or finish a route.
bool visitAllSourcesByAngle(const CBType &type, Coord angle, const NodeMask &allowed,
                         absl::FunctionRef<bool(int)> visit, absl::FunctionRef<bool()> stopped)
{
    if (stopped())
        return false;
    const int first = allowed.firstSetBit();
    if (first < 0)
        return false;
    if (allowed.nextSetBit(first + 1) < 0)
        return visit(first);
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

// Follow direct SRCs first, then try intermediate JOINTs and LOCALs.
// Called by the angle priority and source order tests.
bool visitAllForwardJoinNodes(const LocalSearchNode &from, Coord angle,
                           absl::FunctionRef<bool(CBNodeNameType, int)> follow,
                           absl::FunctionRef<bool()> stopped)
{
    const auto &tile = *from.tile;
    const auto links = forwardSearchMasks(*tile.cb_type, from.type, from.node);
    if (stopped())
        return false;
    if (visitAllSourcesByAngle(*tile.cb_type, angle, links.sources, [&](int src)
        {
            return !tile.cb.src_busy.nodes.testBit(src) && follow(CB_NODE_SRC, src);
        }, stopped))
        return true;
    if (stopped())
        return false;
    return visitAllForwardRelays(from, links, follow, stopped);
}

// Read the shared DST row in angle order and call each continuation immediately.
// Called by visitAllBackwardTransit() and visitAllDestinationsByAngle().
// Direction buckets overlap and a caller can reject one DST while accepting the next.
static bool visitAllRankedDstRow(const DirectionMasks *directions, Coord angle, const NodeMask &row,
                              const NodeMask *direct,
                              absl::FunctionRef<bool(int)> visit, absl::FunctionRef<bool()> stopped)
{
    const int first = row.firstSetBit();
    if (first < 0)
        return false;
    if (row.nextSetBit(first + 1) < 0)
        return (!direct || !direct->testBit(first)) && !stopped() && visit(first);

    static_assert(NodeMask::words_count <= 32);
    uint32_t live_words = 0;
    NodeMask tried = direct ? *direct : NodeMask{};
    for (int word = first / 128; word < NodeMask::words_count; ++word)
        if (row.words[word] & ~tried.words[word])
            live_words |= uint32_t{1} << word;
    if (!live_words)
        return false;
    // Retire exhausted words and recheck live candidates after every callback.
    // Called by visitAllRankedDstRow() for ranked DSTs and the unranked remainder.
    // The callback may clear later candidates or finish the entire route.
    const auto scan = [&](const NodeMask *bucket) -> std::optional<bool>
    {
        for (auto pending = live_words; pending; pending &= pending - 1)
        {
            const int word = std::countr_zero(pending);
            const auto direction = bucket ? bucket->words[word] : ~__uint128_t{0};
            auto live = row.words[word] & ~tried.words[word];
            while (const auto candidates = live & direction)
            {
                if (stopped())
                    return false;
                const int dst = word * 128 + NodeMask::ctz128(candidates);
                tried.setBit(dst);
                if (visit(dst))
                    return true;
                live = row.words[word] & ~tried.words[word];
            }
            if (!live)
                live_words &= ~(uint32_t{1} << word);
        }
        return live_words ? std::nullopt : std::optional{false};
    };
    if (directions && !directions->values.empty())
    {
        const auto &entries = directions->values.read();
        for (const auto direction : CBType::orderedJumpIds(angle).dst_directions)
        {
            const auto entry = entries.find(direction);
            if (entry != entries.end())
                if (const auto result = scan(&entry->second.nodes))
                    return *result;
        }
    }
    return scan(nullptr).value_or(false);
}

// Try every eligible DST in heading order without excluding direct entries.
// Called by visitAllBackwardTransit(), visitLandingEntriesByAngle(), endpoint joins, preemption and the angle tests.
bool visitAllDestinationsByAngle(const CBType &, const DirectionMasks *directions, Coord angle,
                              const NodeMask &allowed, absl::FunctionRef<bool(int)> visit,
                              absl::FunctionRef<bool()> stopped)
{
    return visitAllRankedDstRow(directions, angle, allowed, nullptr, visit, stopped);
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

// Rank the physical incoming offsets once for both transit passes.
// Called by visitAllIncomingJumpsByAngle().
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


// Traverse incoming JUMPs in angle order and propagate acceptance through both passes.
// Called by backward trace, blocked Takeoff, reverse Landing, replacement proofs and the angle tests.
// Each incoming JUMP leads to a distinct predecessor and can accept or reject the continuation.
bool visitAllIncomingJumpsByAngle(const BackwardIncoming &incoming, Coord angle,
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
    // Keep the resolved source on the stack until the entire continuation returns.
    // Called by visitAllIncomingJumpsByAngle() for direct and bridged transit.
    // Distinct physical JUMPs can share one direction and have independent continuations.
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
    return (transit != CrossbarTransit::bridged && search(CrossbarTransit::direct)) ||
           (transit != CrossbarTransit::direct && search(CrossbarTransit::bridged));
}

// Read direct SRCs only on a direct pass. The relay search reads its own arrival row.
// Called by visitAllForwardCrossbarPaths(), angle_priority, 1.2_trace_backward_bridge_depth and 5.9_replacement_skips_blocked_bridged_exit.
bool visitAllForwardTransit(const CBType &type, Coord angle, CBNodeNameType arrival_type, int arrival,
                         const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                         const NodeMask &blocked_sources,
                         absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                         absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                         std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit, LocalSearchDepth depth,
                         std::optional<absl::FunctionRef<int(const NodeMask &)>> prefer_bridged_exit)
{
    if (arrival_type == CB_NODE_SRC)
        return transit != CrossbarTransit::bridged && !stopped() && visit(arrival, nullptr);
    if (transit != CrossbarTransit::bridged &&
        visitAllSourcesByAngle(type, angle, forwardSearchMasks(type, arrival_type, arrival).sources,
            [&](int src) { return !blocked_sources.testBit(src) && visit(src, nullptr); }, stopped))
        return true;
    if (transit == CrossbarTransit::direct || stopped())
        return false;
    // Rank only the SRCs reachable through this Crossbar, with the current heading.
    // Called by visitAllLocalForward() while each SRC's relay chain is live.
    const auto select = [&](const NodeMask &exits, absl::FunctionRef<bool(int)> follow)
    {
        if (stopped())
            return false;
        const auto try_exit = [&](int src)
        {
            return !blocked_sources.testBit(src) && (!allow_bridged_exit || (*allow_bridged_exit)(src)) && follow(src);
        };
        if (!prefer_bridged_exit)
            return visitAllSourcesByAngle(type, angle, exits, try_exit, stopped);

        auto remaining = exits & ~blocked_sources;
        const int preferred = (*prefer_bridged_exit)(remaining);
        if (preferred >= 0 && remaining.testBit(preferred) && !stopped())
        {
            remaining.clearBit(preferred);
            if (try_exit(preferred))
                return true;
        }
        return visitAllSourcesByAngle(type, angle, remaining, try_exit, stopped);
    };
    return visitAllLocalForward(ForwardRelays{type, arrival_type, arrival, blocked_locals,
                                           blocked_joints, select, visit, stopped, depth});
}

// Select the DST by angle before entering the reverse Crossbar path.
// Called by visitAllFastBackward(), angle_priority.cpp and the reverse transit tests 1.2 and 1.4.
bool visitAllBackwardTransit(const CBType &type, const BackwardCrossbarMasks &masks,
                          const DirectionMasks *directions, Coord angle, int src,
                          const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                          absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                          absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                          LocalSearchDepth depth)
{
    const auto &direct = masks.source_dsts.get(src).nodes;
    if (transit != CrossbarTransit::bridged &&
        visitAllDestinationsByAngle(type, directions, angle, direct,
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
    // Search only the selected arrival, retaining each recursive relay through its callback.
    // Called by visitAllRankedDstRow() for indirect transit.
    const auto try_dst = [&](int dst)
    {
        return visitAllLocalBackward(BackwardRelays{type, masks, src, dst, blocked_locals, blocked_joints,
                                                  visit, stopped, depth});
    };
    const auto &arrivals = type.dsts_reaching_src.get(src).nodes;
    return visitAllRankedDstRow(directions, angle, arrivals, &direct, try_dst, stopped);
}

// Estimate the hop increment from the current Tile to the target.
// Called by both trace roots and visitAllFastSearchDepths().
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
// Called by TraceRouteForward::visitAllFastForward(), TraceRouteBackward::visitAllFastBackward() and mayFeedTakeoffAnchor().
bool RouteOvershoot::rejects(fpga::Coord root, fpga::Coord from, fpga::Coord to,
                             fpga::Coord target) const
{
    // Apply the same bounds when deciding whether a wider retry can help.
    // Called for the active allowance and the optional wider retry.
    const auto outside = [&](int limit)
    {
        return jumpOvershootsTarget(root, to, target, limit) ||
               jumpOvershootsTarget(from, to, target, limit) ||
               (held_sink && jumpOvershootsTarget(root, to, *held_sink, limit));
    };
    if (!outside(tiles))
        return false;
    if (wider_anchor_seen && !*wider_anchor_seen && !outside(held_route_overshoot_tiles))
        *wider_anchor_seen = true;
    return true;
}

// Continue from the first STEP pass that covers the requested depth under the same root timer.
// Called by TraceRouteForward::visitForward(), TraceRouteBackward::IngressVisitor and the endpoint and replacement searches.
// Each pass reports whether any live branch reached its depth boundary before the next pass can run.
bool visitAllFastSearchDepths(fpga::Coord from, fpga::Coord destination, size_t max_depth,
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
// Called by TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryForwardJoin(),
// buildBackwardResolveIndex(), visitAllFastPathsToAnchor(), visitTakeoff(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), visitBackwardToTakeoff(), visitFixedConnection() and withinEndpointSearchStart().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius)
{
    return std::abs(candidate.x - target.x) <= radius &&
           std::abs(candidate.y - target.y) <= radius;
}

} // namespace pnr
