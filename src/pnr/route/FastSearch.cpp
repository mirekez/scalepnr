#include "FastSearch.h"
#include "FullSearch.h"

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
#include "Device.h"
#include "RouteSearchBudget.h"
#include "RouteTileVisit.h"
#include "TraceRouteCommon.h"
#include "Wire.h"
#endif

#include <bit>

namespace pnr
{

namespace
{

// Seed or narrow a hop's cursor while recording which mask words can be read.
// Called by fastSearch() and startForwardExits().
// Walk only the words that can contain candidates from the previous call.
template <typename Cursor, typename AvailableWord>
void keepAvailable(Cursor &cursor, AvailableWord available)
{
    static_assert(NodeMask::words_count == 32);
    if (!cursor.initialized)
    {
        cursor.remaining_words = 0;
        for (int word = 0; word < NodeMask::words_count; ++word)
        {
            const auto allowed = available(word);
            cursor.remaining.words[word] = allowed;
            cursor.remaining_words |= uint32_t(allowed != 0) << word;
        }

        cursor.initialized = true;
        return;
    }

    uint32_t words = cursor.remaining_words;
    for (uint32_t pending = words; pending; pending &= pending - 1)
    {
        const int word = std::countr_zero(pending);
        cursor.remaining.words[word] &= available(word);
        if (cursor.remaining.words[word] == 0)
            words &= ~(uint32_t{1} << word);
    }

    cursor.remaining_words = words;
}

// Consume one node and remove its word if this was the last bit in it.
// Called by nextDestination() and nextSource().
template <typename Cursor>
int consume(Cursor &cursor, int node)
{
    const int word = node / 128;
    cursor.remaining.words[word] &= ~(__uint128_t{1} << (node % 128));
    if (cursor.remaining.words[word] == 0)
        cursor.remaining_words &= ~(uint32_t{1} << word);
    return node;
}

// Find the first remaining node, optionally intersecting a direction mask.
// Called by nextDestination().
// Searching active words in order preserves the lowest numeric node.
template <typename Cursor>
int firstRemaining(const Cursor &cursor, const NodeMask *direction = nullptr)
{
    for (uint32_t words = cursor.remaining_words; words; words &= words - 1)
    {
        const int word = std::countr_zero(words);
        auto candidates = cursor.remaining.words[word];
        if (direction)
            candidates &= direction->words[word];
        if (candidates)
            return word * 128 + NodeMask::ctz128(candidates);
    }

    return -1;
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
int nextSource(fpga::Coord angle, FastSearchCursor &cursor)
{
    if (!cursor.remaining_words)
        return -1;

    constexpr int lane_bits = 4;
    constexpr int lane_mask = (1 << lane_bits) - 1;
    const auto &ranks = encodedOffsetRanks(angle);
    int best_src = -1;
    int best_rank = 256;
    for (uint32_t words = cursor.remaining_words; words; words &= words - 1)
    {
        const int word = std::countr_zero(words);
        auto candidates = cursor.remaining.words[word];
        while (candidates)
        {
            const int bit = NodeMask::ctz128(candidates);
            const int src = word * 128 + bit;
            const int rank = ranks[src >> lane_bits];
            if (rank < best_rank)
            {
                if (rank == 0)
                    return consume(cursor, src);
                best_src = src;
                best_rank = rank;
            }

            candidates &= ~(__uint128_t{0xffff} << (bit & ~lane_mask));
        }

    }

    return consume(cursor, best_src);
}

} // namespace

// Select one available SRC in angle order from the caller's live mask.
// Called by FullSearch::orderedSrcNodes(), RouteDesign::routeOutTry(), RouteDesign::visitTakeoffJumps(),
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors(),
// TraceRouteForward::candidates() and fastSearch(), with calls in angle_priority.cpp.
int fastSearch(const fpga::CBType &, fpga::Coord angle,
               FastSearchCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(cursor, [&](int word) { return allowed.words[word]; });
    return nextSource(angle, cursor);
}

// Read one backward rank from the same physical angle ordering.
// Called by fastSearch() and nextDestination().
static uint16_t backwardDirection(fpga::Coord angle, uint16_t rank)
{
    constexpr uint16_t zero_direction = 7 * 15 + 7;
    if (angle.x == 0 && angle.y == 0)
    {
        if (rank == 0)
            return zero_direction;
        --rank;
    }

    const auto &order = fpga::CBType::angleOrder(angle);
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
    if (!cursor.remaining_words)
        return -1;

    if (cursor.bucket)
    {
        const int dst = firstRemaining(cursor, cursor.bucket);
        if (dst >= 0)
            return consume(cursor, dst);
        cursor.bucket = nullptr;
    }

    if (directions)
    {
        const auto &entries = directions->values.read();
        while (cursor.angle_rank < 225)
        {
            const auto direction = backwardDirection(angle, cursor.angle_rank++);
            const auto entry = entries.find(direction);
            if (entry == entries.end())
                continue;
            const int dst = firstRemaining(cursor, &entry->second.jump);
            if (dst >= 0)
            {
                cursor.bucket = &entry->second.jump;
                return consume(cursor, dst);
            }

        }

    }

    return consume(cursor, firstRemaining(cursor));
}

// Select a reverse DST using an already filtered mask.
// Called by Docking::visitBackwardTerminals().
int fastSearch(const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(cursor, [&](int word) { return allowed.words[word]; });
    return nextDestination(directions, angle, cursor);
}

// Select a reverse DST by applying the live occupancy to its direct mask.
// Called by TraceRouteBackward::next().
int fastSearch(const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &connected,
               const NodeMask &occupied)
{
    keepAvailable(cursor, [&](int word)
    {
        return connected.words[word] & ~occupied.words[word];
    });
    return nextDestination(directions, angle, cursor);
}

// Read the next reverse physical source from the current angle bucket.
// Called by TraceRouteBackward::isDeadend(), TraceRouteBackward::next() and TraceRouteBackward::tryBlockedTakeoff().
// Empty angle buckets must be skipped before reading the next incoming link.
const BackwardResolveSource *fastSearch(BackwardIncomingCursor &cursor,
                                        fpga::Coord angle)
{
    if (!cursor.choices)
        return nullptr;
    while (cursor.next == cursor.end && cursor.angle_rank < 225)
    {
        const auto direction = backwardDirection(angle, cursor.angle_rank++);
        if (const auto *range = cursor.choices->range(direction))
        {
            cursor.next = range->begin;
            cursor.end = range->end;
        }

    }

    return cursor.next == cursor.end ? nullptr :
        &cursor.choices->sources[cursor.choices->source_indices[cursor.next++]];
}

// Scan live words starting at the bridge cursor without building a mask.
// Called by fastSearch() and startForwardExits().
// A bridge can occupy any word, so stop at the first word with a free bit.
template <typename AvailableWord>
static int nextBridgeBit(int start, AvailableWord available)
{
    if (start >= CB_MAX_NODES)
        return -1;
    int word = start / 128;
    auto candidates = available(word) & (~__uint128_t{0} << (start % 128));
    while (!candidates && ++word < NodeMask::words_count)
        candidates = available(word);
    return candidates ? word * 128 + NodeMask::ctz128(candidates) : -1;
}

// Consume one LOCAL before considering a JOINT.
// Called by fastSearch() and forwardBridgeToSource().
template <typename FindLocal, typename FindJoint>
static CrossbarBridge nextBridge(CrossbarBridgeCursor &cursor,
                                 FindLocal find_local, FindJoint find_joint)
{
    if (cursor.next_local < CB_MAX_NODES)
    {
        const int node = find_local(cursor.next_local);
        if (node >= 0)
        {
            cursor.next_local = node + 1;
            return {fpga::CB_NODE_LOCAL, node};
        }

        cursor.next_local = CB_MAX_NODES;
    }

    const int node = find_joint(cursor.next_joint);
    cursor.next_joint = node >= 0 ? node + 1 : CB_MAX_NODES;
    return {fpga::CB_NODE_JOINT, node};
}

// Continue through caller-filtered LOCAL and JOINT masks.
// Called by TraceRouteBackward::next().
CrossbarBridge fastSearch(CrossbarBridgeCursor &cursor, const NodeMask &locals,
                          const NodeMask &joints)
{
    return nextBridge(cursor, [&](int next) { return locals.nextSetBit(next); },
                      [&](int next) { return joints.nextSetBit(next); });
}

// Borrow the three direct-connectivity masks for this arrival node.
// Called by TraceRouteForward::next() and fastSearch(), with calls in angle_priority.cpp.
ForwardSearchMasks forwardSearchMasks(const fpga::CBType &type,
                                      fpga::CBNodeNameType arrival, int node)
{
    static const NodeMask empty;
    switch (arrival)
    {
    case fpga::CB_NODE_DST:
        return {type.dst_src.get(node).jump, type.dst_local.get(node).local,
                type.dst_joint.get(node).joint};
    case fpga::CB_NODE_LOCAL:
        return {type.local_src.get(node).jump, type.local_local.get(node).local,
                type.local_joint.get(node).joint};
    case fpga::CB_NODE_JOINT:
        return {type.joint_src.get(node).jump, type.joint_local.get(node).local,
                type.joint_joint.get(node).joint};
    default:
        return {empty, empty, empty};
    }

}

// Prepare the SRC cursor and the first eligible bridge positions for one CB.
// Called by fastSearch().
// Each eligible LOCAL or JOINT has a distinct outgoing SRC mask.
static void startForwardExits(const fpga::CBType &type,
                              const ForwardSearchMasks &masks,
                              ForwardHopCursor &cursor,
                              const fpga::CBState &state,
                              const NodeMask &pin_leases,
                              const NodeMask &excluded,
                              fpga::CBNodeNameType arrival_type, int arrival,
                              const NodeMask *shared_sources)
{
    const auto locals = masks.locals & ~(state.local_busy.local | pin_leases);
    NodeMask local_sources;
    locals.for_each_set_bit([&](int local)
    {
        if (arrival_type == fpga::CB_NODE_LOCAL && local == arrival)
            return false;
        const auto &sources = type.local_src.get(local).jump;
        if (sources != NodeMask{})
        {
            cursor.transit_locals.setBit(local);
            local_sources |= sources;
        }

        return false;
    });
    if (const int local = cursor.transit_locals.firstSetBit(); local >= 0)
        cursor.first_local = local;
    const int first_joint = nextBridgeBit(0, [&](int word)
    {
        return masks.joints.words[word] & ~state.joint_busy.jump.words[word];
    });
    NodeMask joint_sources;
    if (first_joint >= 0)
    {
        cursor.first_joint = first_joint;
        for (int joint = first_joint; joint >= 0;
             joint = masks.joints.nextSetBit(joint + 1))
            joint_sources |= type.joint_src.get(joint).jump;
    }

    // Rank only connected SRCs. Bridge selection checks live JOINT occupancy.
    keepAvailable(cursor.exits, [&](int word)
    {
        const auto connected_joint_sources =
            joint_sources.words[word] & type.valid_src_nodes.words[word];
        const auto shared = shared_sources ? shared_sources->words[word] : 0;
        const auto free = (masks.sources.words[word] | local_sources.words[word] |
                           connected_joint_sources) &
                          ~state.src_busy.jump.words[word];
        return (free | shared) & ~excluded.words[word];
    });
}

// Find the next unoccupied bridge to the SRC currently ranked first.
// Called by fastSearch().
// The inverse JOINT mask also describes reverse arcs, so verify the forward edge.
static CrossbarBridge forwardBridgeToSource(const fpga::CBType &type,
                                             const ForwardSearchMasks &masks,
                                             ForwardHopCursor &cursor,
                                             const fpga::CBState &state,
                                             const NodeMask &pin_leases)
{
    return nextBridge(cursor.bridges_to_source, [&](int start)
    {
        for (int local = cursor.transit_locals.nextSetBit(start); local >= 0;
             local = cursor.transit_locals.nextSetBit(local + 1))
        {
            if (!state.local_busy.local.testBit(local) && !pin_leases.testBit(local) &&
                type.local_src.get(local).jump.testBit(cursor.source))
                return local;
        }

        return -1;
    }, [&](int start)
    {
        if (start >= CB_MAX_NODES)
            return -1;
        const auto &incoming = type.src_reachable_joints.get(cursor.source).joint;
        for (int joint = incoming.nextSetBit(start); joint >= 0;
             joint = incoming.nextSetBit(joint + 1))
        {
            if (masks.joints.testBit(joint) && !state.joint_busy.jump.testBit(joint) &&
                type.joint_src.get(joint).jump.testBit(cursor.source))
                return joint;
        }

        return -1;
    });
}

// Rank each SRC by angle and use its direct arc when available.
// Called by both forward fastSearch() entry points.
static ForwardHopChoice fastSearch(const fpga::CBType &type, fpga::Coord angle,
                            fpga::CBNodeNameType arrival_type, int arrival,
                            const ForwardSearchMasks &masks,
                            ForwardHopCursor &cursor, const fpga::CBState &state,
                            const NodeMask &pin_leases, bool probe_local_terminal,
                            const NodeMask &excluded, const NodeMask *shared_sources)
{
    if (arrival_type == fpga::CB_NODE_SRC)
    {
        if (cursor.exits.initialized)
            return {};
        cursor.exits.initialized = true;
        return {fpga::CB_NODE_SRC, arrival, {}};
    }

    if (probe_local_terminal && cursor.next_terminal < CB_MAX_NODES)
    {
        const int local = nextBridgeBit(cursor.next_terminal, [&](int word)
        {
            auto available = masks.locals.words[word] &
                             ~(state.local_busy.local.words[word] | pin_leases.words[word]);
            if (arrival_type == fpga::CB_NODE_LOCAL && arrival >= 0 &&
                arrival / 128 == word)
                available &= ~(__uint128_t{1} << (arrival % 128));
            return available;
        });
        cursor.next_terminal = local >= 0 ? local + 1 : CB_MAX_NODES;
        if (local >= 0)
            return {fpga::CB_NODE_LOCAL, local, {}};
    }

    if (!cursor.exits.initialized)
        startForwardExits(type, masks, cursor, state, pin_leases, excluded,
                          arrival_type, arrival, shared_sources);

    for (;;)
    {
        if (cursor.source >= 0 && !state.src_busy.jump.testBit(cursor.source) &&
            !excluded.testBit(cursor.source))
        {
            const auto bridge = forwardBridgeToSource(type, masks, cursor, state, pin_leases);
            if (bridge.node >= 0)
                return {fpga::CB_NODE_SRC, cursor.source, bridge};
        }

        cursor.source = nextSource(angle, cursor.exits);
        if (cursor.source < 0)
            return {};
        cursor.bridges_to_source = {cursor.first_local, cursor.first_joint};
        if (shared_sources && shared_sources->testBit(cursor.source))
            return {fpga::CB_NODE_SRC, cursor.source, {}};
        if (masks.sources.testBit(cursor.source) &&
            !state.src_busy.jump.testBit(cursor.source) && !excluded.testBit(cursor.source))
        {
            // The direct arc reaches the same SRC without leasing a bridge.
            cursor.bridges_to_source = {CB_MAX_NODES, CB_MAX_NODES};
            return {fpga::CB_NODE_SRC, cursor.source, {}};
        }
    }
}

// Rank direct and one-bridge hops for ordinary forward tracing.
// Called by TraceRouteForward::next() and angle_priority.cpp.
ForwardHopChoice fastSearch(const fpga::CBType &type, fpga::Coord angle,
                            fpga::CBNodeNameType arrival_type, int arrival,
                            const ForwardSearchMasks &masks,
                            ForwardHopCursor &cursor, const fpga::CBState &state,
                            const NodeMask &pin_leases, bool probe_local_terminal,
                            const NodeMask &excluded)
{
    return fastSearch(type, angle, arrival_type, arrival, masks, cursor, state,
                      pin_leases, probe_local_terminal, excluded, nullptr);
}

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
// Follow one Tile hop at a time using the caller's endpoint and live route claims.
// Called by fastSearch() and recursively by visitFastGapHop().
static bool visitFastGapHop(const ForwardRouteSearch &search, const SearchPosition &position,
                            const SearchJump *proof, bool replaying, RouteSearchBudget &budget)
{
    const auto stopped = [&] { return RouteSearchBudget::expired(&budget) || search.stopped(); };
    if (stopped())
        return false;
    const RouteTileVisit root{position.depth == 0 && !replaying ? &position.tile : nullptr};
    if (!root.accepted)
        return false;
    CrossbarSearchLimits limits;
    const auto step = search.enter(search, position, limits, replaying);
    if (step == SearchStep::stop || step == SearchStep::done)
        return step == SearchStep::done;

    auto &tile = position.tile;
    const bool stay_in_window = step == SearchStep::full && !replaying;
    bool joined = false;
    const auto jump = [&](CrossbarExit exit)
    {
        fpga::Device::JumpTargetCursor cursor;
        fpga::TileJumpTarget target;
        while (search.has_capacity() && !stopped() &&
               fpga::Device::current().nextJumpTarget(tile, exit.src, cursor, target))
        {
            if (proof && (target.tile != &proof->landing || target.dst_node != proof->dst))
                continue;
            if (stay_in_window &&
                !withinSearchWindow(target.tile->coord, search.aim, fpga::GROUNDING_RADIUS))
                continue;
            const RouteTileVisit entrance{!replaying && target.tile != &tile ? target.tile : nullptr};
            if (!entrance.accepted)
                continue;
            const auto label = search.visit(position, limits, exit, target);
            if (!label)
                continue;
            const SearchPosition child{*target.tile, target.dst_node, *label, position.depth + 1};
            joined = visitFastGapHop(search, child, proof ? proof->suffix : nullptr, replaying, budget);
            search.backtrack(position, target);
            if (joined)
                return true;
        }

        return !search.has_capacity() || stopped();
    };

    if (replaying)
    {
        if (proof && !limits.used_sources.testBit(proof->exit.src) &&
            !limits.used_locals.testBit(proof->exit.local) &&
            !limits.used_joints.testBit(proof->exit.joint) &&
            !limits.used_joints.testBit(proof->exit.joint2))
            jump(proof->exit);
    }
    else if (step == SearchStep::full)
        fullSearch(tile, position.dst, limits, jump);
    else
    {
        const auto connected = forwardSearchMasks(*tile.cb_type, fpga::CB_NODE_DST, position.dst);
        const NodeMask joints = connected.joints & ~limits.used_joints;
        const NodeMask blocked_locals = tile.pin_state.leased_nodes | limits.used_locals;
        const ForwardSearchMasks masks{connected.sources, connected.locals, joints};
        ForwardHopCursor cursor;
        while (search.has_capacity() && !stopped())
        {
            const auto choice = fastSearch(*tile.cb_type, search.aim - tile.coord, fpga::CB_NODE_DST,
                position.dst, masks, cursor, tile.cb, blocked_locals, false,
                limits.used_sources, &limits.shared_sources);
            if (choice.node < 0)
                break;
            CrossbarExit exit{choice.node};
            if (choice.bridge.type == fpga::CB_NODE_LOCAL)
            {
                exit.local = choice.bridge.node;
                if (exit.local >= 0 && inputLocalReserved(tile, exit.local))
                    continue;
            }
            else
                exit.joint = choice.bridge.node;
            if (jump(exit))
                break;
        }
    }

    return joined;
}
// Give a GAP trace or replay its own root budget.
// Called by RouteRepair::searchGap() and RouteRepair::joinGapBackward().
bool fastSearch(const ForwardRouteSearch &search, const SearchPosition &position,
                const SearchJump *proof, bool replaying)
{
    RouteSearchBudget budget{replaying ? "fastSearchGapReplay" : "fastSearchGapForward"};
    RouteSearchBudget::enterSearch(&budget);
    const bool joined = visitFastGapHop(search, position, proof, replaying, budget);
    return !RouteSearchBudget::expired(&budget) && joined;
}
#endif

} // namespace pnr
