#include "FastSearch.h"
#include "FullSearch.h"

#include <bit>

namespace pnr
{

namespace
{

// Seed or narrow a hop's cursor while recording which mask words can be read.
// Used by the forward SRC and backward DST selectors.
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
// Used by the forward SRC and backward DST selectors.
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
// Used by backward DST selection and the direction-independent SRC fallback.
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

// Pick the smallest lane first, then the smallest SRC in that lane.
// Used by the forward SRC selector for a loaded physical direction.
// A physical direction can span multiple words when it has remapped SRCs.
int prioritySource(const FastSearchCursor &cursor, const NodeMask &direction)
{
    __uint128_t combined = 0;
    for (uint32_t words = cursor.remaining_words; words; words &= words - 1)
    {
        const int word = std::countr_zero(words);
        combined |= cursor.remaining.words[word] & direction.words[word];
    }

    if (!combined)
        return -1;

    combined |= combined >> 64;
    combined |= combined >> 32;
    combined |= combined >> 16;
    const int lane = std::countr_zero(static_cast<uint16_t>(combined));
    constexpr __uint128_t lane_zero =
        (__uint128_t{0x0001000100010001} << 64) | 0x0001000100010001;
    const auto lane_bits = lane_zero << lane;
    for (uint32_t words = cursor.remaining_words; words; words &= words - 1)
    {
        const int word = std::countr_zero(words);
        const auto candidates =
            cursor.remaining.words[word] & direction.words[word] & lane_bits;
        if (candidates)
            return word * 128 + NodeMask::ctz128(candidates);
    }

    return -1;
}

// Resume the existing physical, encoded, then numeric fallback order.
// Used by the direct SRC selector and the forward trace's intra-CB selector.
int nextSource(const fpga::CBType &type, fpga::Coord angle,
               FastSearchCursor &cursor)
{
    if (!cursor.remaining_words)
        return -1;
    if (cursor.phase >= 2)
        return consume(cursor, firstRemaining(cursor));

    const auto &order = fpga::CBType::angleOrder(angle);
    const auto &directions = type.priority_srcs_by_delta.values.read();
    if (directions.empty() && cursor.phase == 0)
        cursor.phase = 1;

    for (; cursor.phase < 2; ++cursor.phase, cursor.next_bucket = 0)
    {
        for (; cursor.next_bucket < order.size(); ++cursor.next_bucket)
        {
            const int first_src = order[cursor.next_bucket].first_src;
            int src = -1;
            if (cursor.phase == 0)
            {
                const auto direction = directions.find(first_src);
                if (direction != directions.end())
                    src = prioritySource(cursor, direction->second.jump);
            }

            else
            {
                const auto lanes = static_cast<uint16_t>(
                    cursor.remaining.words[first_src / 128] >> (first_src % 128));
                if (lanes)
                    src = first_src + std::countr_zero(lanes);
            }

            if (src >= 0)
                return consume(cursor, src);
        }

    }

    return consume(cursor, firstRemaining(cursor));
}

} // namespace

// Select one available SRC in angle order from the caller's live mask.
// Used by Docking, Takeoff, RouteRepair, and the angle-priority tests.
int fastSearch(const fpga::CBType &type, fpga::Coord angle,
               FastSearchCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(cursor, [&](int word) { return allowed.words[word]; });
    return nextSource(type, angle, cursor);
}

// Read one backward rank from the same physical angle ordering.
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

int fastSearch(fpga::CBType &type, fpga::Coord angle, FastSearchCursor &cursor,
               fpga::CBNodeNameType from_type, int from_node)
{
    type.ensureDerivedMasks();
    return fastSearch(type, angle, cursor, type.sourceMask(from_type, from_node));
}

// Select a DST from the current direction before advancing the reverse rank.
// Used by the two reverse DST selector entry points.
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
// Used by callers that supply their own availability policy.
int fastSearch(const DirectionMasks *directions, fpga::Coord angle,
               BackwardDstCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(cursor, [&](int word) { return allowed.words[word]; });
    return nextDestination(directions, angle, cursor);
}

// Select a reverse DST by applying the live occupancy to its direct mask.
// Used by TraceRouteBackward when the child hop has unwound.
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
// Used by the forward selector for LOCAL and JOINT availability.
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
// Used by both traces with their respective bridge availability rules.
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
// Used by TraceRouteBackward for a physical predecessor SRC.
CrossbarBridge fastSearch(CrossbarBridgeCursor &cursor, const NodeMask &locals,
                          const NodeMask &joints)
{
    return nextBridge(cursor, [&](int next) { return locals.nextSetBit(next); },
                      [&](int next) { return joints.nextSetBit(next); });
}

// Borrow the three direct-connectivity masks for this arrival node.
// Used by TraceRouteForward at the start of each CB visit.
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

// Select one step within this crossbar. The caller owns placement, leases and
// physical jumps, including whether a chosen LOCAL can continue in transit.
ForwardHopChoice fastSearch(const fpga::CBType &type, fpga::Coord angle,
                            fpga::CBNodeNameType arrival_type, int arrival,
                            const ForwardSearchMasks &masks,
                            ForwardHopCursor &cursor, const fpga::CBState &state,
                            const NodeMask &pin_leases, bool probe_local_terminal,
                            const NodeMask &excluded)
{
    if (arrival_type == fpga::CB_NODE_SRC && !cursor.exits.initialized)
    {
        cursor.exits.initialized = true;
        return {fpga::CB_NODE_SRC, arrival};
    }

    if (cursor.reachable)
    {
        keepAvailable(cursor.exits, [&](int word)
        {
            return cursor.reachable->words[word] &
                   ~(state.src_busy.jump.words[word] | excluded.words[word]);
        });
        const int src = nextSource(type, angle, cursor.exits);
        if (src >= 0)
            return {fpga::CB_NODE_SRC, src};
    }

    const auto bridge = nextBridge(
        cursor.bridges,
        [&](int next)
        {
            return nextBridgeBit(next, [&](int word)
            {
                auto available = masks.locals.words[word] & ~state.local_busy.local.words[word];
                if (!probe_local_terminal)
                    available &= ~pin_leases.words[word];
                if (arrival_type == fpga::CB_NODE_LOCAL && arrival >= 0 &&
                    word == arrival / 128)
                    available &= ~(__uint128_t{1} << (arrival % 128));
                return available;
            });
        },
        [&](int next)
        {
            return nextBridgeBit(next, [&](int word)
            {
                return masks.joints.words[word] & ~state.joint_busy.jump.words[word];
            });
        });
    if (bridge.node < 0)
        return {};

    cursor.exits.reset();
    cursor.bridge = bridge;
    cursor.reachable = bridge.type == fpga::CB_NODE_LOCAL
        ? &type.local_src.get(bridge.node).jump : &type.joint_src.get(bridge.node).jump;
    return {bridge.type, bridge.node};
}

} // namespace pnr
