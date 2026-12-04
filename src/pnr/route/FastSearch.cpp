#include "FastSearch.h"
#include "JumpEncoding.h"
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

// Seed a hop's compact mask, or remove candidates that became unavailable.
// Called by fastSearch() and startForwardExits().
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
// Called by FullSearch::orderedSrcNodes(), RouteDesign::routeOutTry(), RouteDesign::visitTakeoffJumps(),
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors(),
// TraceRouteForward::candidates() and fastSearch(), with calls in angle_priority.cpp.
int fastSearch(const fpga::CBType &type, fpga::Coord angle,
               FastSearchCursor &cursor, const NodeMask &allowed)
{
    keepAvailable(type, fpga::CB_NODE_SRC, cursor, [&](int word) { return allowed.words[word]; });
    return nextSource(type, angle, cursor);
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
    if (cursor.remaining.empty())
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
// Called by Docking::visitBackwardTerminals().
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
CrossbarBridge fastSearch(const fpga::CBType &type, CrossbarBridgeCursor &cursor,
                          const NodeMask &locals,
                          const NodeMask &joints)
{
    const auto eligible = [](int) { return true; };
    return nextBridge(cursor,
        [&](int next) { return firstSearchNode(type, fpga::CB_NODE_LOCAL, locals, next, eligible); },
        [&](int next) { return firstSearchNode(type, fpga::CB_NODE_JOINT, joints, next, eligible); });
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

// Prepare the SRC cursor and the first eligible bridge positions for one CB.
// Called by fastSearch().
// Each eligible LOCAL or JOINT has a distinct outgoing SRC mask.
static void startForwardExits(const fpga::CBType &type,
                              const ForwardSearchMasks &masks,
                              ForwardHopCursor &cursor,
                              const fpga::CBState &state,
                              const NodeMask &pin_leases,
                              const NodeMask &excluded,
                              fpga::CBNodeNameType arrival_type, int arrival)
{
    const bool allow_bridge = arrival_type != fpga::CB_NODE_LOCAL || ROUTING_EFFORT != 0;
    const auto locals = allow_bridge ? masks.locals & ~(state.local_busy.nodes | pin_leases)
                                     : NodeMask{};
    NodeMask transit_locals;
    NodeMask local_sources;
    forEachSearchNode(type, fpga::CB_NODE_LOCAL, locals, [&](int local)
    {
        if (arrival_type == fpga::CB_NODE_LOCAL && local == arrival)
            return false;
        const auto &sources = type.local_src.get(local).nodes;
        if (sources != NodeMask{})
        {
            transit_locals.setBit(local);
            if (cursor.first_local == CB_MAX_NODES)
                cursor.first_local = local;
            local_sources |= sources;
        }

        return false;
    });
    cursor.transit_locals.assign(type, fpga::CB_NODE_LOCAL, transit_locals);
    NodeMask joint_sources;
    const NodeMask no_joints;
    forEachSearchNode(type, fpga::CB_NODE_JOINT, allow_bridge ? masks.joints : no_joints, [&](int joint)
    {
        if (cursor.first_joint == CB_MAX_NODES)
        {
            if (state.joint_busy.nodes.testBit(joint))
                return false;
            cursor.first_joint = joint;
        }
        joint_sources |= type.joint_src.get(joint).nodes;
        return false;
    });

    // Rank only connected SRCs. Bridge selection checks live JOINT occupancy.
    keepAvailable(type, fpga::CB_NODE_SRC, cursor.exits, [&](int word)
    {
        const auto connected_joint_sources =
            joint_sources.words[word] & type.valid_src_nodes.words[word];
        const auto free = (masks.sources.words[word] | local_sources.words[word] |
                           connected_joint_sources) &
                          ~state.src_busy.nodes.words[word];
        return free & ~excluded.words[word];
    });
}
// Prepare the free exits and eligible bridge positions for one Crossbar.
// Called by the forward fastSearch() cursor.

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
        int result = -1;
        cursor.transit_locals.forEach([&](int local, int)
        {
            if (local < start || state.local_busy.nodes.testBit(local) ||
                pin_leases.testBit(local) ||
                !type.local_src.get(local).nodes.testBit(cursor.source))
                return false;
            result = local;
            return true;
        });
        return result;
    }, [&](int start)
    {
        const auto &incoming = type.src_reachable_joints.get(cursor.source).nodes;
        return firstSearchNode(type, fpga::CB_NODE_JOINT, incoming, start, [&](int joint)
        {
            return masks.joints.testBit(joint) && !state.joint_busy.nodes.testBit(joint) &&
                type.joint_src.get(joint).nodes.testBit(cursor.source);
        });
    });
}

ForwardHopChoice fastSearch(const fpga::CBType &type, fpga::Coord angle,
                            fpga::CBNodeNameType arrival_type, int arrival,
                            const ForwardSearchMasks &masks,
                            ForwardHopCursor &cursor, const fpga::CBState &state,
                            const NodeMask &pin_leases, bool probe_local_terminal,
                            const NodeMask &excluded)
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
        const int local = firstSearchNode(type, fpga::CB_NODE_LOCAL, masks.locals,
                                          cursor.next_terminal, [&](int node)
        {
            return !state.local_busy.nodes.testBit(node) && !pin_leases.testBit(node) &&
                (arrival_type != fpga::CB_NODE_LOCAL || node != arrival);
        });
        cursor.next_terminal = local >= 0 ? local + 1 : CB_MAX_NODES;
        if (local >= 0)
            return {fpga::CB_NODE_LOCAL, local, {}};
    }

    if (!cursor.exits.initialized)
        startForwardExits(type, masks, cursor, state, pin_leases, excluded,
                          arrival_type, arrival);

    for (;;)
    {
        if (cursor.source >= 0 && !state.src_busy.nodes.testBit(cursor.source) &&
            !excluded.testBit(cursor.source))
        {
            const auto bridge = forwardBridgeToSource(type, masks, cursor, state, pin_leases);
            if (bridge.node >= 0)
                return {fpga::CB_NODE_SRC, cursor.source, bridge};
        }

        cursor.source = nextSource(type, angle, cursor.exits);
        if (cursor.source < 0)
            return {};
        cursor.bridges_to_source = {cursor.first_local, cursor.first_joint};
        if (masks.sources.testBit(cursor.source) &&
            !state.src_busy.nodes.testBit(cursor.source) && !excluded.testBit(cursor.source))
        {
            // The direct arc reaches the same SRC without leasing a bridge.
            cursor.bridges_to_source = {CB_MAX_NODES, CB_MAX_NODES};
            return {fpga::CB_NODE_SRC, cursor.source, {}};
        }
    }
}
// Rank direct and one-bridge hops, using a direct arc first when it reaches the same SRC.
// Called by TraceRouteForward::next(), visitFastGapHop() and angle_priority.cpp.

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
// Run a typed endpoint search with the fast trace's LOCAL and JOINT depth.
// Called by visitTypedGroundingEntries().
bool fastSearch(const TypedGroundingSearch &search, const TypedGroundingPath &root,
                unsigned effort)
{
    return fullSearch(search, root, effort);
}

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
    const bool stay_in_window = position.full_search_start_depth >= 0;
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
                !withinSearchWindow(target.tile->coord, search.aim, fpga::FULL_SEARCH_RADIUS))
                continue;
            const RouteTileVisit entrance{!replaying && target.tile != &tile ? target.tile : nullptr};
            if (!entrance.accepted)
                continue;
            const auto label = search.visit(position, limits, exit, target);
            if (!label)
                continue;
            int full_search_start_depth = position.full_search_start_depth;
            if (!stay_in_window &&
                withinSearchWindow(target.tile->coord, search.aim, fpga::FULL_SEARCH_START_RADIUS))
                full_search_start_depth = position.depth + 1;
            const SearchPosition child{*target.tile, target.dst_node, *label, position.depth + 1,
                                       full_search_start_depth};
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
        const auto angle = search.aim - tile.coord;
        // Follow exact configured same-source JUMPs before opening a new branch.
        const auto shared = limits.shared_sources & ~limits.used_sources;
        if (shared != NodeMask{})
        {
            FastSearchCursor shared_cursor;
            while (search.has_capacity() && !stopped())
            {
                const int src = fastSearch(*tile.cb_type, angle, shared_cursor, shared);
                if (src < 0)
                    break;
                if (jump({src}))
                    return joined;
            }
        }
        const auto connected = forwardSearchMasks(*tile.cb_type, fpga::CB_NODE_DST, position.dst);
        const NodeMask joints = connected.joints & ~limits.used_joints;
        const NodeMask blocked_locals = tile.pin_state.leased_nodes | limits.used_locals;
        const ForwardSearchMasks masks{connected.sources, connected.locals, joints};
        ForwardHopCursor cursor;
        while (search.has_capacity() && !stopped())
        {
            const auto choice = fastSearch(*tile.cb_type, angle, fpga::CB_NODE_DST,
                position.dst, masks, cursor, tile.cb, blocked_locals, false,
                limits.used_sources);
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
// Search each Tile's exits and continue recursively through the selected physical landing.
// Called by fastSearch() and recursively by visitFastGapHop().
// Give a GAP trace or replay its own root budget.
// Called by RouteRepair::searchGap() and RouteRepair::joinGapBackward().
bool fastSearch(const ForwardRouteSearch &search, const SearchPosition &position,
                const SearchJump *proof, bool replaying, bool *timed_out)
{
    RouteSearchBudget budget{replaying ? "fastSearchGapReplay" : "fastSearchGapForward"};
    RouteSearchBudget::enterSearch(&budget);
    auto root = position;
    if (root.full_search_start_depth < 0 &&
        withinSearchWindow(root.tile.coord, search.aim, fpga::FULL_SEARCH_START_RADIUS))
        root.full_search_start_depth = root.depth;
    const bool joined = visitFastGapHop(search, root, proof, replaying, budget);
    const bool expired = RouteSearchBudget::expired(&budget);
    if (timed_out)
        *timed_out = expired;
    return !expired && joined;
}
// Follow a GAP path within the root's timer and report expiration to the caller.
// Called by RouteRepair::searchGap() and RouteRepair::joinGapBackward().
#endif

} // namespace pnr
