#include "ElapsedClock.h"
#include "FastSearch.h"
#include "Crossbar.h"
#include "Tile.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <format>
#include <random>
#include <string>
#include <tuple>
#include <vector>

namespace
{

struct TestFailure
{
    std::string message;
};

void require(bool condition, const std::string &message)
{
    if (!condition)
    {
        throw TestFailure{message};
    }

}

NodeMask bit(int index)
{
    return NodeMask{0, 1} << index;
}

int encodeJump(int dx, int dy, int lane)
{
    auto encode = [](int value)
    {
        return value & 0xf;
    };

    return (encode(dx) << 8) | (encode(dy) << 4) | (lane & 0xf);
}

int decodeSigned4(int value)
{
    value &= 0xf;
    return (value & 0x8) ? value - 16 : value;
}

fpga::Coord encodedJumpDelta(int src)
{
    return {decodeSigned4((src >> 8) & 0xf), decodeSigned4((src >> 4) & 0xf)};
}

fpga::CBType makeCrossbar(const std::vector<int> &sources, int local)
{
    fpga::CBType cb{};
    cb.name = "ANGLE_PRIORITY_CB";
    cb.type_id = 0;
    cb.rememberNodeName(fpga::CB_NODE_LOCAL, local, "LOCAL_OUT");
    for (int src : sources)
    {
        cb.rememberNodeName(fpga::CB_NODE_SRC, src, std::format("SRC_{}", src));
        cb.rememberNodeName(fpga::CB_NODE_DST, src, std::format("DST_{}", src));
        cb.local_src[local].nodes |= bit(src);
        cb.dst_by_src[src].push_back(fpga::CBType::ResolvedJump{
            encodedJumpDelta(src), cb.type_id, uint16_t(src), {}, false});
    }

    cb.rebuildOutgoingSrcs();
    cb.ensureDerivedMasks();
    return cb;
}

// Check angle order against reachable SRCs and deliberately remapped anchors.
// Used by the angle_priority executable.
// Verify angle order for reachable and remapped physical departures.
// Called by main().
void testNodeSpecificPriorityExcludesUnreachableSources()
{
    constexpr int selected_local = 14;
    constexpr int unrelated_local = 15;
    int west_short = encodeJump(-1, 0, 0);
    int west_long = encodeJump(-4, 0, 0);
    int exact_north_but_unreachable = encodeJump(0, -1, 0);
    fpga::CBType cb = makeCrossbar(
        {west_long, exact_north_but_unreachable, west_short}, selected_local);
    cb.local_src[selected_local].nodes = bit(west_short) | bit(west_long);
    cb.local_src[unrelated_local].nodes = bit(exact_north_but_unreachable);
    cb.rebuildOutgoingSrcs();

    cb.ensureDerivedMasks();
    const auto exits = cb.sourceMask(fpga::CB_NODE_LOCAL, selected_local);
    std::vector<int> seen;
    const auto record = [&](int src) { seen.push_back(src); return false; };
    const auto running = [] { return false; };
    require(!pnr::visitAllSourcesByAngle(cb, {-20, 0}, exits, record, running) &&
            seen == std::vector<int>{west_short, west_long},
            "blocking search lost or repeated an angle-ranked source");

    // A remapped physical jump leaves the encoded SRC order intact. The
    // selected numeric ID still indexes its original loaded anchor entry.
    const int encoded_west = encodeJump(-1, 0, 3);
    const int encoded_north = encodeJump(0, -1, 2);
    const int unranked = encodeJump(-8, 0, 1);
    fpga::CBType remapped = makeCrossbar(
        {unranked, encoded_west, encoded_north}, selected_local);
    const fpga::Coord north_anchor{5, -4};
    remapped.dst_by_src[encoded_north].front().delta = north_anchor;
    remapped.dst_by_src[encoded_west].front().delta = {0, -8};
    remapped.rebuildOutgoingSrcs();

    remapped.ensureDerivedMasks();
    const auto remapped_exits = remapped.sourceMask(fpga::CB_NODE_LOCAL, selected_local);
    seen.clear();
    require(!pnr::visitAllSourcesByAngle(remapped, {0, -8}, remapped_exits, record, running) &&
            seen == std::vector<int>{encoded_north, encoded_west, unranked},
            "remapped SRCs lost encoded priority or repeated an exhausted exit");
    require(remapped.dst_by_src.get(seen.front()).front().delta == north_anchor,
            "angle selection changed the SRC used to resolve its anchor");
}

// Exercise direct DST/LOCAL/JOINT masks with the caller's live availability.
// Used by the angle_priority executable.
// Verify that changing occupancy during a callback excludes newly blocked departures.
// Called by main().
// Each input kind and rejection condition uses a separate search with distinct live masks.
void testTypedAvailabilityMasks()
{
    constexpr int entry = 19;
    const int east = encodeJump(1, 0, 0);
    const int north = encodeJump(0, -1, 0);
    const int west = encodeJump(-1, 0, 0);
    const int unrelated = encodeJump(1, 0, 1);
    auto cb = makeCrossbar({east, north, west, unrelated}, entry);
    const NodeMask connected = bit(east) | bit(north) | bit(west);
    cb.dst_src[entry].nodes = connected;
    cb.local_src[entry].nodes = connected;
    cb.joint_src[entry].nodes = connected;
    cb.rebuildOutgoingSrcs();
    for (const auto type :
         {fpga::CB_NODE_DST, fpga::CB_NODE_LOCAL, fpga::CB_NODE_JOINT})
    {
        require(cb.sourceMask(type, entry) == connected,
                "typed source mask changed direct connectivity");
        auto available = connected;
        std::vector<int> seen;
        // Simulate a live dead end appearing during the first refused callback.
        // Called by the typed source mask test.
        const auto run = [&]
        {
            seen.clear();
            return pnr::visitAllSourcesByAngle(cb, {10, 0}, available, [&](int src)
            {
                seen.push_back(src);
                if (src == east)
                    available.clearBit(north);
                return false;
            }, [] { return false; });
        };
        require(!run() && seen == std::vector<int>{east, west},
                "live deadend did not yield to the opposite-angle exit");
        for (bool block_by_deadend : {false, true})
        {
            const auto occupied = block_by_deadend ? NodeMask{} : bit(east);
            const auto deadends = block_by_deadend ? bit(east) : NodeMask{};
            available = cb.sourceMask(type, entry) & ~(occupied | deadends);
            require(!run() && seen == std::vector<int>{north, west},
                    "blocked preferred angle hid a free alternative");
        }
        available = {};
        require(!run() && seen.empty(), "fully occupied source mask returned an exit");
    }
}

// Verify that a free single-bridge SRC competes by angle with a direct SRC.
// Used by the angle_priority executable for forward Tile-hop selection.
// Check one attempt per SRC and DST and independent paths on a fresh search.
// Called by the angle priority regression runner.
void testForwardBridgePriority()
{
    constexpr int arrival = 19;
    constexpr int west_joint = 23;
    constexpr int second_west_joint = 24;
    constexpr int reverse_only_joint = 25;
    constexpr int south_local = 26;
    constexpr int east_joint = 27;
    const int east = encodeJump(4, -4, 0);
    const int west = encodeJump(-4, 0, 4);
    const int south_west = encodeJump(-4, 4, 0);
    const int reverse_only = encodeJump(-2, 0, 0);
    auto cb = makeCrossbar({east, west, south_west, reverse_only}, arrival);
    cb.dst_src[arrival].nodes = bit(east);
    cb.dst_joint[arrival].nodes = bit(west_joint) | bit(second_west_joint) |
                                  bit(reverse_only_joint) | bit(east_joint);
    cb.joint_src[west_joint].nodes = bit(west);
    cb.joint_src[second_west_joint].nodes = bit(west);
    cb.joint_src[east_joint].nodes = bit(east);
    cb.src_joint[reverse_only].nodes = bit(reverse_only_joint);
    cb.dst_local[arrival].nodes = bit(south_local);
    cb.local_src[south_local].nodes = bit(south_west) | bit(east);
    cb.rebuildOutgoingSrcs();

    const int relay_joint = 9;
    const int relay_local = 12;
    const int direct_reverse_dst = 20;
    cb.dst_src[direct_reverse_dst].nodes = bit(south_west);
    cb.joint_joint[west_joint].nodes = bit(relay_joint);
    cb.joint_local[relay_joint].nodes = bit(relay_local);
    cb.local_joint[relay_local].nodes = bit(west_joint);
    cb.local_src[relay_local].nodes = bit(south_west);
    cb.rebuildOutgoingSrcs();

    using Choice = std::pair<int, std::vector<int>>;
    // Collect the selected SRCs and their exact internal paths in traversal order.
    // Called by each occupancy case in this test.
    // Each callback supplies one stack path whose node IDs must be copied for comparison.
    const auto collect = [&](NodeMask locals, NodeMask joints, NodeMask sources)
    {
        std::vector<Choice> choices;
        pnr::visitAllForwardTransit(cb, {-22, 6}, fpga::CB_NODE_DST, arrival, locals, joints, sources,
            [&](int src, const pnr::CrossbarPath *path)
            {
                auto &nodes = choices.emplace_back(src, std::vector<int>{}).second;
                for (auto *step = path; step; step = step->previous)
                    nodes.push_back(step->bridge.node);
                return false;
            }, [] { return false; });
        return choices;
    };

    require(collect({}, {}, {}) == std::vector<Choice>{
                {east, {}}, {west, {west_joint}}, {south_west, {south_local}}},
            "forward transit retried a rejected SRC or skipped a different exit");
    require(collect(bit(south_local), {}, bit(west)) == std::vector<Choice>{
                {east, {}}, {south_west, {relay_local, relay_joint, west_joint}}},
            "a fresh call failed to find the remaining LOCAL and JOINT chain");
    require(collect({}, bit(west_joint), {}) ==
                std::vector<Choice>{{east, {}}, {west, {second_west_joint}}, {south_west, {south_local}}},
            "an occupied JOINT hid a free path to the same westward SRC");
    require(collect(bit(south_local) | bit(relay_local), {}, bit(west)) ==
                std::vector<Choice>{{east, {}}},
            "an occupied SRC or leased LOCAL prevented the free direct fallback");

    std::vector<size_t> depths;
    const bool found = pnr::visitAllFastSearchDepths({1, 1}, {3, 2}, 100,
        [&](size_t limit, bool &cutoff)
        {
            depths.push_back(limit);
            cutoff = limit < 7;
            return !cutoff;
        }, [] { return false; });
    require(found && depths == std::vector<size_t>{3, 6, 9},
            "depth passes did not widen by 1.5 times the square distance");

    depths.clear();
    require(!pnr::visitAllFastSearchDepths({4, 4}, {4, 4}, 100,
                [&](size_t limit, bool &cutoff)
                {
                    depths.push_back(limit);
                    cutoff = true;
                    return false;
                }, [&] { return depths.size() == 2; }) &&
            depths == std::vector<size_t>{1, 2},
            "depth passes did not stop when their shared allowance ran out");

    depths.clear();
    pnr::visitAllFastSearchDepths({0, 0}, {2, 0}, 100,
        [&](size_t limit, bool &cutoff)
        {
            depths.push_back(limit);
            cutoff = true;
            return false;
        }, [] { return false; });
    require(depths.size() == 10 && depths.back() == 30,
            "the unconnected search exceeded ten depth passes");

    const auto reverse_masks = pnr::CrossbarTraversal::backwardMasks(cb);
    std::vector<Choice> reverse;
    pnr::visitAllBackwardTransit(cb, reverse_masks, nullptr, {22, -6}, south_west, {}, {},
        [&](int dst, const pnr::CrossbarPath *path)
        {
            auto &nodes = reverse.emplace_back(dst, std::vector<int>{}).second;
            for (auto *step = path; step; step = step->previous)
                nodes.push_back(step->bridge.node);
            return false;
        }, [] { return false; });
    require(reverse == std::vector<Choice>{
                {direct_reverse_dst, {}}, {arrival, {south_local}}},
            "reverse transit retried a rejected DST through another LOCAL");
    unsigned offers = 0;
    require(pnr::visitAllBackwardTransit(cb, reverse_masks, nullptr, {22, -6}, south_west,
                bit(south_local), {}, [&](int dst, const pnr::CrossbarPath *path)
        {
            ++offers;
            return dst == arrival && path && path->bridge.node == west_joint && path->depth == 3;
        }, [] { return false; }) && offers == 2,
            "a fresh reverse search lost the alternate LOCAL or repeated its rejected DST");
}

// Reject a JOINT reachable through two predecessors, then accept the remaining node.
// Called by main().
// Input and output searches use different Crossbar rows.
void testRejectedNodes()
{
    using namespace fpga;
    constexpr int dst = 48, local = 81, first = 30, second = 31, shared = 32, other = 33;
    const int src = encodeJump(1, 0, 0);
    auto cb = makeCrossbar({src}, dst);
    cb.dst_src[dst].nodes = {};
    cb.dst_joint[dst].nodes = cb.local_joint[local].nodes = bit(first) | bit(second);
    cb.joint_joint[first].nodes = bit(shared);
    cb.joint_joint[second].nodes = bit(shared) | bit(other);
    cb.joint_local[shared].nodes = cb.joint_local[other].nodes = bit(local);
    cb.joint_src[shared].nodes = cb.joint_src[other].nodes = bit(src);
    cb.rebuildOutgoingSrcs();
    for (auto direction : {pnr::LocalSearchDirection::input, pnr::LocalSearchDirection::output})
    {
        std::vector<int> offered;
        const bool found = pnr::visitAllLocalPinPaths(cb, direction, local,
            direction == pnr::LocalSearchDirection::input ? dst : src, {},
            [&](pnr::LocalPath path)
            {
                offered.push_back(path.joint);
                return path.joint == other;
            });
        require(found && offered == std::vector<int>{shared, other},
                "a refused JOINT was offered twice or blocked a different JOINT");
    }
    require(pnr::localInputPaths(cb, local, dst).size() == 3,
            "a rejection changed the list of physical paths");
}

// Compare each actual SRC with its expected position as the search runs.
// Called by testDensePriority() and testCompletePriorityOrderWithAndWithoutLoadedBuckets().
void checkForwardOrder(const fpga::CBType &type, fpga::Coord angle, const NodeMask &sources,
                       const std::vector<uint16_t> &expected)
{
    size_t index = 0;
    pnr::visitAllSourcesByAngle(type, angle, sources, [&](int src)
    {
        require(index < expected.size() && src == expected[index], "unexpected SRC in forward search");
        ++index;
        return false;
    }, [] { return false; });
    require(index == expected.size(), "forward search omitted a reachable SRC");
}

// Check length and lane priority for both the full and the LOCAL row.
// Called by main().
// Each heading and lane provides an independent ordering case.
void testDensePriority()
{
    std::vector<int> sources;
    std::vector<uint16_t> expected;
    for (int length : {1, 2, 4, 7})
        for (int lane = 0; lane < 16; ++lane)
        {
            const int src = encodeJump(length, 0, lane);
            sources.push_back(src);
            expected.push_back(static_cast<uint16_t>(src));
        }

    auto cb = makeCrossbar(sources, 0);
    // Length-four nodes keep their encoded rank without a resolved jump.
    // The zero-displacement source appears once after the directional buckets.
    for (int lane = 0; lane < 16; ++lane)
        cb.dst_by_src.values.erase(encodeJump(4, 0, lane));
    cb.local_src[0].nodes.setBit(0);
    expected.push_back(0);
    for (int local = 1; local < 256; ++local)
        cb.local_src[local] = cb.local_src[0];
    cb.rebuildOutgoingSrcs();
    const auto start = scalepnr::ElapsedClock::now();
    for (int x = -7; x <= 7; ++x)
        for (int y = -7; y <= 7; ++y)
        {
            checkForwardOrder(cb, {x, y}, cb.valid_src_nodes, expected);
            checkForwardOrder(cb, {x, y}, cb.local_src.get(17).nodes, expected);
        }

    std::printf("dense priority: %.3f ms\n",
                std::chrono::duration<double, std::milli>(
                    scalepnr::ElapsedClock::now() - start)
                    .count());
}


// Verify encoded SRC priority with complete, empty and partial physical offset tables.
// Called by main().
void testCompletePriorityOrderWithAndWithoutLoadedBuckets()
{
    std::mt19937 random(0x31415);
    for (int trial = 0; trial < 40; ++trial)
    {
        std::vector<int> sources;
        for (int i = 0; i < 64; ++i)
        {
            int dx = static_cast<int>(random() % 15) - 7;
            int dy = static_cast<int>(random() % 15) - 7;
            if (dx == 0 && dy == 0)
                dx = 1;
            int src = encodeJump(dx, dy, random() % 16);
            if (std::find(sources.begin(), sources.end(), src) == sources.end())
                sources.push_back(src);
        }

        fpga::CBType cb = makeCrossbar(sources, 7);
        const fpga::Coord target{20, 0};
        std::vector<uint16_t> expected;
        auto remaining = sources;
        while (!remaining.empty())
        {
            auto score = [](int src)
            {
                auto delta = encodedJumpDelta(src);
                return std::tuple{
                    std::atan2(std::abs(static_cast<long double>(delta.y)),
                               static_cast<long double>(delta.x)),
                    std::abs(delta.x) + std::abs(delta.y), delta.x, delta.y,
                    src & 0xf};
            };

            int next = *std::min_element(remaining.begin(), remaining.end(),
                                         [&](int a, int b)
                                         {
                                             return score(a) < score(b);
                                         });
            expected.push_back(static_cast<uint16_t>(next));
            std::erase(remaining, next);
        }

        checkForwardOrder(cb, target, cb.valid_src_nodes, expected);
        cb.priority_srcs_by_delta.clear();
        checkForwardOrder(cb, target, cb.valid_src_nodes, expected);
        for (size_t i = 0; i < expected.size(); i += 2)
        {
            int src = expected[i];
            cb.priority_srcs_by_delta[src & ~0xf].nodes.setBit(src);
        }

        checkForwardOrder(cb, target, cb.valid_src_nodes, expected);
    }
}

// Compare all SRC lanes and DST directions with the Crossbar order for every heading.
// Called by main().
// Masks alone cannot verify the callback sequence or detect duplicate visits.
void testOrderedDirections()
{
    fpga::CBType type;
    const NodeMask all = ~NodeMask{};
    pnr::DirectionMasks directions;
    NodeMask arrivals;
    for (int direction = 0; direction < 225; ++direction)
    {
        directions[direction].nodes.setBit(direction);
        arrivals.setBit(direction);
    }
    std::vector<int> actual, expected;
    for (int x = -7; x <= 7; ++x)
        for (int y = -7; y <= 7; ++y)
        {
            const fpga::Coord angle{x, y};
            const auto &buckets = fpga::CBType::angleOrder(angle);
            const auto record = [&](int node) { actual.push_back(node); return false; };
            const auto running = [] { return false; };
            actual.clear();
            expected.clear();
            for (const auto &bucket : buckets)
                for (int lane = 0; lane < 16; ++lane)
                    expected.push_back(bucket.first_src + lane);
            for (int src = 0; src < CB_MAX_NODES; ++src)
            {
                const auto delta = encodedJumpDelta(src);
                if (delta == fpga::Coord{0, 0} || delta.x == -8 || delta.y == -8)
                    expected.push_back(src);
            }
            require(!pnr::visitAllSourcesByAngle(type, angle, all, record, running) && actual == expected,
                    "forward search skipped, repeated or reordered an encoded SRC");
            actual.clear();
            expected.clear();
            const int zero = fpga::CBType::hopDirectionIndex({0, 0});
            if (!x && !y) expected.push_back(zero);
            for (const auto &bucket : buckets)
                expected.push_back(fpga::CBType::hopDirectionIndex({bucket.dx, bucket.dy}));
            if (x || y) expected.push_back(zero);
            require(!pnr::visitAllDestinationsByAngle(type, &directions, angle, arrivals, record, running) &&
                        actual == expected, "backward search changed the DST direction order");
        }
}

// Verify live lane removal and independent recursive searches for both Crossbar sizes.
// Called by main().
// The two searches use different size settings and change availability inside a callback.
void testForwardIterationAfterRejection()
{
    const int east = encodeJump(1, 0, 0), west = encodeJump(-1, 0, 0);
    auto type = makeCrossbar({east, east + 1, east + 15, west}, 1);
    for (int size : {0, 1})
    {
        type.size = size;
        NodeMask available = bit(east) | bit(east + 1) | bit(east + 15) | bit(west);
        std::vector<int> visited;
        const auto running = [] { return false; };
        // Reject the first lane, block a sibling and enter a different heading before resuming.
        // Called by visitAllSourcesByAngle() in the outer search.
        const auto resume = [&](int src)
        {
            visited.push_back(src);
            if (src == east)
            {
                available.clearBit(east + 1);
                require(pnr::visitAllSourcesByAngle(type, {-1, 0}, available,
                    [&](int nested) { return nested == west; }, running),
                    "nested search failed to reach the opposite SRC");
            }
            return src == east + 15;
        };
        require(pnr::visitAllSourcesByAngle(type, {1, 0}, available, resume, running) &&
                    visited == std::vector<int>{east, east + 15},
                "resumed search lost its lane, accepted a blocked SRC or continued after success");
        visited.clear();
        require(!pnr::visitAllSourcesByAngle(type, {1, 0}, available,
                    [&](int src) { visited.push_back(src); return false; },
                    [&] { return !visited.empty(); }) && visited == std::vector<int>{east},
                "a cancelled search offered a second lane");
    }
}

// Check overlapping buckets and live removals across the entire sparse DST mask.
// Called by main().
// Each DST belongs to a distinct word or lane whose callback order must be checked.
void testSparseDestinations()
{
    fpga::CBType type;
    pnr::DirectionMasks directions;
    NodeMask available;
    for (int dst : {5, 7, 145, 3075, 4095})
        available.setBit(dst);
    auto &east = directions[fpga::CBType::hopDirectionIndex({1, 0})].nodes;
    auto &west = directions[fpga::CBType::hopDirectionIndex({-1, 0})].nodes;
    east.setBit(5);
    east.setBit(7);
    east.setBit(3075);
    west.setBit(5);
    west.setBit(145);
    west.setBit(4095);
    std::vector<int> visited;
    // Clear a later lane in this word and the only candidate in a different word.
    // Called by visitAllDestinationsByAngle() in testSparseDestinations().
    const auto visit = [&](int dst)
    {
        visited.push_back(dst);
        if (dst == 5)
        {
            available.clearBit(7);
            available.clearBit(145);
        }
        return false;
    };
    require(!pnr::visitAllDestinationsByAngle(type, &directions, {1, 0}, available, visit,
                [] { return false; }) && visited == std::vector<int>{5, 3075, 4095},
            "a cleared or overlapping DST was offered again, or a high DST was lost");
}

// Check direct SRC priority, live occupancy and the handoff to visitAllForwardRelays().
// Called by main().
void testForwardNodeOrder()
{
    const int east = encodeJump(1, 0, 0), west = encodeJump(-1, 0, 0);
    const int dst = 1, joint = 3, local = 4;
    fpga::CBType type;
    type.dst_src[dst].nodes = bit(east) | bit(east + 1) | bit(east + 2) | bit(west);
    type.dst_joint[dst].nodes = type.src_joint[east].nodes = bit(joint);
    type.dst_local[dst].nodes = bit(local);
    fpga::Tile tile;
    tile.cb_type = &type;
    using Node = std::pair<fpga::CBNodeNameType, int>;
    std::vector<Node> seen;
    // Block the next lane during a rejected departure and accept the first LOCAL.
    // Called by visitAllForwardJoinNodes() and visitAllForwardRelays() below.
    const auto follow = [&](fpga::CBNodeNameType kind, int node)
    {
        seen.emplace_back(kind, node);
        if (kind == fpga::CB_NODE_SRC && node == east)
            tile.cb.src_busy.nodes.setBit(east + 1);
        return kind == fpga::CB_NODE_LOCAL;
    };
    const auto running = [] { return false; };
    const pnr::LocalSearchNode arrival{&tile, fpga::CB_NODE_DST, dst};
    require(pnr::visitAllForwardJoinNodes(arrival, {1, 0}, follow, running) &&
                seen == std::vector<Node>{{fpga::CB_NODE_SRC, east}, {fpga::CB_NODE_SRC, east + 2},
                                          {fpga::CB_NODE_SRC, west}, {fpga::CB_NODE_JOINT, joint},
                                          {fpga::CB_NODE_LOCAL, local}},
            "typed search lost SRC priority, visited a busy lane or reordered internal nodes");
    seen.clear();
    require(!pnr::visitAllForwardJoinNodes(arrival, {1, 0}, follow, [&] { return !seen.empty(); }) &&
                seen == std::vector<Node>{{fpga::CB_NODE_SRC, east}},
            "a cancelled departure continued into another SRC or local search");
    seen.clear();
    require(!pnr::visitAllForwardJoinNodes({&tile, fpga::CB_NODE_SRC, east}, {1, 0}, follow, running) &&
                seen == std::vector<Node>{{fpga::CB_NODE_JOINT, joint}},
            "starting at a SRC lost the outgoing JOINT");
}

// Check the explicit five-Tile limit and the configured default limit in both directions.
// Called by main().
static void testResolvedJumpOvershoot()
{
    const fpga::Coord target{32, 90};
    require(pnr::jumpOvershootsTarget({26, 88}, {50, 88}, target, 5),
            "forward search would consider the 24-tile overshooting jump");
    require(!pnr::jumpOvershootsTarget({26, 88}, {32, 92}, target, 5),
            "shorter departure toward the same target was rejected");
    require(!pnr::jumpOvershootsTarget({26, 88}, {37, 95}, target, 5),
            "five tiles beyond the target must be allowed");
    require(pnr::jumpOvershootsTarget({26, 88}, {37, 96}, target, 5),
            "one excessive axis must reject a diagonal jump");
    require(pnr::jumpOvershootsTarget({32, 90}, {20, 88}, {26, 88}, 5),
            "reverse search accepted a jump six tiles beyond its target");
    require(pnr::jumpOvershootsTarget({26, 88}, {20, 89}, target, 5),
            "forward search accepted a six-Tile jump away from the target");
    require(!pnr::jumpOvershootsTarget({26, 88}, {21, 90}, target, 5),
            "a five-Tile retreat was rejected");
    require(pnr::jumpOvershootsTarget({26, 90}, {29, 96}, target, 5),
            "a long jump away from an aligned axis was accepted");
    require(!pnr::jumpOvershootsTarget({26, 88}, {50, 88}, {-1, -1}),
            "a trace without a target must allow its ordinary exits");
    const auto edge = target + fpga::Coord{pnr::default_route_overshoot_tiles, pnr::default_route_overshoot_tiles};
    require(!pnr::jumpOvershootsTarget({26, 88}, edge, target) &&
            pnr::jumpOvershootsTarget({26, 88}, edge + fpga::Coord{0, 1}, target),
            "the default allowance must apply independently on each axis");
}

// Verify that a sole incoming offset returns every SRC in its loaded mask.
// Called by main().
static void testSingleIncomingDirection()
{
    static fpga::CBType type;
    static fpga::Tile source;
    source.coord = {4, 3};
    source.cb_type = &type;
    const std::array jumps{
        fpga::CBType::ResolvedJump{.delta = {0, -1}, .node = 20},
        fpga::CBType::ResolvedJump{.delta = {0, -1}, .node = 21}};
    const pnr::BackwardIncoming incoming{
        .jumps = jumps, .arrival = {4, 4},
        .tile_at = [](fpga::Device *, fpga::Coord at) { return at == source.coord ? &source : nullptr; }};
    std::vector<int> lanes;
    const bool found = pnr::visitAllIncomingJumpsByAngle(incoming, {0, 1}, [&](const auto &candidate, auto)
    {
        require(candidate.tile == &source && candidate.route_jump == candidate.src,
                "incoming search lost the exact source");
        lanes.push_back(candidate.src);
        return false;
    }, [] { return false; });
    require(!found && lanes == std::vector<int>{20, 21},
            "reverse search lost or repeated a lane pointing away from the target");
}

// Check physical offset ranking across multiple loaded reverse JUMPs.
// Called by main().
// Each source Tile represents a separate JUMP whose SRC must be returned in order.
static void testLoadedIncomingAngleOrder()
{
    constexpr fpga::Coord arrival{5, 5};
    const std::array jumps{
        fpga::CBType::ResolvedJump{.delta = {-2, 0}, .node = 5},
        fpga::CBType::ResolvedJump{.delta = {0, -1}, .node = 9},
        fpga::CBType::ResolvedJump{.delta = {-1, 0}, .node = 100}};
    static fpga::CBType type;
    static std::array<fpga::Tile, 3> sources;
    for (size_t at = 0; at < jumps.size(); ++at)
    {
        sources[at].coord = arrival + jumps[at].delta;
        sources[at].cb_type = &type;
    }
    const pnr::BackwardIncoming incoming{
        .jumps = jumps, .arrival = arrival, .tile_at = [](fpga::Device *, fpga::Coord at) -> fpga::Tile *
        {
            const auto match = std::ranges::find(sources, at, &fpga::Tile::coord);
            return match == sources.end() ? nullptr : &*match;
        }};
    std::vector<int> seen;
    bool cancelled = false;
    const auto stopped = [&] { return cancelled; };
    // Reject all direct departures and accept the second bridged callback.
    // Called by visitAllIncomingJumpsByAngle() with a nested search at a different angle.
    const auto accept = [&](const pnr::BackwardResolveSource &source, pnr::CrossbarTransit pass)
    {
        const bool direct = pass == pnr::CrossbarTransit::direct;
        seen.push_back(direct ? source.src : -source.src);
        if (direct && source.src == 100)
        {
            require(pnr::visitAllIncomingJumpsByAngle(incoming, {0, -1}, [&](const auto &nested, auto)
            {
                seen.push_back(nested.src);
                return true;
            }, stopped), "nested search did not propagate acceptance");
            require(source.src == 100, "nested search overwrote the active source");
        }
        return !direct && source.src == 5;
    };
    require(pnr::visitAllIncomingJumpsByAngle(incoming, {-6, 0}, accept, stopped, pnr::CrossbarTransit::all) &&
            seen == std::vector<int>{100, 9, 5, 9, -100, -5},
            "nested search lost the original heading, phase or continuation");
    seen.clear();
    require(!pnr::visitAllIncomingJumpsByAngle(incoming, {-6, 0}, [&](const auto &source, auto)
    {
        seen.push_back(source.src);
        cancelled = true;
        return false;
    }, stopped, pnr::CrossbarTransit::all) && seen == std::vector<int>{100},
            "cancellation allowed another incoming JUMP or transit phase");
}

} // namespace

// Run the angle priority and live callback regressions.
// Called by the fpga.angle_priority CTest entry.
int main()
{
    try
    {
        testNodeSpecificPriorityExcludesUnreachableSources();
        testTypedAvailabilityMasks();
        testOrderedDirections();
        testForwardIterationAfterRejection();
        testSparseDestinations();
        testForwardNodeOrder();
        testForwardBridgePriority();
        testRejectedNodes();
        testDensePriority();
        testCompletePriorityOrderWithAndWithoutLoadedBuckets();
        testResolvedJumpOvershoot();
        testSingleIncomingDirection();
        testLoadedIncomingAngleOrder();
    }

    catch (const TestFailure &failure)
    {
        std::fprintf(stderr, "angle_priority failed: %s\n",
                     failure.message.c_str());
        return 1;
    }

    catch (const std::exception &error)
    {
        std::fprintf(stderr, "angle_priority exception: %s\n", error.what());
        return 1;
    }

    return 0;
}
