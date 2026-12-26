#include "ElapsedClock.h"
#include "FastSearch.h"
#include "Crossbar.h"
#include "RouteEndpoints.h"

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

// Legacy iterate-only reference helpers; orderedSrcNodes tests below stay
// active.
#if 0
int scaledAxis(int value, int max_abs)
{
    if (value == 0 || max_abs == 0) {
        return 0;
    }

    int scaled = (std::abs(value) * 7 + max_abs / 2) / max_abs;
    return value < 0 ? -std::max(1, scaled) : std::max(1, scaled);
}

fpga::Coord targetBucket(fpga::Coord diff)
{
    int max_abs = std::max(std::abs(diff.x), std::abs(diff.y));
    return {scaledAxis(diff.x, max_abs), scaledAxis(diff.y, max_abs)};
}

int expectedFirst(const std::vector<int>& sources, fpga::Coord from, fpga::Coord to)
{
    fpga::Coord target = targetBucket(to - from);
    int selected = -1;
    long double selected_angle = 0;
    int selected_length = 0;
    for (int src : sources) {
        fpga::Coord delta = encodedJumpDelta(src);
        long double cross = std::abs(static_cast<long double>(delta.x * target.y - delta.y * target.x));
        long double dot = static_cast<long double>(delta.x * target.x + delta.y * target.y);
        long double angle = std::atan2(cross, dot);
        int length = std::abs(delta.x) + std::abs(delta.y);
        if (selected < 0 || angle < selected_angle
            || (angle == selected_angle && length < selected_length)
            || (angle == selected_angle && length == selected_length && (src & 0xf) < (selected & 0xf))
            || (angle == selected_angle && length == selected_length
                && (src & 0xf) == (selected & 0xf) && src < selected)) {
            selected = src;
            selected_angle = angle;
            selected_length = length;
        }

    }

    return selected;
}

#endif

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

// Legacy iterate-only tests; routing now calls orderedSrcNodes directly.
#if 0
void setResolvedDelta(fpga::CBType& cb, int src, fpga::Coord delta)
{
    auto& entries = cb.dst_by_src[src];
    require(!entries.empty(), "test source has no resolved jump entry");
    for (auto& entry : entries) {
        entry.delta = delta;
    }

    cb.rebuildOutgoingSrcs();
}

void testLoadedDeltaOverridesEncodedShape()
{
    constexpr int local = 4;
    int encoded_diagonal_loaded_north = encodeJump(2, -2, 0);
    int encoded_east_loaded_east = encodeJump(1, 0, 0);
    std::vector<int> sources{encoded_diagonal_loaded_north, encoded_east_loaded_east};
    fpga::CBType cb = makeCrossbar(sources, local);
    setResolvedDelta(cb, encoded_diagonal_loaded_north, {0, -1});
    setResolvedDelta(cb, encoded_east_loaded_east, {1, 0});

    fpga::CBState state{};
    state.type = &cb;
    int first = state.iterate(false, local, {0, 20}, {30, 10}, -1);
    require(first == encoded_east_loaded_east,
        std::format("loaded-delta priority did not override encoded source shape: actual={}, expected={}",
            first, encoded_east_loaded_east));
}

void testAngleBeforeWrongDirection()
{
    constexpr int local = 5;
    std::vector<int> sources{
        encodeJump(-1, -1, 0),
        encodeJump(1, 1, 0),
        encodeJump(-1, 0, 0),
        encodeJump(0, -1, 0),
    };

    fpga::CBType cb = makeCrossbar(sources, local);
    fpga::CBState state{};
    state.type = &cb;

    int first = state.iterate(false, local, {10, 10}, {0, 0}, -1);
    require(first == encodeJump(-1, -1, 0),
        std::format("exact target angle was not first: actual={}, expected={}",
            first, encodeJump(-1, -1, 0)));
}

void testShortBeforeLongForSameAngle()
{
    constexpr int local = 7;
    std::vector<int> sources{
        encodeJump(-7, -7, 0),
        encodeJump(-1, -1, 0),
        encodeJump(-3, -3, 0),
    };

    fpga::CBType cb = makeCrossbar(sources, local);
    fpga::CBState state{};
    state.type = &cb;

    int first = state.iterate(false, local, {20, 20}, {0, 0}, -1);
    int second = state.iterate(false, local, {20, 20}, {0, 0}, first);
    int third = state.iterate(false, local, {20, 20}, {0, 0}, second);
    require(first == encodeJump(-1, -1, 0), "short exact-angle line was not first");
    require(second == encodeJump(-3, -3, 0), "medium exact-angle line was not second");
    require(third == encodeJump(-7, -7, 0), "long exact-angle line was not third");
}

void testLongCorrectAngleBeforeShortWrongAngle()
{
    constexpr int local = 8;
    int short_south = encodeJump(0, 1, 0);
    int long_west = encodeJump(-5, 0, 0);
    std::vector<int> sources{short_south, long_west};
    fpga::CBType cb = makeCrossbar(sources, local);
    setResolvedDelta(cb, short_south, {0, 1});
    setResolvedDelta(cb, long_west, {-5, 0});

    fpga::CBState state{};
    state.type = &cb;
    int first = state.iterate(false, local, {81, 85}, {0, 109}, -1);
    require(first == long_west,
        std::format("long line with better angle lost to short wrong-angle line: actual={}, expected={}",
            first, long_west));
}

void testForwardDirectionBeforeOppositeAngle()
{
    constexpr int local = 12;
    int east = encodeJump(1, 0, 0);
    int north = encodeJump(0, -1, 0);
    std::vector<int> sources{east, north};
    fpga::CBType cb = makeCrossbar(sources, local);

    fpga::CBState state{};
    state.type = &cb;
    int first = state.iterate(false, local, {49, 64}, {4, 23}, -1);
    require(first == north,
        std::format("forward north source lost to opposite east source: actual={}, expected={}",
            first, north));
}

void testMostlyWestTargetPrefersWestBeforeNorth()
{
    constexpr int local = 13;
    int west = encodeJump(-1, 0, 2);
    int north_short = encodeJump(0, -1, 0);
    int north_long = encodeJump(0, -6, 1);
    int east = encodeJump(1, 0, 0);
    int south = encodeJump(0, 6, 0);
    std::vector<int> sources{north_short, north_long, west, east, south};
    fpga::CBType cb = makeCrossbar(sources, local);
    fpga::CBState state{};
    state.type = &cb;

    // Regression for the real failed fanout geometry: (-10,-2) is almost west,
    // so an octant-based implementation must not exhaust north before west.
    int first = state.iterate(false, local, {132, 117}, {122, 115}, -1);
    int second = state.iterate(false, local, {132, 117}, {122, 115}, first);
    int third = state.iterate(false, local, {132, 117}, {122, 115}, second);
    int fourth = state.iterate(false, local, {132, 117}, {122, 115}, third);
    int fifth = state.iterate(false, local, {132, 117}, {122, 115}, fourth);
    require(first == west,
        std::format("mostly-west target selected wrong first jump: actual={}, expected={}", first, west));
    require(second == north_short, "short north line was not second after the west line");
    require(third == north_long, "long north line did not follow its shorter equal-angle line");
    require(fourth == south, "south line was not ordered before the opposite east line");
    require(fifth == east, "opposite east line was not last");
}

void testBusyAndDeadendAreSkipped()
{
    constexpr int local = 9;
    int best = encodeJump(1, 0, 0);
    int next = encodeJump(2, 0, 0);
    int dead = encodeJump(3, 0, 0);
    std::vector<int> sources{dead, best, next};
    fpga::CBType cb = makeCrossbar(sources, local);
    fpga::CBState state{};
    state.type = &cb;
    state.src_busy.nodes |= bit(best);
    state.src_deadend.nodes |= bit(dead);

    int first = state.iterate(false, local, {0, 0}, {10, 0}, -1);
    require(first == next,
        std::format("busy/deadend source was not skipped: actual={}, expected={}", first, next));
}

#endif

// Check angle order against reachable SRCs and deliberately remapped anchors.
// Used by the angle_priority executable.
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

    const std::vector<uint16_t> &ordered = pnr::RouteEndpoints::orderedSrcNodes(
        cb, fpga::CB_NODE_LOCAL, selected_local, fpga::Coord{-20, 0});
    // Check: the hot-path cache preserves angle/length ordering while omitting
    // a globally valid source that cannot be reached from this local node.
    require(ordered.size() == 2 && ordered[0] == west_short &&
                ordered[1] == west_long,
            "node-specific priority included an unreachable source or lost "
            "short-line order");
    require(std::find(ordered.begin(), ordered.end(),
                      exact_north_but_unreachable) == ordered.end(),
            "node-specific priority retained another local node's source");
    cb.ensureDerivedMasks();
    const auto exits = cb.sourceMask(fpga::CB_NODE_LOCAL, selected_local);
    std::vector<int> seen;
    const auto record = [&](int src) { seen.push_back(src); return false; };
    const auto running = [] { return false; };
    require(!pnr::fastForwardSearch(cb, {-20, 0}, exits, record, running) &&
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
    require(!pnr::fastForwardSearch(remapped, {0, -8}, remapped_exits, record, running) &&
            seen == std::vector<int>{encoded_north, encoded_west, unranked},
            "remapped SRCs lost encoded priority or repeated an exhausted exit");
    require(remapped.dst_by_src.get(seen.front()).front().delta == north_anchor,
            "angle selection changed the SRC used to resolve its anchor");
}
// Verify angle order for reachable and remapped physical departures.
// Called by main().

// Former iterate-only mask test.
#if 0
void testRandomMasks()
{
    constexpr int local = 11;
    std::mt19937 rng(0x51a1e5u);
    std::uniform_int_distribution<int> coord_dist(-40, 40);
    std::uniform_int_distribution<int> lane_dist(0, 15);
    std::uniform_int_distribution<int> count_dist(8, 48);

    for (int case_index = 0; case_index < 100; ++case_index) {
        fpga::Coord from{coord_dist(rng), coord_dist(rng)};
        fpga::Coord to{coord_dist(rng), coord_dist(rng)};
        if (from.x == to.x && from.y == to.y) {
            to.x += 13;
        }

        fpga::Coord target = targetBucket(to - from);
        std::vector<int> sources;
        sources.push_back(encodeJump(target.x == 0 ? 0 : (target.x < 0 ? -1 : 1),
                                     target.y == 0 ? 0 : (target.y < 0 ? -1 : 1),
                                     lane_dist(rng)));
        int count = count_dist(rng);
        for (int i = 0; i < count; ++i) {
            int dx = (coord_dist(rng) % 15);
            int dy = (coord_dist(rng) % 15);
            if (dx < -7) {
                dx += 15;
            }

            if (dx > 7) {
                dx -= 15;
            }

            if (dy < -7) {
                dy += 15;
            }

            if (dy > 7) {
                dy -= 15;
            }

            if (dx == 0 && dy == 0) {
                dx = target.x == 0 ? 1 : (target.x < 0 ? -1 : 1);
            }

            sources.push_back(encodeJump(dx, dy, lane_dist(rng)));
        }

        fpga::CBType cb = makeCrossbar(sources, local);
        fpga::CBState state{};
        state.type = &cb;
        int expected = expectedFirst(sources, from, to);
        int actual = state.iterate(false, local, from, to, -1);
        require(actual == expected,
            std::format("random priority mismatch case={}, actual={}, expected={}",
                case_index, actual, expected));
    }

}

#endif

// Exercise direct DST/LOCAL/JOINT masks with the caller's live availability.
// Used by the angle_priority executable.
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
        const auto run = [&]
        {
            seen.clear();
            return pnr::fastForwardSearch(cb, {10, 0}, available, [&](int src)
            {
                seen.push_back(src);
                if (src == east)
                    available.clearBit(north);
                return false;
            }, [] { return false; });
        };
        // Simulate a live dead end appearing during the first refused callback.
        // Called by the typed source mask test.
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
// Verify that changing occupancy during a callback excludes newly blocked departures.
// Called by main().
// Each input kind and rejection condition uses a separate search with distinct live masks.

// Verify that a free single-bridge SRC competes by angle with a direct SRC.
// Used by the angle_priority executable for forward Tile-hop selection.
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
    const auto collect = [&](NodeMask locals, NodeMask joints, NodeMask sources)
    {
        std::vector<Choice> choices;
        pnr::fastSearch(cb, {-22, 6}, fpga::CB_NODE_DST, arrival, locals, joints, sources,
            [&](int src, const pnr::CrossbarPath *path)
            {
                auto &nodes = choices.emplace_back(src, std::vector<int>{}).second;
                for (auto *step = path; step; step = step->previous)
                    nodes.push_back(step->bridge.node);
                return false;
            }, [] { return false; });
        return choices;
    };
    // Collect the selected SRCs and their exact internal paths in traversal order.
    // Called by each occupancy case in this test.
    // Each callback supplies one stack path whose node IDs must be copied for comparison.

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
    const bool found = pnr::iterativeFastSearch({1, 1}, {3, 2}, 100,
        [&](size_t limit, bool &cutoff)
        {
            depths.push_back(limit);
            cutoff = limit < 7;
            return !cutoff;
        }, [] { return false; });
    require(found && depths == std::vector<size_t>{3, 6, 9},
            "depth passes did not widen by 1.5 times the square distance");

    depths.clear();
    require(!pnr::iterativeFastSearch({4, 4}, {4, 4}, 100,
                [&](size_t limit, bool &cutoff)
                {
                    depths.push_back(limit);
                    cutoff = true;
                    return false;
                }, [&] { return depths.size() == 2; }) &&
            depths == std::vector<size_t>{1, 2},
            "depth passes did not stop when their shared allowance ran out");

    depths.clear();
    pnr::iterativeFastSearch({0, 0}, {2, 0}, 100,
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
    pnr::visitBackwardTransit(cb, reverse_masks, nullptr, {22, -6}, south_west, {}, {},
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
    require(pnr::visitBackwardTransit(cb, reverse_masks, nullptr, {22, -6}, south_west,
                bit(south_local), {}, [&](int dst, const pnr::CrossbarPath *path)
        {
            ++offers;
            return dst == arrival && path && path->bridge.node == west_joint && path->depth == 3;
        }, [] { return false; }) && offers == 2,
            "a fresh reverse search lost the alternate LOCAL or repeated its rejected DST");
}
// Check one attempt per SRC and DST and independent paths on a fresh search.
// Called by the angle priority regression runner.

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
        const bool found = pnr::localSearch(cb, direction, local,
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
// Reject a JOINT reachable through two predecessors, then accept the remaining node.
// Called by main().
// Input and output searches use different Crossbar rows.

// Check that dense SRC masks keep length and lane priority.
// Used by the angle_priority executable.
// Each target direction and lane supplies an independent ordering case.
void testDenseColdPriority()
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
            const auto &ordered = pnr::RouteEndpoints::orderedSrcNodes(cb, {x, y});
            require(
                ordered == expected,
                "dense cold priority lost lanes, fallback order, or a source");
            require(
                pnr::RouteEndpoints::orderedSrcNodes(cb, fpga::CB_NODE_LOCAL, 17,
                                              {x, y}) == expected,
                "node-specific priority differs from the reachable full order");
        }

    std::printf("dense cold priority: %.3f ms\n",
                std::chrono::duration<double, std::milli>(
                    scalepnr::ElapsedClock::now() - start)
                    .count());
}

// Compare the full SRC order across loaded, empty and partial offset tables.
// Used by the angle_priority executable.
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

        // Loading physical priorities leaves the encoded angle order intact.
        require(
            pnr::RouteEndpoints::orderedSrcNodes(cb, target) == expected,
            "loaded priority order changed when skipping the empty fallback");
        cb.priority_srcs_by_delta.clear();
        cb.ordered_srcs_by_target.clear();
        // An empty physical priority table preserves exactly the same order.
        require(pnr::RouteEndpoints::orderedSrcNodes(cb, target) == expected,
                "numeric fallback omitted or reordered source bits");
        cb.ordered_srcs_by_target.clear();
        for (size_t i = 0; i < expected.size(); i += 2)
        {
            int src = expected[i];
            cb.priority_srcs_by_delta[src & ~0xf].nodes.setBit(src);
        }

        require(
            pnr::RouteEndpoints::orderedSrcNodes(cb, target) == expected,
            "partially loaded priority masks affected the encoded order");
    }

}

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
            require(!pnr::fastForwardSearch(type, angle, all, record, running) && actual == expected,
                    "forward search skipped, repeated or reordered an encoded SRC");
            actual.clear();
            expected.clear();
            const int zero = fpga::CBType::hopDirectionIndex({0, 0});
            if (!x && !y) expected.push_back(zero);
            for (const auto &bucket : buckets)
                expected.push_back(fpga::CBType::hopDirectionIndex({bucket.dx, bucket.dy}));
            if (x || y) expected.push_back(zero);
            require(!pnr::fastBackwardSearch(type, &directions, angle, arrivals, record, running) &&
                        actual == expected, "backward search changed the DST direction order");
        }
}
// Compare all SRC lanes and DST directions with the Crossbar order for every heading.
// Called by main().
// Masks alone cannot verify the callback sequence or detect duplicate visits.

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
        const auto resume = [&](int src)
        {
            visited.push_back(src);
            if (src == east)
            {
                available.clearBit(east + 1);
                require(pnr::fastForwardSearch(type, {-1, 0}, available,
                    [&](int nested) { return nested == west; }, running),
                    "nested search failed to reach the opposite SRC");
            }
            return src == east + 15;
        };
        // Reject the first lane, block a sibling and enter a different heading before resuming.
        // Called by fastForwardSearch() in the outer search.
        require(pnr::fastForwardSearch(type, {1, 0}, available, resume, running) &&
                    visited == std::vector<int>{east, east + 15},
                "resumed search lost its lane, accepted a blocked SRC or continued after success");
        visited.clear();
        require(!pnr::fastForwardSearch(type, {1, 0}, available,
                    [&](int src) { visited.push_back(src); return false; },
                    [&] { return !visited.empty(); }) && visited == std::vector<int>{east},
                "a cancelled search offered a second lane");
    }
}
// Verify live lane removal and independent recursive searches for both Crossbar sizes.
// Called by main().
// The two searches use different size settings and change availability inside a callback.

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
    const auto follow = [&](fpga::CBNodeNameType kind, int node)
    {
        seen.emplace_back(kind, node);
        if (kind == fpga::CB_NODE_SRC && node == east)
            tile.cb.src_busy.nodes.setBit(east + 1);
        return kind == fpga::CB_NODE_LOCAL;
    };
    // Block the next lane during a rejected departure and accept the first LOCAL.
    // Called by fastForwardSearch() and localSearch() below.
    const auto running = [] { return false; };
    const pnr::LocalSearchNode arrival{&tile, fpga::CB_NODE_DST, dst};
    require(pnr::fastForwardSearch(arrival, {1, 0}, follow, running) &&
                seen == std::vector<Node>{{fpga::CB_NODE_SRC, east}, {fpga::CB_NODE_SRC, east + 2},
                                          {fpga::CB_NODE_SRC, west}, {fpga::CB_NODE_JOINT, joint},
                                          {fpga::CB_NODE_LOCAL, local}},
            "typed search lost SRC priority, visited a busy lane or reordered internal nodes");
    seen.clear();
    require(!pnr::fastForwardSearch(arrival, {1, 0}, follow, [&] { return !seen.empty(); }) &&
                seen == std::vector<Node>{{fpga::CB_NODE_SRC, east}},
            "a cancelled departure continued into another SRC or local search");
    seen.clear();
    require(!pnr::fastForwardSearch({&tile, fpga::CB_NODE_SRC, east}, {1, 0}, follow, running) &&
                seen == std::vector<Node>{{fpga::CB_NODE_JOINT, joint}},
            "starting at a SRC lost the outgoing JOINT");
}
// Check direct SRC priority, live occupancy and the handoff to localSearch().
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
// Check the explicit five-Tile limit and the configured default limit in both directions.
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
    const bool found = pnr::fastBackwardSearch(incoming, {0, 1}, [&](const auto &candidate, auto)
    {
        require(candidate.tile == &source && candidate.route_jump == candidate.src,
                "incoming search lost the exact source");
        lanes.push_back(candidate.src);
        return false;
    }, [] { return false; });
    require(!found && lanes == std::vector<int>{20, 21},
            "reverse search lost or repeated a lane pointing away from the target");
}
// Verify that a sole incoming offset returns every SRC in its loaded mask.
// Called by main().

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
    const auto accept = [&](const pnr::BackwardResolveSource &source, pnr::CrossbarTransit pass)
    {
        const bool direct = pass == pnr::CrossbarTransit::direct;
        seen.push_back(direct ? source.src : -source.src);
        if (direct && source.src == 100)
        {
            require(pnr::fastBackwardSearch(incoming, {0, -1}, [&](const auto &nested, auto)
            {
                seen.push_back(nested.src);
                return true;
            }, stopped), "nested search did not propagate acceptance");
            require(source.src == 100, "nested search overwrote the active source");
        }
        return !direct && source.src == 5;
    };
    // Reject all direct departures and accept the second bridged callback.
    // Called by fastBackwardSearch() with a nested search at a different angle.
    require(pnr::fastBackwardSearch(incoming, {-6, 0}, accept, stopped, pnr::CrossbarTransit::all) &&
            seen == std::vector<int>{100, 9, 5, 9, -100, -5},
            "nested search lost the original heading, phase or continuation");
    seen.clear();
    require(!pnr::fastBackwardSearch(incoming, {-6, 0}, [&](const auto &source, auto)
    {
        seen.push_back(source.src);
        cancelled = true;
        return false;
    }, stopped, pnr::CrossbarTransit::all) && seen == std::vector<int>{100},
            "cancellation allowed another incoming JUMP or transit phase");
}
// Check physical offset ranking across multiple loaded reverse JUMPs.
// Called by main().
// Each source Tile represents a separate JUMP whose SRC must be returned in order.

} // namespace

int main()
{
    try
    {
        // testAngleBeforeWrongDirection();
        // testLoadedDeltaOverridesEncodedShape();
        // testShortBeforeLongForSameAngle();
        // testLongCorrectAngleBeforeShortWrongAngle();
        // testForwardDirectionBeforeOppositeAngle();
        // testMostlyWestTargetPrefersWestBeforeNorth();
        // testBusyAndDeadendAreSkipped();
        testNodeSpecificPriorityExcludesUnreachableSources();
        // testRandomMasks();
        testTypedAvailabilityMasks();
        testOrderedDirections();
        testForwardIterationAfterRejection();
        testForwardNodeOrder();
        testForwardBridgePriority();
        testRejectedNodes();
        testDenseColdPriority();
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
// Run the angle priority and live callback regressions.
// Called by the fpga.angle_priority CTest entry.
