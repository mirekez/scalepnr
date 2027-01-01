#include "Mesh.h"

namespace routing_engines
{

// Prefer the exact Takeoff without walking a deep irrelevant typed branch.
// Called by case46() as an angle-order control.
// Each LOCAL-to-LOCAL arc extends a distinct part of the decoy.
static void checkDeepReachability()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, relay{5, 4}, sink{8, 4};
    const auto accepted = mesh.line({source, relay, sink});
    constexpr std::array dead_end{
        Coord{1, 4}, Coord{0, 4}, Coord{0, 5},
        Coord{1, 5}, Coord{2, 5}, Coord{2, 6},
        Coord{1, 6}, Coord{0, 6}, Coord{0, 7}};
    constexpr int first_local = 1000, last_local = 1975, decoy_dst = 90;
    mesh.jump(source, dead_end.front(), output_local, decoy_dst, 1, true);
    for (size_t i = 0; i < dead_end.size(); ++i)
    {
        const Coord at = dead_end[i];
        mesh.arc(at, CB_NODE_DST, decoy_dst, CB_NODE_LOCAL, first_local);
        for (int local = first_local; local < last_local; ++local)
            mesh.arc(at, CB_NODE_LOCAL, local, CB_NODE_LOCAL, local + 1);
        if (i + 1 < dead_end.size())
            mesh.jump(at, dead_end[i + 1], last_local, decoy_dst, 1, true);
    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, source, index, {}, {},
        nullptr, nullptr, 128, {}, Engine::trace_backward, {}, {&fixed, 1});
    const auto expansions = work(Engine::forward_join) - before;
    require(result.success && expansions > 0 && expansions < 32,
            "the exact Takeoff did not finish before the deep decoy: " +
                std::to_string(expansions) + " forward expansions");
    expectPath(result.fragments, accepted);
    mesh.audit();
}

// Check that fixed Takeoff tries the SRC pointing directly to the traced DST before a detour.
// Called by case46() to isolate forward RouteEndpoints from the backward anchor selection.
// The decoy requires sequential LOCAL arcs to consume the small state allowance in numeric order.
static void checkDirectionPriority()
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{2, 4}, detour{2, 5}, anchor{4, 4};
    constexpr int detour_dst = 90;
    constexpr size_t state_limit = 12;
    const auto direct = mesh.jump(driver, anchor, output_local, anchor_node, 1, true);
    const auto decoy = mesh.jump(driver, detour, output_local, detour_dst, 1, true);
    require(decoy.jump < direct.jump, "the detour must precede the direct SRC in numeric order");
    mesh.arc(detour, CB_NODE_DST, detour_dst, CB_NODE_LOCAL, 100);
    for (int local = 100; local < 100 + static_cast<int>(state_limit); ++local)
        mesh.arc(detour, CB_NODE_LOCAL, local, CB_NODE_LOCAL, local + 1);

    Route expected{direct};
    mesh.ground(expected, anchor, anchor_node);
    mesh.finalize();

    Route prefix;
    size_t remaining = state_limit;
    require(pnr::visitTakeoff(pnr::TakeoffNearby{
        {mesh.tile(driver), NodeMask{0, 1} << output_local,
         mesh.tile(anchor), anchor_node, prefix, remaining}}),
            "the perpendicular detour exhausted RouteEndpoints before the direct SRC was tried");
    require(state_limit - remaining == 2, "fixed Takeoff expanded nodes outside the direct path");
    prefix.insert(prefix.end(), std::next(expected.begin()), expected.end());
    expectPath(prefix, expected);
    mesh.audit();
}

// Reach the exact DST after an earlier physical exit fails through many equivalent in-Tile chains.
// Called by case46() to check that fixed Takeoff skips repeat attempts of the same JUMP.
// Each JOINT independently connects the output LOCAL to the dead departure.
static void checkEquivalentBridges()
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{2, 4}, decoy{3, 4}, anchor{5, 4};
    constexpr int first_joint = 50, bridge_count = 12, accepted_joint = 62;
    const auto dead = mesh.jump(driver, decoy, output_local, 90, 1, true, first_joint);
    mesh.arc(decoy, CB_NODE_DST, 90, CB_NODE_LOCAL, 100);
    for (int node = first_joint + 1; node < first_joint + bridge_count; ++node)
    {
        mesh.arc(driver, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, node);
        mesh.arc(driver, CB_NODE_JOINT, node, CB_NODE_SRC, dead.jump);
    }
    Route expected{mesh.jump(driver, anchor, output_local, anchor_node, 1, true, accepted_joint)};
    mesh.ground(expected, anchor, anchor_node);
    mesh.finalize();

    Route prefix;
    size_t remaining = 3;
    require(pnr::visitTakeoff(pnr::TakeoffNearby{
        {mesh.tile(driver), NodeMask{0, 1} << output_local,
         mesh.tile(anchor), anchor_node, prefix, remaining}}),
            "retries of a dead physical departure exhausted the state allowance");
    require(remaining == 1, "the depth-two pass must skip the dead departure, remaining=" +
            std::to_string(remaining));
    prefix.insert(prefix.end(), std::next(expected.begin()), expected.end());
    expectPath(prefix, expected);
    mesh.audit();
}

// Prefer the JUMP that reaches the exact anchor over shorter JUMPs in the same direction.
// Called by case46() for a fixed Takeoff with branching detours.
// Each decoy lane is a distinct physical departure with its own arrival.
static void checkExactJumpBeforeShorterExits()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{6, 6}, anchor{2, 2};
    constexpr int decoy_dst = 90;
    constexpr size_t state_limit = 8;
    constexpr Coord detour[]{{5, 5}, {4, 5}, {4, 4}, {3, 4}, {3, 3}, {2, 3}};
    mesh.jump(driver, detour[0], output_local, decoy_dst, 0, true);
    for (size_t i = 1; i < std::size(detour); ++i)
        for (int arrival : {decoy_dst, decoy_dst + 1})
        {
            mesh.jump(detour[i - 1], detour[i], arrival, decoy_dst);
            mesh.jump(detour[i - 1], detour[i], arrival, decoy_dst + 1, 1);
        }
    Route expected{mesh.jump(driver, anchor, output_local, anchor_node, 0, true)};
    mesh.ground(expected, anchor, anchor_node);
    mesh.finalize();

    Route prefix;
    size_t remaining = state_limit;
    require(pnr::visitTakeoff(pnr::TakeoffNearby{
        {mesh.tile(driver), NodeMask{0, 1} << output_local,
         mesh.tile(anchor), anchor_node, prefix, remaining}}),
            "a shorter JUMP in the same direction exhausted the proof before the exact JUMP");
    require(state_limit - remaining == 2, "the exact Takeoff visited an unrelated Tile");
    prefix.insert(prefix.end(), std::next(expected.begin()), expected.end());
    expectPath(prefix, expected);
    mesh.audit();
}

// Check the entirely free route after four resolved arrivals with isolated departures.
// Called by case46() for a held driver reached through LOCAL transit.
// Each decoy uses a distinct physical lane and arrives at a different DST.
static void checkDisconnectedIngressSources()
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord driver{1, 4}, first{2, 3}, anchor{4, 3}, relay{7, 4}, sink{8, 4};
    constexpr Coord disconnected{4, 2};
    constexpr int first_local = 24, anchor_local = 25, disconnected_local = 26;
    constexpr int first_decoy_dst = 50, decoy_count = 4;

    Route expected{mesh.jump(driver, first, output_local, anchor_node, 0, true)};
    mesh.arc(first, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, first_local);
    expected.push_back(mesh.jump(first, anchor, first_local, anchor_node, 0, true));
    mesh.arc(anchor, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, anchor_local);
    expected.push_back(mesh.jump(anchor, relay, anchor_local, anchor_node, 0, true));
    expected.push_back(mesh.jump(relay, sink, anchor_node));
    mesh.ground(expected, sink, anchor_node);

    for (int lane = 0; lane < decoy_count; ++lane)
    {
        const int dst = first_decoy_dst + lane;
        mesh.jump(disconnected, anchor, disconnected_local, dst, lane, true);
        mesh.arc(anchor, CB_NODE_DST, dst, CB_NODE_SRC, expected[2].jump);
    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, 16, {}, Engine::trace_backward, {}, {&fixed, 1});
    require(result.success && result.used_fixed_takeoff,
            "a resolved JUMP from an isolated SRC consumed the held driver's Takeoff allowance");
    const auto expansions = work(Engine::forward_join) - before;
    // The two intermediate LOCALs require a deeper Takeoff pass.
    require(expansions > 0 && expansions <= 9,
            "isolated SRCs caused unnecessary Takeoff searches: " + std::to_string(expansions) + " states");
    expectPath(result.fragments, expected);
    mesh.audit();
}

// Find an exact two-JUMP Takeoff before following a shorter initial departure into a deep detour.
// Called by case46() with a state allowance shared across both choices.
// Each decoy JUMP has two physical lanes with distinct anchor nodes.
static void checkTwoJumpsBeforeDeepDetour()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{6, 6}, relay{3, 3}, anchor{2, 2};
    constexpr int decoy_dst = 90;
    constexpr size_t state_limit = 8;
    constexpr std::array detour{Coord{5, 5}, Coord{4, 5}, Coord{4, 4},
        Coord{3, 4}, Coord{3, 3}, Coord{2, 3}};
    mesh.jump(driver, detour.front(), output_local, decoy_dst, 0, true);
    for (size_t i = 1; i < detour.size(); ++i)
        for (int arrival : {decoy_dst, decoy_dst + 1})
        {
            mesh.jump(detour[i - 1], detour[i], arrival, decoy_dst);
            mesh.jump(detour[i - 1], detour[i], arrival, decoy_dst + 1, 1);
        }
    Route expected = mesh.line({driver, relay, anchor});
    mesh.finalize();

    Route prefix;
    size_t remaining = state_limit;
    const bool joined = pnr::visitTakeoff(pnr::TakeoffNearby{
        {mesh.tile(driver), NodeMask{0, 1} << output_local,
         mesh.tile(anchor), anchor_node, prefix, remaining}});
    require(joined, "a deeper same-angle detour exhausted the exact two-JUMP Takeoff");
    prefix.push_back(expected.back());
    expectPath(prefix, expected);
    mesh.audit();
}

// Find an exact three-JUMP Takeoff before an angle-preferred five-JUMP detour.
// Called by case46() with both bounded and complete incoming indexes.
static void checkThreeJumpsBeforeDeepTakeoff(bool complete_index)
{
    using namespace fpga;
    Mesh mesh(12, 12);
    constexpr Coord driver{6, 6}, anchor{4, 2};
    const auto expected = mesh.line({driver, {6, 7}, {7, 8}, anchor});
    mesh.line({driver, {5, 5}, {4, 5}, {4, 4}, {4, 3}, anchor});
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, anchor, complete_index ? 12 : 6);
    require(index.trace.complete_local_topology == complete_index,
            "the fixture must exercise the requested incoming index");
    Route prefix;
    constexpr size_t allowance = pnr::route_detail::full_search_states_per_hop;
    size_t remaining = allowance;
    require(pnr::visitTakeoff(pnr::TakeoffNearby{
        .anchor = {mesh.tile(driver), NodeMask{0, 1} << output_local,
         mesh.tile(anchor), anchor_node, prefix, remaining},
        .incoming = &index}),
            "fixed Takeoff missed the short outward turn");
    prefix.push_back(expected.back());
    expectPath(prefix, expected);
    require(allowance - remaining < pnr::route_detail::fixed_trace_budget,
            "the exact three-JUMP path needed a deep Takeoff scan");
    mesh.audit();
}

// Reject an anchor whose only physical predecessor lies beyond the forward search bounds.
// Called by case46() before joining the adjacent anchor with a viable predecessor.
static void checkPredecessorOutsideTakeoffBounds()
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord driver{7, 4}, predecessor{1, 4}, anchor{8, 4}, sink{13, 4};
    constexpr int decoy_dst = 2, predecessor_dst = 34, unmapped_local = 180;
    mesh.jump({0, 4}, predecessor, unmapped_local, predecessor_dst, 1, true);
    mesh.jump(predecessor, anchor, predecessor_dst, decoy_dst, 1);
    mesh.jump(anchor, sink, decoy_dst, decoy_dst, 1);
    mesh.arc(sink, CB_NODE_DST, decoy_dst, CB_NODE_LOCAL, input_local);
    const auto expected = mesh.line({driver, anchor, sink});
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 16);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, 128, {}, Engine::trace_backward, {}, {&fixed, 1});
    const auto expansions = work(Engine::forward_join) - before;
    require(result.success && result.used_fixed_takeoff, "the in-bounds Takeoff did not reach the sink");
    require(expansions == 2, "Takeoff expanded the out-of-bounds predecessor: " +
        std::to_string(expansions) + " forward states");
    expectPath(result.fragments, expected);
    mesh.audit();
}

// Skip an anchor with only a busy transit SRC and keep one released by paired Landing.
// Called by case46() with a live independent transit owner.
static void checkOccupiedFinalDeparture()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{2, 4}, predecessor{4, 4}, sink{5, 4};
    constexpr Coord other_driver{4, 3}, other_sink{6, 4};
    constexpr int other_arrival = 91, anchor_dst = 2;

    Route expected{mesh.jump(driver, predecessor, output_local, anchor_node, 0, true),
                   mesh.jump(predecessor, sink, anchor_node, anchor_dst, 1)};
    mesh.ground(expected, sink, anchor_dst);
    const auto incumbent = connection(mesh, other_driver, other_sink);
    Route transit{mesh.pin(other_driver, output_local, true),
                  mesh.jump(other_driver, predecessor, output_local, other_arrival, 0, true),
                  mesh.jump(predecessor, sink, other_arrival, anchor_dst, 1),
                  mesh.jump(sink, other_sink, anchor_dst)};
    mesh.ground(transit, other_sink, anchor_node);
    mesh.finalize();
    mesh.store(incumbent, transit);

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    auto &anchor = mesh.tile(sink);
    auto &departure = mesh.tile(predecessor);
    NodeMask inputs, outputs;
    inputs.setBit(input_local);
    outputs.setBit(output_local);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), outputs};
    const auto landing = pnr::RouteEndpoints::compactIngress(anchor, input_local,
        CBType::TerminalEntry{.dst = anchor_dst, .joint = -1, .joint2 = -1});
    pnr::BackwardTakeoffStateView projected;
    projected.emplace(&anchor, anchor.cb).first->second.dst_busy.nodes.clearBit(anchor_dst);

    // Prove the exact Landing under the same lease view used for occupied endpoints.
    // Called before and after making the final departure available in the proof.
    const auto search = [&]
    {
        return pnr::visitBackwardTraceToTakeoff(anchor, inputs, driver, index, {}, {}, &projected,
            nullptr, 128, {}, Engine::trace_backward, {}, {&fixed, 1},
            [](const Wire &, bool) { return false; }, &landing);
    };
    const auto before = work(Engine::forward_join);
    const auto blocked = search();
    require(!blocked.success && work(Engine::forward_join) == before,
            "fixed Takeoff searched through a foreign occupied final SRC");

    projected.emplace(&departure, departure.cb).first->second.src_busy.nodes.clearBit(expected[1].jump);
    const auto available = search();
    require(available.success, "fixed Takeoff missed a final SRC released by paired Landing");
    expectPath(available.fragments, expected);
    expectPath(mesh.route(incumbent), transit);
    mesh.audit();
}

// Share one Takeoff allowance across multiple JOINT chains leading to the same exact DST.
// Called by case46() before checking the existing exact-anchor controls.
// Several disjoint typed paths and independent physical lanes must be wired to reproduce the repeated work.
static void checkBridgeTakeoffAllowance()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    // The first STEP must reach the fourth visit so the decoy spends its
    // allowance before the independent two-state Takeoff is tried.
    Mesh mesh(16, 12);
    constexpr Coord driver{1, 4}, anchor{6, 4}, relay{13, 4}, sink{14, 4};
    constexpr int decoy_dst = 2, incoming = 88, first_joint = 60, last_joint = 66;
    Route expected{mesh.jump(driver, anchor, output_local, anchor_node, 0, true),
        mesh.jump(anchor, relay, anchor_node, anchor_node, 0, false, last_joint),
        mesh.jump(relay, sink, anchor_node)};
    mesh.ground(expected, sink, anchor_node);

    mesh.jump({5, 3}, {5, 4}, 180, incoming, 1, true);
    mesh.jump({5, 4}, anchor, incoming, decoy_dst, 1);
    for (int joint = first_joint; joint < last_joint; ++joint)
    {
        mesh.arc(anchor, CB_NODE_DST, decoy_dst, CB_NODE_JOINT, joint);
        mesh.arc(anchor, CB_NODE_JOINT, joint, CB_NODE_SRC, expected[1].jump);
    }

    constexpr std::array corridor{Coord{2, 4}, Coord{3, 4}, Coord{4, 4}, Coord{4, 5},
        Coord{5, 5}, Coord{6, 5}, Coord{6, 6}, Coord{5, 6}};
    constexpr int first_lane_dst = 92, lanes = 4;
    mesh.jump(driver, corridor.front(), output_local, first_lane_dst, 0, true);
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int entry = 0; entry < lanes; ++entry)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump(corridor[i - 1], corridor[i], first_lane_dst + entry,
                    first_lane_dst + lane, lane);
    // The corridor reaches the decoy only after four distinct visits to one Tile.
    constexpr Coord repeated{6, 7};
    constexpr std::array turns{Coord{7, 7}, Coord{6, 8}, Coord{5, 7}};
    constexpr int first_visit = 110;
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(corridor.back(), repeated, first_lane_dst + lane, first_visit);
    for (size_t visit = 0; visit < turns.size(); ++visit)
    {
        const int arrival = first_visit + static_cast<int>(2 * visit);
        mesh.jump(repeated, turns[visit], arrival, arrival + 1);
        mesh.jump(turns[visit], repeated, arrival + 1, arrival + 2);
    }
    mesh.jump(repeated, anchor, first_visit + static_cast<int>(2 * turns.size()), decoy_dst, 1);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    constexpr size_t allowance = full_search_states_per_hop + 50;
    size_t work_left = allowance;
    const auto result = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, 2 * allowance, {}, Engine::trace_backward, {}, {&fixed, 1}, {},
        nullptr, {}, &work_left);
    require(result.success && result.used_fixed_takeoff,
            "alternate JOINT chains spent all work on the same disconnected Takeoff DST; used " +
                std::to_string(allowance - work_left) + " states");
    require(allowance - work_left == full_search_states_per_hop + 2,
            "one held Takeoff attempt and its two-state alternative should share the allowance");
    expectPath(result.fragments, expected);
    mesh.audit();
}

// Find the exact DST without repeatedly exploring branches with no connection to it.
// Called by case46() for adjacent and distant anchors with a free five-JUMP route.
// The decoy's physical lanes arrive at different nodes with their own onward arcs.
static void checkExactTakeoffPrunesUnreachableArrivals(bool adjacent)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord driver{2, 4};
    const Coord sink = adjacent ? Coord{3, 4} : Coord{5, 4};
    constexpr std::array detour{Coord{3, 4}, Coord{4, 4}, Coord{4, 3},
                                Coord{3, 3}, Coord{2, 3}, Coord{1, 3}};
    constexpr int first_dst = 90, lanes = 6;
    mesh.jump(driver, detour.front(), output_local, first_dst, 0, true);
    for (size_t i = 1; i < detour.size(); ++i)
        for (int arrival = first_dst; arrival < first_dst + lanes; ++arrival)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump(detour[i - 1], detour[i], arrival, first_dst + lane, lane);
    const auto expected = adjacent
        ? mesh.line({driver, {2, 5}, {3, 5}, {4, 5}, {4, 4}, sink})
        : mesh.line({driver, {2, 5}, {3, 5}, {4, 5}, {5, 5}, sink});
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, 128, {}, Engine::trace_backward, {}, {&fixed, 1});
    const auto expansions = work(Engine::forward_join) - before;
    require(result.success && result.used_fixed_takeoff,
            std::string(adjacent ? "the adjacent" : "the distant") +
                " exact Takeoff missed the five-JUMP path after " +
                std::to_string(expansions) + " states");
    expectPath(result.fragments, expected);
    mesh.audit();
}

// Check an exact arrival whose closed reverse component excludes the driver.
// Called by case46() with an isolated arrival and with a real three-JUMP route.
// Each decoy lane uses a separate physical JUMP and can be reached from every arriving lane.
static void checkClosedExactArrival(bool connected)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord driver{0, 4}, anchor{8, 4}, isolated{8, 3};
    constexpr int decoy_dst = 70, lanes = 8, isolated_local = 52;
    mesh.jump(driver, {1, 4}, output_local, decoy_dst, 0, true);
    for (int x = 1; x < 8; ++x)
        for (int y = 4; y <= 6; ++y)
            for (int next_y = 4; next_y <= 6; ++next_y)
                for (int lane = 0; lane < lanes; ++lane)
                {
                    const auto jump = mesh.jump({x, y}, {x + 1, next_y},
                                                decoy_dst, decoy_dst + lane, lane);
                    for (int arrival = 1; arrival < lanes; ++arrival)
                        mesh.arc({x, y}, CB_NODE_DST, decoy_dst + arrival, CB_NODE_SRC, jump.jump);
                }

    Route expected;
    if (connected)
        expected = mesh.line({driver, {1, 3}, isolated, anchor});
    else
        mesh.jump(isolated, anchor, isolated_local, anchor_node, 0, true);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, anchor, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    require(index.completeTopology(), "fixture did not provide complete incoming topology");
    Route prefix;
    constexpr size_t allowance = 4000;
    size_t remaining = allowance;
    const bool joined = pnr::visitTakeoff(pnr::TakeoffNearby{
        .anchor = {mesh.tile(driver), NodeMask{0, 1} << output_local,
         mesh.tile(anchor), anchor_node, prefix, remaining},
        .incoming = &index});
    require(joined == connected, "the exact Takeoff reachability result changed");
    if (connected)
    {
        prefix.push_back(expected.back());
        expectPath(prefix, expected);
    }

    else
        require(prefix.empty() && allowance - remaining < 128,
                "the closed arrival spent " + std::to_string(allowance - remaining) +
                    " states on forward decoys");
    mesh.audit();
}

// Verify that disconnected reverse anchors leave enough work to reach the real Takeoff.
// Called by runRoutingEngineRegression() for 4.6_fixed_takeoff_skips_disconnected_anchors.
// Each synthetic jump and JOINT arc belongs to a distinct Crossbar row and resolves independently.
void case46()
{
    checkClosedExactArrival(false);
    checkClosedExactArrival(true);
    checkBridgeTakeoffAllowance();
    checkExactJumpBeforeShorterExits();
    checkPredecessorOutsideTakeoffBounds();
    checkOccupiedFinalDeparture();
    checkTwoJumpsBeforeDeepDetour();
    checkThreeJumpsBeforeDeepTakeoff(false);
    checkThreeJumpsBeforeDeepTakeoff(true);
    checkExactTakeoffPrunesUnreachableArrivals(false);
    checkExactTakeoffPrunesUnreachableArrivals(true);
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, relay{5, 4}, sink{8, 4};
    const auto accepted = mesh.line({source, relay, sink});
    constexpr int dead_ingresses = 4;
    for (int i = 0; i < dead_ingresses; ++i)
    {
        const int ingress = 2 + i;
        const int anchor = 34 + i;
        mesh.jump(relay, sink, anchor, ingress, i + 1);
        mesh.arc(sink, CB_NODE_DST, ingress, CB_NODE_LOCAL, input_local);
    }

    constexpr int first_joint = 40, last_joint = 48;
    for (int joint = first_joint; joint <= last_joint; ++joint)
    {
        mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, joint);
        for (int next = first_joint; next <= last_joint; ++next)
            if (next != joint)
                mesh.arc(source, CB_NODE_JOINT, joint, CB_NODE_JOINT, next);
    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, source, index, {}, {},
        nullptr, nullptr, 128, {}, Engine::trace_backward, {}, {&fixed, 1});
    require(result.success && result.used_fixed_takeoff && result.source_tile == fixed.tile,
            "disconnected reverse anchors exhausted fixed-driver RouteEndpoints");
    require(work(Engine::forward_join) - before < 32 && result.expanded > 2,
            "RouteEndpoints ran on an unreachable reverse anchor");
    expectPath(result.fragments, accepted);
    mesh.audit();
    checkDeepReachability();
    checkDirectionPriority();
    checkEquivalentBridges();
    checkDisconnectedIngressSources();
}

} // namespace routing_engines
