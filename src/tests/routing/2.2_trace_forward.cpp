#include "Mesh.h"
#include "TraceRouteForward.h"

#include <array>

namespace routing_engines
{
namespace
{

void checkLocalGroundingFromOutput(bool moving)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord at{4, 4};
    constexpr int joint = 50;
    auto &driver = mesh.cell(at, "local_grounding_driver", {{"O", true}});
    auto &sink = mesh.cell(at, "local_grounding_sink", {{"I0", false}}, false, "LUT6", 11);
    mesh.tile(at).tile_type->pin_map.nodes[{"LUT6", "I0", 11}].setBit(input_local);
    auto &net = mesh.net(driver, "O", sink, "I0", "local_grounding");
    auto task = mesh.task(net, driver, sink);
    mesh.arc(at, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, joint);
    mesh.arc(at, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    mesh.jump(at, {5, 4}, output_local, landing_node, 0, true);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_trunks_stage = moving;
    const bool routed = moving ? pnr::route_detail::traceMovingConnection(router, task)
                               : router.routeNetTask(task);
    require(routed, "the mapped output did not Ground through its free JOINT");
    const auto &path = mesh.route(task);
    require(path.size() == 4 && path.front().local == output_local &&
                path.back().local == input_local &&
                path[1].type == Wire::WIRE_ROUTE_EDGE && path[1].to_node_type == CB_NODE_JOINT &&
                path[1].to_node == joint && path[2].from_node == joint &&
                path[2].to_node_type == CB_NODE_LOCAL && path[2].to_node == input_local,
            "Grounding did not retain the two typed arcs between the mapped LOCALs");
    require(mesh.tile(at).cb.joint_busy.nodes.testBit(joint), "the terminal JOINT was not leased");
    mesh.audit();
}
// Ground a placed driver LOCAL through a JOINT before exploring inter-Tile hops.
// Called by case22() for Basic and Moving Trunks.

// Complete a retained trace and branch a new Fanout from its connected DST.
// Used by case22() for the successful trace and Fanout.
void checkConnectedBranch()
{
    Mesh m;
    const Coord source{0, 5}, branch{3, 5}, first_sink{8, 5}, second_sink{9, 7};
    auto task = connection(m, source, first_sink);
    const auto proposed = m.line({source, branch, {6, 5}, first_sink});
    Route retained{proposed[0], proposed[1]};
    m.store(task, std::move(retained));
    auto &load = m.cell(second_sink, "fanout_sink", {{"I0", false}});
    m.net(*task.from, "O", load, "I0", "request");
    auto fanout = m.task(*task.net, *task.from, load);
    fanout.fanout = true;
    Route expected{proposed[0], proposed[1], m.jump(branch, {6, 7}, landing_node),
                   m.jump({6, 7}, second_sink, landing_node)};
    m.ground(expected, second_sink, landing_node);
    m.finalize();

    require(m.router.routeNetTask(task), "retained continuation did not finish");
    expectPath(m.route(task), proposed);
    m.router.fanout_stage = true;
    require(m.router.routeFanoutTask(fanout), "Fanout did not use a connected branch");
    expectPath(m.route(fanout), expected);
    expectPath(m.route(task), proposed);
    m.audit();
}

// Trace through two LOCALs outside the Grounding window and verify a disconnected control.
// Used by case22() for Basic and Fanouts.
void checkMultiLocalTrace(bool fanout, bool connected)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 4}, relay{2, 4}, near_sink{6, 4}, sink{9, 4};
    auto task = connection(mesh, source, sink);
    const auto path = mesh.line({source, relay, near_sink, sink});
    mesh.tile(relay).cb_type->dst_src[landing_node].nodes.clearBit(path[2].jump);
    mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 306);
    if (connected)
        mesh.arc(relay, CB_NODE_LOCAL, 306, CB_NODE_LOCAL, 307);
    mesh.arc(relay, CB_NODE_LOCAL, 307, CB_NODE_SRC, path[2].jump);
    if (fanout)
    {
        const Coord trunk_sink{2, 3};
        auto &load = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
        auto &net = mesh.net(*task.from, "O", load, "I0", "request");
        mesh.store(mesh.task(net, *task.from, load),
                   mesh.line({source, relay, trunk_sink}));
        mesh.router.fanout_stage = task.fanout = true;
    }

    mesh.finalize();
    const auto trace_before = work(Engine::trace_forward);
    const auto docking_before = work(Engine::backward_join);
    const bool routed = fanout ? mesh.router.routeFanoutTask(task)
                               : mesh.router.routeNetTask(task);
    require(work(Engine::trace_forward) > trace_before &&
                routed == connected && mesh.router.routeTaskIsComplete(task) == connected,
            std::format("two-LOCAL transit fanout={} connected={} routed={} complete={} expanded={}",
                fanout, connected, routed, mesh.router.routeTaskIsComplete(task),
                work(Engine::trace_forward) - trace_before));
    if (connected)
    {
        expectPath(mesh.route(task), path);
        require(std::ranges::any_of(mesh.route(task), [&](const Wire &edge)
        {
            return edge.type == Wire::WIRE_ROUTE_EDGE && edge.from == relay &&
                   edge.from_node_type == CB_NODE_LOCAL && edge.from_node == 306 &&
                   edge.to_node_type == CB_NODE_LOCAL && edge.to_node == 307;
        }), "the stored path omitted the LOCAL-to-LOCAL arc");
    }
    else
        require(work(Engine::backward_join) == docking_before,
                "the disconnected trace started Grounding");
    mesh.audit();
}

void checkGroundingFromLaterSibling()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 2}, fork{2, 2}, trunk_sink{4, 2}, target{8, 6};
    constexpr int sibling_dst = 35, first_joint = 36, last_joint = 37;
    auto trunk = connection(mesh, source, trunk_sink);
    const auto trunk_path = mesh.line({source, fork, trunk_sink});
    auto &sibling = mesh.cell(target, "completed_sibling", {{"I0", false}}, false, "LUT6", 7);
    mesh.tile(target).tile_type->pin_map.nodes[{"LUT6", "I0", 7}].setBit(input_local);
    auto &load = mesh.cell(target, "new_load", {{"I1", false}});
    mesh.net(*trunk.from, "O", sibling, "I0", "request");
    mesh.net(*trunk.from, "O", load, "I1", "request");
    auto donor = mesh.task(*trunk.net, *trunk.from, sibling);
    auto request = mesh.task(*trunk.net, *trunk.from, load, "I1");
    donor.fanout = request.fanout = true;

    Route sibling_path{trunk_path[0], trunk_path[1],
                       mesh.jump(fork, target, landing_node, sibling_dst)};
    sibling_path[0].shared = sibling_path[1].shared = true;
    sibling_path[2].pos = pnr::route_detail::ROUTE_POS_FORK;
    sibling_path[2].owns_dst = false;
    Route expected = sibling_path;
    mesh.ground(sibling_path, target, sibling_dst);
    mesh.arc(target, CB_NODE_DST, sibling_dst, CB_NODE_JOINT, first_joint);
    mesh.arc(target, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, last_joint);
    mesh.arc(target, CB_NODE_JOINT, last_joint, CB_NODE_LOCAL, secondary_local);
    mesh.ground(expected, target, sibling_dst, secondary_local, last_joint);
    mesh.tile(target).cb_type->dst_joint[sibling_dst].nodes.clearBit(last_joint);

    mesh.jump(trunk_sink, {5, 1}, landing_node);
    mesh.jump(trunk_sink, {5, 2}, landing_node);
    mesh.jump(trunk_sink, {5, 3}, landing_node);
    mesh.finalize();
    mesh.store(trunk, trunk_path);
    mesh.router.fanout_stage = true;
    require(mesh.router.routeFanoutTask(donor), "could not establish the completed sibling");
    expectPath(mesh.route(donor), sibling_path);
    const auto searches = mesh.router.route_stats.route_searches;
    require(mesh.router.routeFanoutTask(request), "Fanout missed the sibling on the destination Tile");
    require(mesh.router.route_stats.route_searches - searches == 1,
            "Fanout traced remote branches before the available same-Tile Grounding");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(donor), sibling_path);
    expectPath(mesh.route(trunk), trunk_path);
    require(mesh.tile(target).cb.joint_busy.nodes.testBit(first_joint) &&
                mesh.tile(target).cb.joint_busy.nodes.testBit(last_joint),
            "Grounding omitted one of the two JOINT leases");
    mesh.audit();
}
// Ground a new Fanout from a later sibling through two free JOINTs on the common Crossbar.
// Called by case22().

enum class FanoutGrounding { occupied_landing, leased_joint, free_landing, typed_landing };

void checkOccupiedFanoutTakeoffLanding(FanoutGrounding grounding)
{
    Mesh mesh;
    const Coord source{0, 1}, far{1, 1}, branch{7, 5}, trunk_sink{9, 8}, target{8, 5};
    constexpr int free_dst = landing_node + 1;
    const bool free_alternative = grounding == FanoutGrounding::free_landing ||
                                  grounding == FanoutGrounding::typed_landing;
    auto trunk = connection(mesh, source, trunk_sink);
    const auto trunk_path = mesh.line({source, far, branch, trunk_sink});
    auto &load = mesh.cell(target, "fanout_load", {{"I0", false}});
    mesh.net(*trunk.from, "O", load, "I0", "request");
    auto request = mesh.task(*trunk.net, *trunk.from, load);
    request.fanout = true;
    for (int lane = 1; lane <= 5; ++lane)
        mesh.jump(far, {lane + 1, 0}, landing_node, landing_node, lane);

    const auto occupied = mesh.jump(branch, target, landing_node, landing_node, 2);
    auto victim = occupyJump(mesh, occupied);
    Route expected{trunk_path[0], trunk_path[1]};
    Wire takeoff = occupied;
    if (free_alternative)
    {
        mesh.arc(target, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_LOCAL, input_local);
        takeoff = mesh.jump(far, target, landing_node, free_dst, 6);
    }
    else
        expected.push_back(trunk_path[2]);
    for (auto &fragment : expected)
        fragment.shared = true;
    takeoff.pos = pnr::route_detail::ROUTE_POS_FORK;
    takeoff.owns_dst = false;
    expected.push_back(takeoff);
    if (grounding == FanoutGrounding::typed_landing)
    {
        using namespace fpga;
        constexpr int first = 44, middle = 45, last = 46;
        mesh.arc(target, CB_NODE_DST, free_dst, CB_NODE_JOINT, first);
        mesh.arc(target, CB_NODE_JOINT, first, CB_NODE_JOINT, middle);
        mesh.arc(target, CB_NODE_JOINT, middle, CB_NODE_JOINT, last);
        mesh.arc(target, CB_NODE_JOINT, last, CB_NODE_LOCAL, input_local);
        expected.push_back(mesh.pin(target, input_local, false));
    }
    else
        mesh.ground(expected, target, takeoff.dst, input_local,
                    grounding == FanoutGrounding::leased_joint ? background_joint : -1);
    mesh.finalize();
    mesh.store(trunk, trunk_path);
    auto &router = mesh.router;
    router.fanout_stage = true;
    router.complete_routes_only = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;

    if (grounding == FanoutGrounding::leased_joint)
    {
        require(!router.routeFanoutTask(request) && router.route_stats.preempt_success == 0,
                "Fanout cut a Takeoff with an occupied Grounding JOINT");
        expectPath(mesh.route(victim.task), victim.original);
        expectPath(mesh.route(trunk), trunk_path);
        mesh.audit();
        return;
    }

    const auto searches_before = router.route_stats.route_searches;
    require(router.routeFanoutTask(request), "the occupied one-hop Fanout did not Ground");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk), trunk_path);
    if (free_alternative)
    {
        require(router.route_stats.preempt_success == 0, "Fanout cut instead of using the free Grounding");
        expectPath(mesh.route(victim.task), victim.original);
    }
    else
    {
        require(router.route_stats.preempt_success == 1, "the requesting Fanout did not cut the exact Takeoff");
        require(router.routeTaskIsComplete(victim.task),
                "the displaced transit did not have a complete replacement");
    }
    require(router.route_stats.route_searches - searches_before == 1,
            "Fanout traced other branches before the exact first hop");
    mesh.audit();
}
// Try an occupied one-hop Fanout before tracing other branches when its landing can Ground.
// Called by case22() for an eligible cut, a leased Grounding JOINT and free compact or typed landings.

void checkOtherLandingsWithinExpansionLimit()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 0}, sink{9, 9};
    constexpr int alternate_dst = 33;
    const std::array<Coord, 11> decoy{{
        {1, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {2, 2},
        {2, 3}, {1, 3}, {1, 4}, {2, 4}, {2, 5}}};
    auto task = connection(mesh, source, sink);
    auto takeoff = mesh.jump(source, decoy.front(), output_local, landing_node, 0, true);
    for (size_t i = 1; i < decoy.size(); ++i)
        for (int arrival : {landing_node, alternate_dst})
        {
            mesh.jump(decoy[i - 1], decoy[i], arrival, landing_node, 0);
            mesh.jump(decoy[i - 1], decoy[i], arrival, alternate_dst, 1);
        }

    auto &landings = mesh.tile(source).cb_type->dst_by_src[takeoff.jump];
    auto useful = landings.front();
    useful.delta = sink - source;
    useful.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
    landings.push_back(useful);
    takeoff.to = sink;
    Route expected{mesh.pin(source, output_local, true), takeoff};
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();

    pnr::RouteEndpoints docking;
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord != sink || dst != landing_node)
            return false;
        input.assign(expected.end() - 2, expected.end());
        return true;
    };
    // Ground only on the exact DST reached by the second physical jump.
    // Called by the forward trace at each reached Tile.

    pnr::TraceRouteForward trace;
    trace.docking = &docking;
    trace.max_expansions = pnr::route_detail::fixed_trace_budget;
    require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0) &&
                trace.budget_exhausted && trace.expansions_used == trace.max_expansions,
            "the first landing exhausted the root's state allowance");

    trace.max_expansions = 4096;
    require(trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0),
            "the trace skipped the distinct landing while it still had states");
    const auto distinct_landing_cost = trace.expansions_used;
    auto alias = landings.front();
    alias.target_tile_coord = false;
    landings.insert(landings.begin() + 1, std::move(alias));
    trace.max_expansions = distinct_landing_cost;
    require(trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0),
            "a duplicate physical landing spent the states needed for the distinct landing");
    expectPath(trace.fragments, expected);
    trace.fragments.insert(trace.fragments.begin(), expected.front());
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}
// Try each distinct landing once and reach the later landing within the root's allowance.
// Called by case22().
// Each decoy Tile needs both lanes to generate independent continuations.

// Test distance priority and the attempt cap against a long retained tree.
// Called by case22() for the closest and farthest usable fork.
// The rows build distinct physical branches, which each need one real exit.
void checkScheduledFanoutBranchLimit(bool closest_fork)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 0}, trunk_sink{9, 6};
    const Coord target = closest_fork ? Coord{9, 9} : source;
    constexpr int decoy_dst = landing_node + 1;
    auto trunk = connection(mesh, source, trunk_sink);
    auto &load = mesh.cell(target, "late_fanout_sink", {{"I0", false}});
    auto &net = mesh.net(*trunk.from, "O", load, "I0", "request");
    auto fanout = mesh.task(net, *trunk.from, load);
    fanout.fanout = true;

    Route trunk_route{mesh.pin(source, output_local, true)};
    Coord previous = source;
    for (int y = 0; y <= trunk_sink.y; ++y)
        for (int lane = 0; lane < 10; ++lane)
        {
            const Coord at{y % 2 ? 9 - lane : lane, y};
            if (at == source)
                continue;
            const bool takeoff = previous == source;
            trunk_route.push_back(mesh.jump(previous, at,
                takeoff ? output_local : landing_node, landing_node, 0, takeoff));
            if (at != trunk_sink)
            {
                const Coord decoy{at.x, at.y + 1};
                mesh.jump(at, decoy, landing_node, decoy_dst, 5);
                mesh.arc(decoy, CB_NODE_DST, decoy_dst, CB_NODE_LOCAL, secondary_local);
            }
            previous = at;
        }
    mesh.ground(trunk_route, trunk_sink, landing_node);
    const auto late_fork = mesh.jump(trunk_sink, target, landing_node);
    Route expected = trunk_route;
    expected.resize(expected.size() - 2);
    expected.push_back(late_fork);
    mesh.ground(expected, target, landing_node);
    mesh.finalize();
    mesh.store(trunk, trunk_route);

    auto &router = mesh.router;
    router.fanout_stage = true;
    router.route_progress_stage = pnr::route_detail::FANOUT_STAGE_INDEX;
    const auto searches = router.route_stats.route_searches;
    const bool routed = router.routeTaskOrFail(fanout, "Fanouts routing", 1, false, false, true);
    if (closest_fork)
    {
        require(routed && router.route_stats.route_searches - searches == 1,
                "Fanout did not try the closest fork before applying its attempt limit");
        expectPath(mesh.route(fanout), expected);
    }
    else
    {
        require(!routed && fanout.remove_after_pass && router.moving_destination_todo.size() == 1 &&
                    router.route_stats.route_searches - searches == 64,
                "one scheduled Fanout searched past its bounded branch allowance");
        require(!router.routeTaskIsComplete(fanout), "the deferred Fanout changed its sink");
        router.route_progress_stage = std::numeric_limits<size_t>::max();
        router.route_recursion_budget = 1;
        auto &deferred = router.moving_destination_todo.front();
        require(router.routeFanoutTask(deferred), "the deferred distant branch was lost");
        expectPath(mesh.route(deferred), expected);
    }
    expectPath(mesh.route(trunk), trunk_route);
    mesh.audit();
}
// Verify the nearest usable fork is collected before the cap and a distant one can be retried.
// Called by case22().

} // namespace

void case22()
{
    checkLocalGroundingFromOutput(false);
    checkLocalGroundingFromOutput(true);
    checkConnectedBranch();
    checkMultiLocalTrace(false, true);
    checkMultiLocalTrace(true, true);
    checkMultiLocalTrace(false, false);
    checkMultiLocalTrace(true, false);
    checkGroundingFromLaterSibling();
    checkOccupiedFanoutTakeoffLanding(FanoutGrounding::occupied_landing);
    checkOccupiedFanoutTakeoffLanding(FanoutGrounding::leased_joint);
    checkOccupiedFanoutTakeoffLanding(FanoutGrounding::free_landing);
    checkOccupiedFanoutTakeoffLanding(FanoutGrounding::typed_landing);
    checkOtherLandingsWithinExpansionLimit();
    checkScheduledFanoutBranchLimit(true);
    checkScheduledFanoutBranchLimit(false);
}
// Exercise continuation, local and occupied Fanout Grounding, and distinct physical landings.
// Called by runRoutingEngineRegression() for 2.2_trace_forward.

} // namespace routing_engines
