#include "Mesh.h"

namespace routing_engines
{

void case718()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 3}, anchor{3, 3}, trunk_sink{3, 1};
    const Coord rejected{5, 3}, selected{5, 5}, old{8, 3};
    const Coord input_source{4, 3}, relay{7, 3}, foreign_source{3, 5}, foreign_end{8, 5};
    constexpr int repair_input = 62;
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &healthy = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}, {"I1", false}}, true);
    auto &input_driver = mesh.cell(input_source, "other_driver", {{"O", true}});
    auto &foreign = mesh.cell(foreign_source, "foreign_driver", {{"O", true}});
    auto &foreign_sink = mesh.cell(foreign_end, "foreign_sink", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", healthy, "I0", "signal");
    mesh.net(driver, "O", sink, "I0", "signal");
    auto &other = mesh.net(input_driver, "O", sink, "I1", "other");
    auto &external = mesh.net(foreign, "O", foreign_sink, "I0", "external");
    const auto stable = mesh.task(signal, driver, healthy);
    auto trigger = mesh.task(signal, driver, sink);
    trigger.fanout = true;
    const auto sibling = mesh.task(other, input_driver, sink, "I1");
    const auto unrelated = mesh.task(external, foreign, foreign_sink);

    const auto trunk = mesh.line({source, anchor, trunk_sink});
    const auto old_input = mesh.line({input_source, rejected, relay, old},
                                     output_local, secondary_local, 2);
    const auto foreign_path = mesh.line({foreign_source, selected, foreign_end},
                                         output_local, input_local, 3);
    const auto foreign_bypass = mesh.line({foreign_source, {4, 6}, foreign_end},
                                           output_local, input_local, 4);
    auto bad = mesh.jump(anchor, rejected, landing_node, landing_node, 6);
    auto good = mesh.jump(anchor, selected, landing_node, landing_node, 7);
    bad.pos = good.pos = pnr::route_detail::ROUTE_POS_FORK;
    Route bad_terminal{bad};
    mesh.ground(bad_terminal, rejected, landing_node);
    Route expected{trunk[0], trunk[1], good};
    mesh.ground(expected, selected, landing_node);
    Route new_sibling{mesh.pin(input_source, output_local, true),
                      mesh.jump(input_source, selected, output_local, repair_input, 1, true)};
    mesh.ground(new_sibling, selected, repair_input, secondary_local);
    mesh.packable(rejected);
    mesh.packable(selected);
    mesh.finalize();
    mesh.store(stable, trunk);
    mesh.store(sibling, old_input);
    mesh.store(unrelated, foreign_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_preemption_enabled = true;
    router.fanout_preemption_enabled = true;
    {
        pnr::RouteDesign::BlockingRouteRepair repair(router, trigger, true);
        std::vector<RouteCutNode> releases;
        require(pnr::RouteDesign::preemptTakeoff(&router, bad, trigger, true, &releases),
                "bad Takeoff must be eligible before placing the candidate");
        require(pnr::RouteDesign::preemptTakeoff(&router, good, trigger, true, &releases),
                "alternate Takeoff must have a valid transit cut");
    }

    std::string reason;
    std::vector<Task> moved;
    const bool complete = router.moveUnfinishedCell(trigger, &moved, &trigger, &reason);
    require(complete && sink.coord == selected,
            "Moving missed the legal alternate Takeoff: " + reason);
    expectPath(mesh.route(trigger), expected);
    expectPath(mesh.route(sibling), new_sibling);
    expectPath(mesh.route(stable), trunk);
    expectPath(mesh.route(unrelated), foreign_bypass);
    const auto grounded = findNetOwnersByNode(mesh.tile(selected), CB_NODE_DST, landing_node);
    const auto bypass = findNetOwnersByNode(mesh.tile(foreign_source), CB_NODE_SRC, foreign_bypass[1].jump);
    require(grounded.size() == 1 && grounded.front().net == &signal &&
                bypass.size() == 1 && bypass.front().net == &external &&
                !mesh.tile(selected).cb.src_busy.nodes.testBit(foreign_path[2].jump),
            "the synchronous bypass did not preserve the new Grounding and release the old transit");
    require(router.repair_restart_todo.empty() && router.pending_route_todo.empty(),
            "the completed foreign bypass left routing work queued");
    require(router.route_stats.preempt_success == 1,
            "the rejected placement must leave its Takeoff owner intact");
    mesh.audit();
}
// Continue at the next Takeoff after packing and verify the exact foreign Repair bypass.
// Called by runRoutingEngineRegression() for 7.18_moving_rechecks_takeoff_after_packing.

} // namespace routing_engines
