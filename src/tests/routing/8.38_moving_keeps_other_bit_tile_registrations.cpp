#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case838()
{
    using namespace fpga;
    Mesh mesh(14, 10);
    constexpr Coord source{1, 4}, first{3, 4}, second{3, 6}, relay{5, 4};
    constexpr Coord old_sink{12, 4}, new_sink{8, 5};
    auto &driver = mesh.cell(source, "driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}}, true);
    mesh.packable(first);
    mesh.packable(second);
    mesh.packable(new_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "needs_landing");
    auto task = mesh.task(net, driver, sink);
    mesh.line({first, relay, old_sink});
    mesh.line({second, relay, old_sink});
    const auto expected = mesh.line({source, {5, 5}, new_sink});

    constexpr Coord victim_source{1, 1}, victim_sink{8, 1};
    auto &transit_source = mesh.cell(victim_source, "transit_source", {{"O", true}});
    auto &transit_sink = mesh.cell(victim_sink, "transit_sink", {{"I0", false}});
    auto &owner = mesh.net(transit_source, "O", transit_sink, "I0", "landing_owner");
    const auto victim = mesh.task(owner, transit_source, transit_sink);
    Route owned{mesh.pin(victim_source, output_local, true),
                mesh.jump(victim_source, relay, output_local, 71, 7, true),
                mesh.jump(relay, old_sink, 71, anchor_node, 9),
                mesh.jump(old_sink, victim_sink, anchor_node, 72, 7)};
    mesh.ground(owned, victim_sink, 72);

    constexpr Coord input_source{1, 2}, other_source{1, 0}, other_sink{3, 2};
    auto &input_driver = mesh.cell(input_source, "input_driver", {{"O", true}});
    auto &other_driver = mesh.cell(other_source, "other_driver", {{"O", true}});
    auto &other_load = mesh.cell(other_sink, "other_load", {{"I0", false}});
    auto &input_net = mesh.net(input_driver, "O", driver, "I0", "input_bus");
    auto &other_bit = mesh.net(other_driver, "O", other_load, "I0", "other_bit");
    input_net.designators.push_back(other_bit.designators.front());
    other_bit.designators.clear();
    const auto driver_input = mesh.task(input_net, input_driver, driver);
    const auto independent_input = mesh.task(input_net, other_driver, other_load);
    const auto driver_path = mesh.line({input_source, source}, output_local, input_local, 3);
    const auto independent_path =
        mesh.line({other_source, input_source, other_sink}, output_local, input_local, 4);

    constexpr Coord sibling_sink{2, 3};
    auto &sibling_load = mesh.cell(sibling_sink, "sibling_input_load", {{"I0", false}});
    mesh.net(input_driver, "O", sibling_load, "I0", "input_bus");
    auto sibling_input = mesh.task(input_net, input_driver, sibling_load);
    sibling_input.fanout = true;
    mesh.line({input_source, sibling_sink}, output_local, input_local, 6);
    mesh.finalize();
    mesh.store(driver_input, driver_path);
    mesh.store(independent_input, independent_path);
    mesh.store(victim, owned);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.fanout_stage = true;
    require(router.routeFanoutTask(sibling_input), "could not install the sibling input Fanout");
    router.fanout_stage = false;
    const Route sibling_path = traceToDriver(mesh.route(sibling_input));
    const auto revision_before_move = routeMutationRevision();
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    const auto registration_changes = routeMutationRevision() - revision_before_move;
    require(registration_changes <= 8,
            "Moving repeated the Tile registration refresh for the same net (" +
            std::to_string(registration_changes) + " changes)");
    const bool rejected_landing = std::ranges::any_of(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
               decision.contains("occupied_landing=true");
    });
    require(rejected_landing && driver.coord == source && sink.coord == new_sink,
            "Moving did not reject the first placement and route from the original driver");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(victim), owned);
    expectPath(mesh.route(driver_input), driver_path);
    expectPath(mesh.route(independent_input), independent_path);
    expectPath(mesh.route(sibling_input), sibling_path);
    require(allNetOwnersMatch(mesh.tile(input_source), CB_NODE_SRC, independent_path[2].jump,
                [&](const NetRouteRef &ref) { return ref.net == &input_net; }),
            "the failed move removed the untouched bus bit's owner from the Tile index");
    require(router.pending_route_todo.empty(), "a rejected move queued an existing owner");
    mesh.audit();
}
// Reject a driver candidate and audit registration work and leases for both physical signals on one RTL net.
// Called by runRoutingEngineRegression() for 8.38_moving_keeps_other_bit_tile_registrations.

} // namespace routing_engines
