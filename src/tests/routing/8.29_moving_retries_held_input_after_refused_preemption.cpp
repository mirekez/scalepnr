#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case829()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, arrival{3, 4}, relay{5, 5}, sink{8, 4};
    constexpr Coord first_origin{7, 2}, second_origin{7, 6}, replacement_turn{8, 6};
    constexpr int first_dst = 40, second_dst = 41, first_joint = 60, second_joint = 61;
    constexpr int first_owner_dst = 42, second_owner_dst = 43, replacement_dst = 44;
    constexpr int third_input = 94;

    auto &driver = mesh.cell(source, "placed_driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "held_load", {{"I0", false}});
    driver.outline.fixed = true;
    auto &signal = mesh.net(driver, "O", load, "I0", "held_input");
    auto task = mesh.task(signal, driver, load);
    const auto takeoff = mesh.jump(source, arrival, output_local, landing_node, 0, true);
    Route refused{takeoff, mesh.jump(arrival, sink, landing_node, first_dst)};
    mesh.ground(refused, sink, first_dst, input_local, first_joint);
    Route wanted{takeoff, mesh.jump(arrival, relay, landing_node),
                 mesh.jump(relay, sink, landing_node, second_dst)};
    mesh.ground(wanted, sink, second_dst, input_local, second_joint);

    const auto takeoff_owner = occupyJump(mesh, takeoff);
    auto &first_driver = mesh.cell(first_origin, "first_driver", {{"O", true}});
    auto &first_load = mesh.cell(sink, "first_load", {{"I1", false}});
    auto &first_net = mesh.net(first_driver, "O", first_load, "I1", "first_grounding_owner");
    const auto first = mesh.task(first_net, first_driver, first_load, "I1");
    Route first_route{mesh.pin(first_origin, output_local, true),
                      mesh.jump(first_origin, sink, output_local, first_owner_dst, 0, true)};
    mesh.ground(first_route, sink, first_owner_dst, secondary_local, first_joint);
    constexpr int unconnected_dst = 45;
    mesh.jump({9, 6}, sink, 180, unconnected_dst, 0, true);
    mesh.arc(sink, CB_NODE_DST, unconnected_dst, CB_NODE_LOCAL, secondary_local);

    auto &second_driver = mesh.cell(second_origin, "second_driver", {{"O", true}});
    auto &second_load = mesh.cell(sink, "second_load", {{"I2", false}});
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_input);
    auto &second_net = mesh.net(second_driver, "O", second_load, "I2", "second_grounding_owner");
    const auto second = mesh.task(second_net, second_driver, second_load, "I2");
    Route second_route{mesh.pin(second_origin, output_local, true),
                       mesh.jump(second_origin, sink, output_local, second_owner_dst, 0, true)};
    mesh.ground(second_route, sink, second_owner_dst, third_input, second_joint);
    Route replacement{second_route.front(),
                      mesh.jump(second_origin, replacement_turn, output_local, replacement_dst, 0, true),
                      mesh.jump(replacement_turn, sink, replacement_dst, replacement_dst)};
    mesh.ground(replacement, sink, replacement_dst, third_input);
    mesh.finalize();
    mesh.store(first, first_route);
    mesh.store(second, second_route);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    require(complete, reason);
    const auto combined_refusals = std::ranges::count_if(router.failure_decisions, [](const auto &entry)
    {
        return entry.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
               entry.contains("occupied_grounding=true occupied_takeoff=true");
    });
    // Check that the unsuccessful route needed both endpoint cuts.
    // Called by count_if() on each Moving decision.
    require(combined_refusals == 1, "the fixture did not reject exactly one combined endpoint proof");
    expectPath(mesh.route(task), wanted);
    expectPath(mesh.route(first), first_route);
    expectPath(mesh.route(second), replacement);
    expectPath(mesh.route(takeoff_owner.task), takeoff_owner.bypass);
    require(driver.coord == source && load.coord == sink && router.pending_route_todo.empty(),
            "routing the held input changed a placement or deferred an owner");
    mesh.audit();
}
// Check the ordinary nested trunk retry at an existing driver and a held sink.
// Called by runRoutingEngineRegression() for 8.29_moving_retries_held_input_after_refused_preemption.

} // namespace routing_engines
