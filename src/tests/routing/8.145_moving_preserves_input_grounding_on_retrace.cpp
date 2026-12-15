#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

void case8145()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord initial{1, 4}, candidate{3, 4}, sink{8, 4};
    constexpr Coord upstream{3, 8}, old_input_relay{2, 6}, block_source{4, 7};
    constexpr Coord short_relay{6, 4}, long_first{4, 5}, long_second{6, 5};
    constexpr int input_joint = 50, blocked_joint = 51;
    constexpr int arrival = 66, other_arrival = 67, blocker_pin = 93;
    auto &driver = mesh.cell(initial, "moving_driver", {{"I0", false}, {"O", true}}, true);
    mesh.packable(candidate);
    auto &input_driver = mesh.cell(upstream, "input_driver", {{"O", true}});
    input_driver.outline.fixed = true;
    auto &receiver = mesh.cell(sink, "receiver", {{"I0", false}}, true);
    receiver.outline.fixed = true;
    auto &output_net = mesh.net(driver, "O", receiver, "I0", "trunk");
    auto &input_net = mesh.net(input_driver, "O", driver, "I0", "driver_input");
    auto output = mesh.task(output_net, driver, receiver);
    const auto input = mesh.task(input_net, input_driver, driver);
    const auto old_input = mesh.line({upstream, old_input_relay, initial}, output_local, input_local, 2);
    Route new_input{mesh.pin(upstream, output_local, true),
                    mesh.jump(upstream, candidate, output_local, arrival, 1, true)};
    mesh.ground(new_input, candidate, arrival, input_local, input_joint);
    Route other_input{mesh.pin(upstream, output_local, true),
                      mesh.jump(upstream, candidate, output_local, other_arrival, 3, true)};
    mesh.ground(other_input, candidate, other_arrival, input_local, blocked_joint);

    Route short_trunk{mesh.pin(candidate, output_local, true),
        mesh.jump(candidate, short_relay, output_local, landing_node, 1, true, input_joint),
        mesh.jump(short_relay, sink, landing_node, 43, 1)};
    mesh.ground(short_trunk, sink, 43);
    Route expected{mesh.pin(candidate, output_local, true),
        mesh.jump(candidate, long_first, output_local, landing_node, 2, true),
        mesh.jump(long_first, long_second, landing_node, landing_node, 2),
        mesh.jump(long_second, sink, landing_node, 44, 2)};
    mesh.ground(expected, sink, 44);

    auto &blocker = mesh.cell(block_source, "blocker", {{"O", true}});
    auto &blocking_load = mesh.cell(candidate, "blocking_load", {{"I0", false}}, false, "LUT6", 15);
    mesh.tile(candidate).tile_type->pin_map.nodes[{"LUT6", "I0", 15}].setBit(blocker_pin);
    auto &blocking_net = mesh.net(blocker, "O", blocking_load, "I0", "background_input");
    Route busy{mesh.pin(block_source, output_local, true),
               mesh.jump(block_source, candidate, output_local, other_arrival, 1, true)};
    mesh.ground(busy, candidate, other_arrival, blocker_pin);
    mesh.finalize();
    mesh.store(input, old_input);
    const auto owner = mesh.task(blocking_net, blocker, blocking_load);
    mesh.store(owner, busy);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(&receiver);
    startMovingStageTimers(router);
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool completed = router.routeWithDriverMoving(output, nullptr, &reason, nullptr,
                                                       nullptr, nullptr, &failure);
    router.moving_input_cells.erase(&receiver);
    require(completed && router.routeTaskIsComplete(output) && router.routeTaskIsComplete(input),
            "Moving did not finish the trunk and the driver input. " + reason);
    require(driver.coord == candidate && receiver.coord == sink,
            "Moving must Ground the driver input at the reached placement");
    expectPath(mesh.route(output), expected);
    expectPath(mesh.route(input), new_input);
    expectPath(mesh.route(owner), busy);
    mesh.audit();
}
// Keep the placement Takeoff when a shorter fixed retrace would block an input Grounding.
// Called by runRoutingEngineRegression() for 8.145_moving_preserves_input_grounding_on_retrace.

} // namespace routing_engines
