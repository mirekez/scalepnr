#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case828()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord original{1, 2}, driver{1, 4}, sink{8, 4};
    constexpr Coord blocked_source{7, 2}, replaceable_source{7, 6}, bypass{8, 6};
    constexpr int blocked_dst = 40, free_after_replacement_dst = 41;
    constexpr int blocked_joint = 60, replaceable_joint = 61;
    constexpr int blocked_owner_dst = 42, replaceable_owner_dst = 43, bypass_dst = 44;
    constexpr int third_input = 94;

    auto &moving_driver = mesh.cell(original, "moving_driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "held_input", {{"I0", false}});
    mesh.packable(driver);
    auto &net = mesh.net(moving_driver, "O", load, "I0", "moving_trunk");
    auto task = mesh.task(net, moving_driver, load);
    mesh.jump(driver, sink, output_local, blocked_dst, 1, true);
    for (const Coord relay : {Coord{4, 4}, Coord{4, 5}})
    {
        mesh.jump(driver, relay, output_local, landing_node, 0, true);
        mesh.jump(relay, sink, landing_node, blocked_dst);
    }
    mesh.arc(sink, CB_NODE_DST, blocked_dst, CB_NODE_JOINT, blocked_joint);
    mesh.arc(sink, CB_NODE_JOINT, blocked_joint, CB_NODE_LOCAL, input_local);
    Route expected{mesh.jump(driver, sink, output_local, free_after_replacement_dst, 0, true)};
    mesh.ground(expected, sink, free_after_replacement_dst, input_local, replaceable_joint);

    auto &blocked_driver = mesh.cell(blocked_source, "blocked_driver", {{"O", true}});
    auto &blocked_load = mesh.cell(sink, "blocked_load", {{"I1", false}});
    auto &blocked_net = mesh.net(blocked_driver, "O", blocked_load, "I1", "blocked_grounding_owner");
    const auto blocked = mesh.task(blocked_net, blocked_driver, blocked_load, "I1");
    Route blocked_route{mesh.pin(blocked_source, output_local, true),
                        mesh.jump(blocked_source, sink, output_local, blocked_owner_dst, 0, true)};
    mesh.ground(blocked_route, sink, blocked_owner_dst, secondary_local, blocked_joint);
    constexpr Coord disconnected{9, 6};
    constexpr int disconnected_local = 180, disconnected_dst = 45;
    mesh.jump(disconnected, sink, disconnected_local, disconnected_dst, 0, true);
    mesh.arc(sink, CB_NODE_DST, disconnected_dst, CB_NODE_LOCAL, secondary_local);

    auto &replaceable_driver = mesh.cell(replaceable_source, "replaceable_driver", {{"O", true}});
    auto &replaceable_load = mesh.cell(sink, "replaceable_load", {{"I2", false}});
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_input);
    auto &replaceable_net = mesh.net(replaceable_driver, "O", replaceable_load, "I2", "replaceable_grounding_owner");
    const auto replaceable = mesh.task(replaceable_net, replaceable_driver, replaceable_load, "I2");
    Route replaceable_route{mesh.pin(replaceable_source, output_local, true),
                            mesh.jump(replaceable_source, sink, output_local, replaceable_owner_dst, 0, true)};
    mesh.ground(replaceable_route, sink, replaceable_owner_dst, third_input, replaceable_joint);
    Route replacement{replaceable_route.front(),
                      mesh.jump(replaceable_source, bypass, output_local, bypass_dst, 0, true),
                      mesh.jump(bypass, sink, bypass_dst, bypass_dst)};
    mesh.ground(replacement, sink, bypass_dst, third_input);
    mesh.finalize();
    mesh.store(blocked, blocked_route);
    mesh.store(replaceable, replaceable_route);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    require(complete, reason);
    const auto refused = std::ranges::count_if(router.failure_decisions, [](const auto &entry)
    {
        return entry.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
               entry.contains("resource=(1,4)/3") && entry.contains("occupied_grounding=true");
    });
    // Count refusals for the selected driver's occupied Grounding.
    // Called by count_if() for each recorded routing decision.
    require(refused == 1, "tried " + std::to_string(refused) +
            " refused routes from the selected driver before trying a different Grounding");
    require(moving_driver.coord == driver && moving_driver.pos == 3 && load.coord == sink &&
            router.routeTaskIsComplete(task) && router.pending_route_todo.empty(),
            "the selected driver, held sink, or completed trunk changed");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(blocked), blocked_route);
    expectPath(mesh.route(replaceable), replacement);
    mesh.audit();
}
// Verify that a relocated driver tries a different Grounding after one refused replacement.
// Called by runRoutingEngineRegression() for 8.28_moving_relocated_driver_tries_other_grounding.

} // namespace routing_engines
