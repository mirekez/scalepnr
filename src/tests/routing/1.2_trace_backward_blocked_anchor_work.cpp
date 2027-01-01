#include "Mesh.h"

namespace routing_engines
{

// Check that a blocked diagnostic and an accepted Takeoff each consult packing once.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_blocked_anchor_work.
void case12BlockedAnchorWork()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, relay{6, 4}, sink{8, 4};
    constexpr Coord first_owner{3, 4}, later_owner{4, 4};
    constexpr int first_dst = 70, later_dst = 71, driver_dst = 72;
    const auto request = connection(mesh, source, sink);
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, driver_dst, 0, true),
                   mesh.jump(relay, sink, driver_dst, anchor_node)};
    mesh.ground(expected, sink, anchor_node);

    // Give each occupied reverse arrival a physical owner leaving through a separate SRC.
    // Called by case12BlockedAnchorWork() for the two incumbent routes.
    const auto make_incumbent = [&](Coord driver, Coord input, int arrival)
    {
        auto task = connection(mesh, driver, input);
        Route route{mesh.pin(driver, output_local, true),
                    mesh.jump(driver, relay, output_local, arrival, 0, true),
                    mesh.jump(relay, input, arrival, anchor_node)};
        mesh.ground(route, input, anchor_node);
        mesh.arc(relay, CB_NODE_DST, arrival, CB_NODE_SRC, expected[2].jump);
        return std::pair{std::move(task), std::move(route)};
    };
    const auto [first_task, first_path] = make_incumbent(first_owner, {8, 3}, first_dst);
    const auto [later_task, later_path] = make_incumbent(later_owner, {8, 5}, later_dst);
    mesh.finalize();
    mesh.store(first_task, first_path);
    mesh.store(later_task, later_path);

    size_t occupied_probes = 0, free_driver_probes = 0;
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    // Accept the request's free Takeoff and count packing checks at each driver.
    // Passed to visitBackwardTraceToTakeoff() as the driver probe and placement callback.
    auto traced = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == expected[1].jump;
        }, {}, nullptr, nullptr, 32, [&](Tile &tile)
        {
            if (tile.coord == first_owner || tile.coord == later_owner)
                ++occupied_probes;
            if (tile.coord == source)
                ++free_driver_probes;
            return true;
        }, Engine::moving_trunk);
    require(traced.success && traced.blocked_reverse_edges == 1,
            "Backward did not report the first occupied arrival and reach the free Takeoff");
    require(occupied_probes == 1, "the reverse trace queried packing for " +
            std::to_string(occupied_probes) + " occupied predecessors for one blockage report");
    require(free_driver_probes == 1, "the reverse trace queried packing " +
            std::to_string(free_driver_probes) + " times for one free Takeoff");
    traced.fragments.insert(traced.fragments.begin(), expected.front());
    mesh.store(request, std::move(traced.fragments));
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(first_task), first_path);
    expectPath(mesh.route(later_task), later_path);
    mesh.audit();
}

} // namespace routing_engines
