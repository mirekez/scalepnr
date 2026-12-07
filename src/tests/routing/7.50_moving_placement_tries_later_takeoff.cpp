#include "Mesh.h"

namespace routing_engines
{

void case750()
{
    using namespace fpga;
    Mesh mesh(30, 12);
    constexpr Coord source{4, 3}, old_sink{24, 9}, selected{7, 7};
    constexpr int decoy_a = 90, decoy_b = 91;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", sink, "I0", "placement_trigger");
    auto task = mesh.task(net, driver, sink);
    const auto expected = mesh.line({source, {4, 4}, selected});

    constexpr Coord corridor_end{24, 3};
    mesh.jump(source, {5, 3}, output_local, decoy_a, 0, true);
    for (int x = 5; x < corridor_end.x; ++x)
        for (int entry : {decoy_a, decoy_b})
        {
            mesh.jump({x, 3}, {x + 1, 3}, entry, decoy_a);
            mesh.jump({x, 3}, {x + 1, 3}, entry, decoy_b, 1);
        }
    mesh.arc(corridor_end, CB_NODE_DST, decoy_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, decoy_b, CB_NODE_LOCAL, 182);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = router.moveUnfinishedCell(task, nullptr, &task, &reason);
    require(complete, reason);
    require(work(Engine::moving_destination) - before <= pnr::route_detail::full_search_states_per_hop + 40,
            "the placement scan spent more than one landing's allowance before trying the usable Takeoff");
    require(driver.coord == source && sink.coord == selected && router.routeTaskIsComplete(task),
            "the placement scan missed the sink reached by the later Takeoff");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Give another Takeoff search work when the first placed-sink scan enters a large unplaceable corridor.
// Called by runRoutingEngineRegression() for 7.50_moving_placement_tries_later_takeoff.
// Two distinct lanes at each hop exercise many routes across the same sequence of Tiles.

} // namespace routing_engines
