#include "Mesh.h"

namespace routing_engines
{

// Reconnect the old Takeoff to a private input through its freed arrival, or preserve a foreign owner.
// Used by case62OpenLanding() for the free and occupied forms of the same cut.
// Each decoy lane uses a distinct physical SRC and DST across its nine Tiles.
static void checkOpenLanding(bool occupy_landing)
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, island{7, 3}, sink{8, 2}, relay{5, 1};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, island, sink});
    const auto binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);

    const std::array<fpga::Coord, 9> corridor{{{2, 4}, {3, 4}, {4, 4}, {5, 4}, {6, 4},
                                               {7, 4}, {8, 4}, {9, 4}, {9, 5}}};
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(driver, corridor.front(), output_local, 64 + lane, lane, true);
        for (size_t i = 1; i < corridor.size(); ++i)
            mesh.jump(corridor[i - 1], corridor[i], 64 + lane, 64 + lane, lane);
    }

    Route expected{original.front(), original[1],
                   mesh.jump(cut, relay, landing_node, 47, 1),
                   mesh.jump(relay, sink, 47, 61, 2)};
    mesh.ground(expected, sink, 61);
    require(mesh.route(task)[1].landing_unrouted && !mesh.tile(cut).cb.dst_busy.jump.testBit(landing_node),
            "the cut did not free its incoming physical landing");
    if (occupy_landing)
    {
        auto &from = mesh.cell({0, 1}, "neighbor_driver", {{"O", true}});
        auto &to = mesh.cell({2, 2}, "neighbor_sink", {{"I0", false}});
        auto &net = mesh.net(from, "O", to, "I0", "neighbor");
        const auto neighbor = mesh.task(net, from, to);
        const auto transit = mesh.line({{0, 1}, cut, {2, 2}}, output_local, input_local, 8);
        mesh.store(neighbor, transit);
        mesh.finalize();
        require(!mesh.router.repairTaskGaps(task, binding, 192), "Repair reused another driver's landing");
        require(mesh.route(task)[1].landing_unrouted, "the failed repair claimed the preceding landing");
        expectPath(mesh.route(neighbor), transit);
    }

    else
    {
        mesh.finalize();
        require(mesh.router.repairTaskGaps(task, binding, 192), "Repair skipped the free cut landing");
        expectPath(mesh.route(task), expected);
        require(!mesh.route(task)[1].landing_unrouted && mesh.tile(cut).cb.dst_busy.jump.testBit(landing_node),
                "the new transit has no owned entry");
    }

    mesh.audit();
}

// Exercise the same released landing before and after another driver claims it.
// Used by runRoutingEngineRegression() for 6.2_repair_open_landing.
void case62OpenLanding()
{
    checkOpenLanding(false);
    checkOpenLanding(true);
}

} // namespace routing_engines
