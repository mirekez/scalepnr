#include "Mesh.h"

namespace routing_engines
{

// Reclaim the original Takeoff landing and close the exact GAP to its retained island.
// Used by case62OpenLanding() for the free and occupied forms of the same cut.
static void checkOpenLanding(bool occupy_landing)
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, island{7, 3}, sink{8, 2}, relay{5, 1};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, island, sink});
    const auto binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);

    Route expected{original[0], original[1],
                   mesh.jump(cut, relay, landing_node, 47, 1),
                   mesh.jump(relay, island, 47, original[2].dst, 2)};
    expected.insert(expected.end(), original.begin() + 3, original.end());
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
        require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 192, 30),
                "Repair reused another driver's landing");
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
