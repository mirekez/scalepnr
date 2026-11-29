#include "Mesh.h"

#include <array>

namespace routing_engines
{

static void checkOutputProbeBeforeSinkRelocation(bool admitted)
{
    Mesh mesh;
    constexpr Coord trigger_source{0, 3}, driver_old{9, 3}, driver_new{4, 3};
    constexpr Coord sink_old{9, 8}, sink_new{4, 2};
    auto &source = mesh.cell(trigger_source, "trigger_source", {{"O", true}});
    auto &driver = mesh.cell(driver_old, "moved_driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(sink_old, "output_sink", {{"I0", false}}, true);
    source.outline.fixed = true;
    sink.outline.fixed = admitted;
    sink.pnr_completed = admitted;
    mesh.packable(driver_new);
    mesh.packable(sink_new);

    auto &request = mesh.net(source, "O", driver, "I0", "trigger");
    auto &output = mesh.net(driver, "O", sink, "I0", "output");
    const auto trigger_task = mesh.task(request, source, driver);
    const auto output_task = mesh.task(output, driver, sink);
    const auto trigger_path = mesh.line({trigger_source, {2, 3}, driver_new});
    const auto output_path = mesh.line({driver_new, sink_new});
    mesh.store(output_task, mesh.line({driver_old, {9, 6}, sink_old}));

    constexpr std::array corridor{
        Coord{5, 3}, Coord{6, 3}, Coord{7, 3}, Coord{8, 3}, Coord{8, 4},
        Coord{7, 4}, Coord{6, 4}, Coord{5, 4}, Coord{5, 5}, Coord{6, 5},
        Coord{7, 5}, Coord{8, 5}, Coord{8, 6}, Coord{7, 6}, Coord{6, 6},
        Coord{5, 6}, Coord{5, 7}, Coord{6, 7}, Coord{7, 7},
    };
    constexpr int alternate_landing = 33;
    mesh.jump(driver_new, corridor.front(), output_local, landing_node, 0, true);
    mesh.jump(driver_new, corridor.front(), output_local, alternate_landing, 1, true);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int entry : {landing_node, alternate_landing})
        {
            mesh.jump(corridor[index - 1], corridor[index], entry, landing_node, 0);
            mesh.jump(corridor[index - 1], corridor[index], entry, alternate_landing, 1);
        }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool completed = router.moveUnfinishedCell(trigger_task, nullptr, &trigger_task, &reason);
    require(completed, reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= 32784, "the old output placement consumed " +
            std::to_string(expanded) + " states before the movable sink could relocate");
    require(driver.coord == driver_new && sink.coord == sink_new,
            "the output relocation did not keep the restored driver placement");
    require(sink.pnr_reopened == admitted && !sink.pnr_completed,
            "the output relocation did not reopen the earlier sink admission");
    expectPath(mesh.route(trigger_task), trigger_path);
    expectPath(mesh.route(output_task), output_path);
    mesh.audit();
}
// Check that a cut output can relocate an admitted or new sink after a bounded placed probe.
// Called by case719().
// The corridor needs separate jumps at each Tile and each landing DST to branch in the router.

void case719()
{
    checkOutputProbeBeforeSinkRelocation(false);
    checkOutputProbeBeforeSinkRelocation(true);
}
// Exercise the output probe before and after the sink is admitted to a routing run.
// Called by runRoutingEngineRegression() for 7.19_moving_bounds_output_probe_before_relocation.

} // namespace routing_engines
