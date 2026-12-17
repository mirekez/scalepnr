#include "Mesh.h"
#include "RouteClocks.h"

#include <array>

namespace routing_engines
{

// Release one admission's protected clock branches while preserving the same-source frozen leaves.
// Called by runRoutingEngineRegression() for 11.1_clock_repair_batches_released_branches.
void case111()
{
    Mesh mesh;
    for (auto &inst : mesh.tech.design.top.insts)
        inst.pnr_completed = true;
    const Coord source{1, 4}, fork{3, 4};
    constexpr std::array<Coord, 14> sinks{{
        {4, 4}, {5, 3}, {5, 4}, {5, 5}, {6, 2}, {6, 3}, {6, 4},
        {6, 5}, {6, 6}, {7, 2}, {7, 3}, {7, 4}, {7, 5}, {7, 6}}};
    auto &driver = mesh.cell(source, "clock_driver", {{"O", true}});
    auto &first = mesh.cell(sinks.front(), "current_clock_sink", {{"I0", false}});
    auto &clock = mesh.net(driver, "O", first, "I0", "clock_tree");
    const auto first_task = mesh.task(clock, driver, first);
    const auto trunk = mesh.line({source, fork, sinks.front()});
    mesh.store(first_task, trunk);

    std::vector<Task> branches;
    for (size_t i = 1; i < sinks.size(); ++i)
    {
        auto &sink = mesh.cell(sinks[i], "clock_branch_" + std::to_string(i), {{"I0", false}});
        mesh.net(driver, "O", sink, "I0", "clock_tree");
        Route entry{mesh.jump(fork, sinks[i], anchor_node)};
        mesh.ground(entry, sinks[i], anchor_node);
        auto &task = branches.emplace_back(mesh.task(clock, driver, sink));
        task.fanout = true;
    }
    mesh.finalize();
    mesh.router.fanout_stage = true;
    for (auto &task : branches)
        require(mesh.router.routeFanoutTask(task), "could not install a branch of the protected clock");
    const size_t retained = branches.size() - 2;
    branches[retained].to->pnr_completed = branches.back().to->pnr_completed = true;
    const Route first_frozen = traceToDriver(mesh.route(branches[retained]));
    const Route second_frozen = traceToDriver(mesh.route(branches.back()));
    clock.route_protected = true;

    const auto before = fpga::routeMutationRevision();
    pnr::RouteClocks(mesh.tech, mesh.device).releaseDirtyRoutes(true);
    const auto revisions = fpga::routeMutationRevision() - before;
    require(mesh.route(first_task).empty(), "the clock repair left an active admission's trunk");
    for (size_t i = 0; i < retained; ++i)
        require(mesh.route(branches[i]).empty(), "the clock repair left a released branch");
    expectPath(mesh.route(branches[retained]), first_frozen);
    expectPath(mesh.route(branches.back()), second_frozen);
    mesh.audit();
    require(revisions <= 3, "clock release repeated binding registration " + std::to_string(revisions) + " times");
}

// Compare complete clock paths before release and after a surviving branch takes over the trunk.
// Called by runRoutingEngineRegression() for 11.1_clock_repair_batches_released_branches.
// Every branch belongs to a separate clock sink and has its own completion state.
} // namespace routing_engines
