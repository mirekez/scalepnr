#include "Mesh.h"
#include "RegBunch.h"
#include "on_return.h"

#include <cstdlib>
#include <optional>
#include <sstream>

namespace routing_engines
{
namespace
{

// Route two newly admitted sinks when their physical driver already has a complete trunk.
// Called by case716() with both scheduler dispatch modes.
// Each new sink needs its own branch route and physical ownership check.
void routeFanoutsOfRetainedTrunk(bool heartbeat)
{
    Mesh mesh;
    const Coord source{1, 4}, branch{4, 4}, stable{6, 4}, left{5, 5}, right{5, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &trunk_sink = mesh.cell(stable, "trunk_sink", {{"I0", false}});
    auto &first = mesh.cell(left, "first", {{"I0", false}});
    auto &second = mesh.cell(right, "second", {{"I0", false}});
    auto &net = mesh.net(driver, "O", trunk_sink, "I0", "signal");
    mesh.net(driver, "O", first, "I0", "signal");
    mesh.net(driver, "O", second, "I0", "signal");
    const auto retained = mesh.task(net, driver, trunk_sink);
    const auto left_task = mesh.task(net, driver, first);
    const auto right_task = mesh.task(net, driver, second);
    const Route trunk = mesh.line({source, branch, stable});
    Route left_path{trunk[0], trunk[1], mesh.jump(branch, left, landing_node)};
    Route right_path{trunk[0], trunk[1], mesh.jump(branch, right, landing_node)};
    mesh.ground(left_path, left, landing_node);
    mesh.ground(right_path, right, landing_node);
    mesh.finalize();
    mesh.store(retained, trunk);

    std::list<Referable<pnr::RegBunch>> bunches;
    for (auto *sink : {&trunk_sink, &first, &second})
    {
        auto &bunch = bunches.emplace_back();
        bunch.reg = sink;
        bunch.size = bunch.size_comb = 1;
    }

    constexpr const char *setting = "SCALEPNR_ROUTE_HEARTBEAT";
    std::optional<std::string> previous;
    if (const char *value = std::getenv(setting))
        previous = value;
    on_return restore_setting([&]
    {
        if (previous)
            setenv(setting, previous->c_str(), 1);
        else
            unsetenv(setting);
    });
    setenv(setting, heartbeat ? "1" : "0", 1);

    mesh.router.preserve_routes = true;
    mesh.router.routeDesign(bunches);
    expectPath(mesh.route(retained), trunk);
    expectPath(mesh.route(left_task), left_path);
    expectPath(mesh.route(right_task), right_path);
    require(mesh.route(left_task)[1].shared && mesh.route(right_task)[1].shared,
            "both Fanouts must share the retained trunk Takeoff");
    mesh.audit();
}


// Reproduce a retained trunk cut after its new Fanout has already been collected.
// Used by routeFanoutAfterUnqueuedRetainedGap() while an independent driver searches for a Takeoff.
class CutRetainedTrunkDuringTakeoff : public fpga::RouteSearchTrace
{
public:
    // Select the live retained trunk fragment to release when Moving probes a different driver.
    // Called by routeFanoutAfterUnqueuedRetainedGap().
    CutRetainedTrunkDuringTakeoff(Mesh &mesh, const Task &task, size_t binding,
                                 const Wire &cut)
        : mesh(mesh), task(task), binding(binding), cut(cut) {}

    // Cut the retained trunk when Moving first examines the unrelated driver's packing.
    // Called by RouteDesign::moveUnfinishedTrunkImpl() through the active diagnostic observer.
    std::ostream &stream() override
    {
        if (!cut_made)
        {
            cut_made = true;
            mesh.cut(task, binding, cut.from, cut.jump);
        }
        return diagnostics;
    }

    // Leave snapshot collection to the caller after the cut.
    // Called by RouteRepair::traceRepairDecision().
    void snapshot(fpga::Tile &) override {}

    bool cut_made = false;

private:
    Mesh &mesh;
    const Task &task;
    size_t binding;
    const Wire &cut;
    std::ostringstream diagnostics;
};

// Repair a gapped trunk from its live binding before releasing its queued Fanout.
// Used by case716() for a retained driver indexed under two logical nets.
void routeFanoutAfterUnqueuedRetainedGap()
{
    Mesh mesh;
    const Coord source{1, 5}, fork{3, 5}, tail{5, 5}, stable{7, 5}, extra{8, 6};
    const Coord other_source{1, 1}, other_fork{3, 1}, other_tail{5, 1}, other_sink{7, 1};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &old_sink = mesh.cell(stable, "old_sink", {{"I0", false}});
    auto &new_sink = mesh.cell(extra, "new_sink", {{"I0", false}});
    auto &other_driver = mesh.cell(other_source, "other_driver", {{"O", true}}, true);
    auto &other_load = mesh.cell(other_sink, "other_load", {{"I0", false}});
    other_load.outline.fixed = true;
    mesh.packable(other_fork);
    driver.outline.fixed = old_sink.outline.fixed = true;
    driver.pnr_completed = old_sink.pnr_completed = true;
    auto &retained_net = mesh.net(driver, "O", old_sink, "I0", "retained_net");
    mesh.net(driver, "O", new_sink, "I0", "retained_net");
    auto &new_net = mesh.module->nets.emplace_back();
    new_net.name = "fanout_alias";
    new_net.designators.push_back(mesh.module->nets.size());
    new_sink.conns.front().port_ref->designator = new_net.designators.front();
    auto &other_net = mesh.net(other_driver, "O", other_load, "I0", "other_net");

    const auto retained = mesh.task(retained_net, driver, old_sink);
    const auto branch = mesh.task(new_net, driver, new_sink);
    const auto other = mesh.task(other_net, other_driver, other_load);
    const Route trunk = mesh.line({source, fork, tail, stable});
    Route fanout{trunk[0], trunk[1], trunk[2], mesh.jump(tail, extra, landing_node, 33, 1)};
    mesh.ground(fanout, extra, 33);
    const Route unrelated_trunk = mesh.line({other_fork, other_tail, other_sink});
    mesh.finalize();
    const auto retained_binding = mesh.store(retained, trunk);

    std::list<Referable<pnr::RegBunch>> bunches;
    for (auto *sink : {&old_sink, &new_sink, &other_load})
    {
        auto &bunch = bunches.emplace_back();
        bunch.reg = sink;
        bunch.size = bunch.size_comb = 1;
    }

    mesh.router.preserve_routes = true;
    CutRetainedTrunkDuringTakeoff trace(mesh, retained, retained_binding, trunk[2]);
    mesh.router.routeDesign(bunches);
    require(trace.cut_made, "the unrelated Moving Trunk did not cut the retained trunk");
    expectPath(mesh.route(retained), trunk);
    expectPath(mesh.route(branch), fanout);
    expectPath(mesh.route(other), unrelated_trunk);
    mesh.audit();
}

} // namespace

// Start Fanouts when every newly admitted ordinary route has a retained trunk.
// Called by runRoutingEngineRegression() for 7.16_start_fanouts_from_retained_trunks.
void case716()
{
    routeFanoutsOfRetainedTrunk(true);
    routeFanoutsOfRetainedTrunk(false);
    routeFanoutAfterUnqueuedRetainedGap();
}

} // namespace routing_engines
