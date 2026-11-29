#include "Mesh.h"
#include "RegBunch.h"
#include "on_return.h"

#include <cstdlib>
#include <optional>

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

} // namespace

// Start Fanouts when every newly admitted ordinary route has a retained trunk.
// Called by runRoutingEngineRegression() for 7.16_start_fanouts_from_retained_trunks.
void case716()
{
    routeFanoutsOfRetainedTrunk(true);
    routeFanoutsOfRetainedTrunk(false);
}

} // namespace routing_engines
