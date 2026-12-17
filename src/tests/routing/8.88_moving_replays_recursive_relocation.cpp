#include "ElapsedClock.h"
#include "Mesh.h"
#include "MovingLimits.h"
#include "MovingCheckpoint.h"
#include "RouteHelpers.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <algorithm>
#include <ctime>
#include <filesystem>
#include <iostream>

namespace routing_engines
{
namespace
{
using namespace fpga;
using fpga::numeric_window_replay::coord;
using fpga::numeric_window_replay::mask;
using pnr::RouteDesign;
using pnr::route_detail::FULL_NAME_LIMIT;

using moving_checkpoint::MovingCheckpoint;

using RouteKey = std::array<std::string, 5>;

struct RouteCompletion
{
    RouteKey key;
    size_t fragments;
    RouteDesign::RouteTask task;
};

struct RoutingCall
{
    RouteKey key;
    size_t first_child_completion;
    bool initially_complete;
};

struct CellSite
{
    Coord coordinate;
    int position;
    bool placed;

    bool operator==(const CellSite &) const = default;
};

// Read the current route of a task at scope entry or exit.
// Called by the observation callback in case888().
const std::vector<Wire> *boundRoute(const RouteDesign::RouteTask &task)
{
    return pnr::findBoundRoute(task.net, task.from, task.to,
                                        task.from_port, task.to_port, task.net_name);
}

// Capture the exact physical endpoints of a routing call as they enter Moving.
// Called by the observation callback in case888().
RouteKey routeKey(const RouteDesign::RouteTask &task, std::string_view operation)
{
    const auto name = [](rtl::Inst *instance)
    { return instance ? instance->makeName(FULL_NAME_LIMIT) : std::string{}; };
    return {std::string(operation), name(task.from), task.from_port,
            name(task.to), task.to_port};
}

// Check the restored run against all recorded placements and route completions.
// Called by case888() after the top-level Moving call returns.
size_t verifyRecursiveMove(const MovingCheckpoint &checkpoint,
                          const std::vector<RouteCompletion> &completions,
                          const std::vector<CellSite> &original_sites)
{
    const auto expected_count = checkpoint.expected_routes.size();
    require(expected_count != 0 && completions.size() == expected_count,
            std::format("expected {} completed route attempts, got {}", expected_count, completions.size()));
    size_t fragments = 0;
    for (const auto &completion : completions)
        std::cout << "Completed " << completion.key[3] << '/' << completion.key[4]
                  << " fragments=" << completion.fragments << '\n';
    for (Json::ArrayIndex i = 0; i < completions.size(); ++i)
    {
        const auto &expected = checkpoint.expected_routes[i];
        const auto &actual = completions[i];
        for (Json::ArrayIndex field = 0; field < actual.key.size(); ++field)
            require(actual.key[field] == expected[field].asString(),
                    std::format("route attempt {} differs from the capture at {}", i + 1,
                                actual.key[1]));
        require(actual.fragments == expected[5].asUInt(),
                std::format("{} → {} finished with {} fragments, expected {}", actual.key[1],
                            actual.key[3], actual.fragments, expected[5].asUInt()));
        fragments += actual.fragments;
    }

    size_t checked = 0;
    require(!checkpoint.expected_positions.empty(), "the capture must include moved cells");
    for (size_t i = 0; i < checkpoint.insts.size(); ++i)
    {
        auto *cell = checkpoint.insts[i];
        const CellSite current{cell->coord, cell->pos, cell->tile.peer != nullptr};
        if (current == original_sites[i])
            continue;
        const auto name = cell->makeName(FULL_NAME_LIMIT);
        require(checkpoint.expected_positions.isMember(name),
                std::format("unexpected moved cell {}", name));
        const auto &site = checkpoint.expected_positions[name];
        require(cell->tile.peer && cell->coord == coord(site) && cell->pos == site[2].asInt(),
                std::format("{} did not move to its captured site", name));
        ++checked;
    }
    require(checked == checkpoint.expected_positions.size(), "some captured moved cells were missing");
    return fragments;
}

} // namespace

void case888()
{
    MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    std::vector<CellSite> original_sites;
    original_sites.reserve(checkpoint.insts.size());
    for (const auto *cell : checkpoint.insts)
        original_sites.push_back({cell->coord, cell->pos, cell->tile.peer != nullptr});
    std::vector<RoutingCall> calls;
    std::vector<RouteCompletion> completions;
    calls.reserve(16);
    completions.reserve(checkpoint.expected_routes.size());
    const auto observe = [&](const RouteDesign::RouteTask &task,
                              std::string_view operation, bool entering)
    {
        if (entering)
        {
            const auto *route = boundRoute(task);
            calls.push_back({routeKey(task, operation), completions.size(), route && isRouteComplete(*route)});
            return;
        }
        auto frame = std::move(calls.back());
        calls.pop_back();
        if (frame.initially_complete)
            return;
        const auto *route = boundRoute(task);
        if (!route || !isRouteComplete(*route))
            return;
        // Captures count the whole route even when the binding stores only its fork and suffix.
        const size_t fragments = traceToDriver(*route).size();
        const auto same_binding = [&](const RouteCompletion &child)
        {
            return std::equal(frame.key.begin() + 1, frame.key.end(), child.key.begin() + 1) &&
                   child.fragments == fragments;
        };
        // A wrapper and its child can both return the same completed route.
        if (!std::ranges::any_of(std::span(completions).subspan(frame.first_child_completion),
                                 same_binding))
            completions.push_back({std::move(frame.key), fragments, task});
    };
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    // The fixture enters Moving directly, so initialize its stage timers with
    // the same defaults as routeDesign(). The production move starts the
    // connection timer and each nested search starts its own timer.
    auto &router = checkpoint.tech.route;
    std::vector<RouteDesign::RouteTask> previously_complete;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || !binding.owner)
                continue;
            RouteDesign::RouteTask task{.from = binding.from, .to = binding.to, .net = &net,
                                        .from_port = binding.from_port, .to_port = binding.to_port,
                                        .net_name = binding.route_name};
            if (router.routeTaskIsComplete(task))
                previously_complete.push_back(std::move(task));
        }
    require(!previously_complete.empty(), "missing the original completed routes");
    startMovingStageTimers(router);
    const auto start_wall = scalepnr::ElapsedClock::now();
    const auto start_cpu = scalepnr::processCpuMicroseconds();
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(checkpoint.trigger, nullptr, &checkpoint.trigger, &reason);
    const auto stopped_wall = scalepnr::ElapsedClock::now();
    const auto stopped_cpu = scalepnr::processCpuMicroseconds();
    require(completed && router.routeTaskIsComplete(checkpoint.trigger) && !router.routeStageSearchCancelled(),
            std::format("the captured recursive move did not finish: {}", reason));
    for (auto &task : previously_complete)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task),
                std::format("Moving disconnected an existing route on {}", task.net_name));
    }
    const size_t fragments = verifyRecursiveMove(checkpoint, completions, original_sites);
    for (const auto &completion : completions)
    {
        auto live = completion.task;
        router.canonicalizeRouteTaskSource(live);
        require(router.routeTaskIsComplete(live),
                std::format("{} → {} was invalidated by a later recursive call", completion.key[1], completion.key[3]));
    }

    std::cout << std::format(
        "{} completed routes, {} fragments, {} relocated cells, cpu_ms={:.3f} wall_ms={:.3f}\n",
        completions.size(), fragments, checkpoint.expected_positions.size(), (stopped_cpu - start_cpu) / 1000.0,
        std::chrono::duration<double, std::milli>(stopped_wall - start_wall).count());
}
// Measure recursive Moving and check that every previously complete connection survives.
// Called by runRoutingEngineRegression() for 8.88_moving_replays_recursive_relocation.

} // namespace routing_engines
