#include "ElapsedClock.h"
#include "MovingCheckpoint.h"
#include "SharedOutputSite.h"
#include "MovingLimits.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <set>

namespace routing_engines
{
namespace
{
using Path = std::vector<fpga::Wire>;

// Count only complete routes that end at the current physical pins of both cells.
// Called by checkMovedFanoutTree() before Moving, on failure and after the recursive move returns.
// Each original sink has its own binding, endpoint positions and variable number of fragments.
size_t checkFanouts(pnr::RouteDesign &router, const std::vector<Task> &fanouts, bool require_all)
{
    size_t complete = 0, fragments = 0, forks = 0;
    std::set<std::tuple<int, int, int>> arrivals;
    size_t jumps = 0;
    std::string first_missing;
    for (auto task : fanouts)
    {
        router.canonicalizeRouteTaskSource(task);
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                               task.to_port, task.net_name);
        const Path path = route && require_all ? traceToDriver(*route) : Path{};
        if (route && fpga::isRouteComplete(*route) &&
            (!require_all || (path.front().endpoint().resource == task.from->coord &&
            path.front().pos == task.from->pos && path.front().endpoint().port == task.from_port)) &&
            route->back().endpoint().resource == task.to->coord &&
            route->back().pos == task.to->pos && route->back().endpoint().port == task.to_port)
        {
            ++complete;
            fragments += route->size();
            for (const auto &step : *route)
            {
                forks += step.type == fpga::Wire::WIRE_FORK;
                if (const int dst = fpga::routeAnchorDst(step); dst >= 0)
                {
                    ++jumps;
                    arrivals.emplace(step.to.x, step.to.y, dst);
                }
            }
        }
        else if (first_missing.empty())
            first_missing = task.to->makeName(pnr::route_detail::FULL_NAME_LIMIT) + "/" + task.to_port;
    }
    std::cout << "\n28037/O: " << complete << "/" << fanouts.size() << " complete fanouts, "
              << fragments << " records including " << forks << " fork references, "
              << jumps << " JUMPs, " << arrivals.size() << " distinct JUMPs\n" << std::flush;
    if (require_all)
        require(complete == fanouts.size(), "missing or stale fanout to " + first_missing);
    if (require_all && forks)
        require(jumps == arrivals.size(), "a shared JUMP is stored more than once");
    return fragments;
}

} // namespace

// Reconnect the seven existing trunks that feed all 147 outputs of 28037.
// Called by case892() for the complete search and case8163() for the pass allowing child moves.
// Snapshot distinct sink identities before Moving can reorder bindings or insert a passthrough.
void checkMovedFanoutTree(bool allow_child_moves)
{
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).parent_path() /
                    "8.91_moving_retraces_short_occupied_landing.jsonl.gz");
    const auto &device = checkpoint.device;
    require(device.size_width == 148 && device.size_height == 209 &&
                std::ranges::all_of(device.tile_grid, [](const auto &tile) { return !tile.full_name.empty(); }),
            "the checkpoint must restore all 30932 Tiles");
    const SharedOutputSite shared_output(*checkpoint.device.getTile(52, 86));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *driver = trigger.to;
    require(driver && driver->makeName(pnr::route_detail::FULL_NAME_LIMIT).ends_with("$28037") &&
                driver->coord == Coord{56, 83} && driver->pos == 7 && trigger.to_port == "I1" &&
                !router.routeTaskIsComplete(trigger),
            "expected the unfinished 28037/I1 just before relocation");

    const auto output = std::ranges::find_if(checkpoint.module->nets, [&](const auto &net)
    {
        return !net.routes.empty() && net.routes.front().from == driver && net.routes.front().from_port == "O";
    });
    require(output != checkpoint.module->nets.end(), "missing captured output of 28037");
    std::set<rtl::Inst *> sinks;
    std::vector<Task> fanouts;
    for (const auto &binding : output->routes)
    {
        require(binding.from == driver && binding.from_port == "O" && binding.to &&
                    sinks.insert(binding.to).second, "expected distinct sinks of 28037/O");
        fanouts.push_back({driver, binding.to, &*output, binding.from_port, binding.to_port, binding.route_name});
    }
    require(fanouts.size() == 147 && checkFanouts(router, fanouts, true) == 2959,
            "expected 147 complete routes with 2959 stored fragments before Moving");

    std::vector<std::pair<Task, std::vector<fpga::Wire>>> downstream;
    for (const auto &task : fanouts)
    {
        const auto &path = *pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                                task.to_port, task.net_name);
        const auto first = std::ranges::find_if(path, [](const auto &wire) { return fpga::routeAnchorDst(wire) >= 0; });
        if (first != path.end() && first->to == Coord{54, 82} && fpga::routeAnchorDst(*first) == 4081)
            downstream.emplace_back(task, std::vector<fpga::Wire>(first + 1, path.end()));
    }
    require(downstream.size() == 103, "expected 103 loads at the first shared fork");
    startMovingStageTimers(router);
    std::string reason;
    bool moved = false;
    const auto start = scalepnr::ElapsedClock::now();
    try
    {
        if (allow_child_moves)
            moved = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason, false, nullptr,
                                                nullptr, nullptr, std::pair{driver->coord, driver->pos},
                                                /*allow_child_moves=*/true);
        else
            moved = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    }
    catch (const std::exception &)
    {
        checkFanouts(router, fanouts, false);
        throw;
    }
    const auto elapsed = scalepnr::ElapsedClock::now() - start;
    std::cout << "Moving 28037 including nested routing took "
              << std::chrono::duration<double, std::milli>(elapsed).count() << " ms\n";
    const auto records = checkFanouts(router, fanouts, moved);
    require(!moved || records < 1500, "Moving copied a trunk into the fanout vectors");
    require(moved && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to finish 28037/I1 and its recursive connections: " + reason);
    require(driver->tile.peer && (driver->coord != Coord{56, 83} || driver->pos != 7),
            "28037 must actually move from (56,83)/7");
    for (auto &[task, tail] : downstream)
    {
        router.canonicalizeRouteTaskSource(task);
        const auto *path = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                               task.to_port, task.net_name);
        require(path != nullptr, "lost a branch");
        const auto connected = traceToDriver(*path);
        require(!tail.empty() && connected.size() > tail.size(), "lost the saved branch or its trunk");
        const auto first = connected.end() - tail.size();
        // The compact departure stores the incoming DST of the replacement trunk.
        // Require the live predecessor to supply that DST before comparing every outgoing arc.
        const auto &arrival = *std::prev(first);
        require(first->type == fpga::Wire::WIRE_CROSSBAR && first->from == Coord{54, 82} &&
                    arrival.to == first->from && fpga::routeAnchorDst(arrival) >= 0 &&
                    fpga::routeAnchorDst(arrival) == first->local,
                "the preserved departure is disconnected from its replacement trunk");
        auto departure = tail.front();
        departure.local = first->local;
        require(pnr::samePhysicalFragment(departure, *first) &&
                    std::equal(tail.begin() + 1, tail.end(), first + 1, pnr::samePhysicalFragment),
                "Moving rebuilt a surviving branch after the departure from (54,82)");
    }
    const auto inputs = router.movingInputTasks(*driver, trigger.net);
    require(inputs.size() == 2 && std::ranges::all_of(inputs, [&](const Task &input)
            { return router.routeTaskIsComplete(input); }), "both inputs of 28037 must be connected");
}

// Verify that Moving keeps all 147 endpoints and the physical paths of the largest subtree.
// Called by case892() and case8163() with and without nested placement changes.

void case892()
{
    checkMovedFanoutTree(false);
}
// Verify that the ordinary placement search can reconnect the full tree.
// Called by runRoutingEngineRegression() for 8.92_very_high_fanout_driver_moving_reroute_must_be_successful.
} // namespace routing_engines
