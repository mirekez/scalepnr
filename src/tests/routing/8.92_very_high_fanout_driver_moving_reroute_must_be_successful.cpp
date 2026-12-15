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
// Count only complete routes that end at the current physical pins of both cells.
// Called by checkMovedFanoutTree() before Moving, on failure and after the recursive move returns.
// Each original sink has its own binding, endpoint positions and variable number of fragments.
size_t checkFanouts(pnr::RouteDesign &router, const std::vector<Task> &fanouts, bool require_all)
{
    size_t complete = 0, fragments = 0;
    std::string first_missing;
    for (auto task : fanouts)
    {
        router.canonicalizeRouteTaskSource(task);
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                               task.to_port, task.net_name);
        if (route && fpga::isRouteComplete(*route) &&
            route->front().endpoint().resource == task.from->coord &&
            route->front().pos == task.from->pos && route->front().endpoint().port == task.from_port &&
            route->back().endpoint().resource == task.to->coord &&
            route->back().pos == task.to->pos && route->back().endpoint().port == task.to_port)
        {
            ++complete;
            fragments += route->size();
        }
        else if (first_missing.empty())
            first_missing = task.to->makeName(pnr::route_detail::FULL_NAME_LIMIT) + "/" + task.to_port;
    }
    std::cout << "\n28037/O: " << complete << "/" << fanouts.size() << " complete fanouts, "
              << fragments << " fragments in complete routes\n" << std::flush;
    if (require_all)
        require(complete == fanouts.size(), "missing or stale fanout to " + first_missing);
    return fragments;
}

// Verify that two sinks share the live prefix and own separate connections after JOINT_0.
// Called by checkMovedFanoutTree() after the entire move returns.
// Each route stores ordered typed arcs whose endpoints and individual leases must agree.
void checkLocalFanouts(pnr::RouteDesign &router, const std::vector<Task> &fanouts, fpga::Tile &tile)
{
    const auto routeTo = [&](std::string_view name, std::string_view port, int slot)
        -> const std::vector<fpga::Wire> &
    {
        auto sink = std::ranges::find_if(fanouts, [&](const Task &task)
        {
            return task.to_port == port &&
                   task.to->makeName(pnr::route_detail::FULL_NAME_LIMIT).ends_with(name);
        });
        require(sink != fanouts.end() && sink->to->coord == Coord{52, 86} && sink->to->pos == slot,
                "the local fanout must stay at its original site");
        auto task = *sink;
        router.canonicalizeRouteTaskSource(task);
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                               task.to_port, task.net_name);
        require(route && route->size() >= 5 && route->front().local == 163 &&
                    route->at(1).to_node_type == fpga::CB_NODE_JOINT && route->at(1).to_node == 14 &&
                    route->at(2).to_node_type == fpga::CB_NODE_JOINT && route->at(2).to_node == 0,
                "expected the existing LOCAL_163 to JOINT_14 to JOINT_0 prefix");
        return *route;
    };
    // Resolve the physical source after Moving may have inserted a passthrough.
    // Called by checkLocalFanouts() for the original and the added branch.
    const auto &original = routeTo("$29395", "I5", 3);
    const auto &branch = routeTo("$28182", "I0", 139);
    require(original.size() == 5 && original.back().local == 84 && tile.isPinNodeLeased(84) &&
                branch.back().local == 113 && tile.isPinNodeLeased(113) &&
                branch[1].shared && branch[2].shared && !branch[3].shared,
            "the sibling must retain LOCAL_84 while the new branch leases LOCAL_113");
    unsigned new_joints = 0;
    for (size_t i = 3; i + 1 < branch.size(); ++i)
    {
        const auto &edge = branch[i];
        require(edge.type == fpga::Wire::WIRE_ROUTE_EDGE && !edge.shared &&
                    edge.from == tile.coord && edge.to == tile.coord &&
                    edge.from_node_type == branch[i - 1].to_node_type &&
                    edge.from_node == branch[i - 1].to_node &&
                    fpga::congestionNodeMask(tile.cb, static_cast<fpga::CBNodeNameType>(edge.to_node_type))
                        .testBit(edge.to_node),
                "the new local path must be contiguous and leased");
        new_joints += edge.to_node_type == fpga::CB_NODE_JOINT;
    }
    require(new_joints > 2, "the shared branch must extend beyond the compact two-JOINT path");
}
} // namespace

// Reconnect all 147 outputs of 28037 with the two local loads sharing the same output LOCAL.
// Called by case892() for the complete search and case8163() for the pass allowing child moves.
// Snapshot distinct sink identities before Moving can reorder bindings or insert a passthrough.
void checkMovedFanoutTree(bool allow_child_moves)
{
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).parent_path() /
                    "8.91_moving_retraces_short_occupied_grounding.jsonl.gz");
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
    checkFanouts(router, fanouts, moved);
    require(moved && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to finish 28037/I1 and its recursive connections: " + reason);
    require(driver->tile.peer && (driver->coord != Coord{56, 83} || driver->pos != 7),
            "28037 must actually move from (56,83)/7");
    if (allow_child_moves || driver->coord == Coord{52, 86})
        checkLocalFanouts(router, fanouts, *checkpoint.device.getTile(53, 86));
    const auto inputs = router.movingInputTasks(*driver, trigger.net);
    require(inputs.size() == 2 && std::ranges::all_of(inputs, [&](const Task &input)
            { return router.routeTaskIsComplete(input); }), "both inputs of 28037 must be connected");
}

void case892()
{
    checkMovedFanoutTree(false);
}
// Verify that the ordinary placement search can reconnect the full tree.
// Called by runRoutingEngineRegression() for 8.92_very_high_fanout_driver_moving_reroute_must_be_successful.
} // namespace routing_engines
