#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RoutePreemption.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <format>
#include <utility>

namespace routing_engines
{
namespace
{
struct ObservedTrunk {};

struct IncumbentRoute
{
    rtl::Net *net;
    std::uint64_t id;
    std::vector<Wire> path;
};
}

void case893()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$1875") &&
                trigger.from_port == "O" && trigger.to && trigger.to_port == "I3" &&
                trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28682") &&
                trigger.to->coord == Coord{56, 91} && router.moving_input_cells.contains(trigger.to),
            "the checkpoint must start before Moving reconnects held input 28682/I3");
    const auto &takeoff = *checkpoint.device.getTile(32, 92);
    const auto &landing = *checkpoint.device.getTile(57, 91);
    const auto &replacement_start = *checkpoint.device.getTile(32, 97);
    bool occupied = false;
    bool observed = false;
    bool replacement_blocked = false;
    bool incumbents_kept = false;
    bool incumbents_replaced = false;
    std::vector<IncumbentRoute> incumbents;
    std::string observed_route;
    const std::vector<fpga::RouteCutNode> cuts{
        {takeoff.coord, fpga::CB_NODE_SRC, 240},
        {{32, 91}, fpga::CB_NODE_DST, 243},
        {landing.coord, fpga::CB_NODE_JOINT, 39},
        {landing.coord, fpga::CB_NODE_JOINT, 54},
    };
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (observed && entering)
            throw ObservedTrunk{};
        if (operation != "driverMoving" || task.to != trigger.to || task.to_port != "I3" ||
            task.from_port != "O")
            return;
        if (entering)
        {
            occupied = takeoff.cb.src_busy.nodes.testBit(240) &&
                       landing.cb.joint_busy.nodes.testBit(39) &&
                       landing.cb.joint_busy.nodes.testBit(54);
            replacement_blocked = replacement_start.cb.src_busy.nodes.testBit(4083);
            incumbents.clear();
            for (const auto &victim : fpga::findNetRouteCutVictims(cuts))
            {
                auto &binding = victim.net->routes[victim.binding_index];
                const auto *path = fpga::routeBindingStorage(binding);
                if (path && fpga::isRouteComplete(*path))
                    incumbents.push_back({victim.net, binding.route_id, traceToDriver(*path)});
            }
            return;
        }
        if (!router.routeTaskIsComplete(task))
            return;
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                               task.to_port, task.net_name);
        const auto requester = route ? traceToDriver(*route) : std::vector<Wire>{};
        const auto uses = [&](const auto &path, const fpga::RouteCutNode &node)
        {
            return fpga::routeUsesNode(path, *checkpoint.device.getTile(node.tile.x, node.tile.y),
                                       node.type, node.node, false, false);
        };
        // Resolve one actual departure or arrival on a complete route.
        // Called by the observer for the requester and both incumbent paths.
        const bool took_occupied_source = uses(requester, cuts[0]) || uses(requester, cuts[1]);
        const bool took_occupied_landing = uses(requester, cuts[2]) || uses(requester, cuts[3]);
        const auto verify_incumbent = [&](const auto &owner)
        {
            const auto position = owner.net->findRouteBindingById(owner.id);
            if (position >= owner.net->routes.size())
                return false;
            const auto *path = fpga::routeBindingStorage(owner.net->routes[position]);
            if (!path || !fpga::isRouteComplete(*path))
                return false;
            const auto live = traceToDriver(*path);
            bool displaced = false;
            for (const auto &node : cuts)
            {
                if (!uses(requester, node))
                    continue;
                if (uses(live, node))
                    return false;
                displaced |= uses(owner.path, node);
            }
            if (!displaced)
                return pnr::samePhysicalPath(owner.path, live);
            return !pnr::samePhysicalPath(owner.path, live) &&
                pnr::samePhysicalFragment(owner.path.front(), live.front()) &&
                pnr::samePhysicalFragment(owner.path.back(), live.back()) &&
                std::ranges::all_of(live, [](const Wire &fragment)
                {
                    return fragment.type != Wire::WIRE_ROUTE_EDGE ||
                        pnr::numericRouteEdgeExists(fragment);
                });
        };
        // Check each incumbent's original path or its completed replacement at the same endpoints.
        // Called by the observer after the selected driver route becomes live.
        // Each endpoint can have a different owner and an independent replacement.
        const bool both_owners_complete =
            incumbents.size() == 2 && std::ranges::all_of(incumbents, verify_incumbent);
        const bool paired = took_occupied_source && took_occupied_landing;
        incumbents_kept = route && requester.size() <= 78 && !took_occupied_source &&
            !took_occupied_landing && both_owners_complete;
        incumbents_replaced = route && requester.size() <= (paired ? 9u : 78u) &&
            (took_occupied_source || took_occupied_landing) && both_owners_complete;
        observed_route = std::format("{} {}/{} ({},{})/{} -> ({},{})/{}, fragments={}, expected_takeoff={}, expected_landing={} incumbents={} verified={}",
            task.net_name, task.from->makeName(FULL_NAME_LIMIT), task.from_port,
            task.from->coord.x, task.from->coord.y, task.from->pos,
            task.to->coord.x, task.to->coord.y, task.to->pos, route ? route->size() : 0,
            took_occupied_source, took_occupied_landing, incumbents.size(), both_owners_complete);
        observed = true;
    };
    // Observe the committed driver retrace and stop before its enclosing move starts another connection.
    // Called by TaskCongestionDiagnostic when a routing call enters or exits.
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    try
    {
        pnr::RouteDesign::MovingConnectionFailure failure;
        router.routeWithDriverMoving(trigger, nullptr, nullptr, nullptr, nullptr, nullptr, &failure);
    }
    catch (const ObservedTrunk &)
    {
    }

    require(occupied, "the original Takeoff and both Landing JOINTs must be occupied");
    const bool refused_both_cuts = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
            event.contains("28682.A[3]") && event.contains("occupied_landing=true occupied_takeoff=true");
    });
    // Check that the fixture reached the paired replacement proof before using the fallback.
    // Called by case893() on the recorded routing decisions.
    require(observed && !router.routeStageSearchCancelled(),
            "Moving must finish the 28682/I3 connection. Observed " + observed_route);
    if (replacement_blocked)
        require(refused_both_cuts && incumbents_kept,
                "Moving must reject paired preemption when the Takeoff replacement is blocked. " + observed_route);
    else
        require(incumbents_kept || incumbents_replaced,
                "Each occupied node needs a complete replacement for its owner. " + observed_route);
}
// Check both incumbent routes while reconnecting the held I3 input from its captured placement.
// Called by runRoutingEngineRegression() for 8.93_moving_retraces_two_occupied_endpoints.
} // namespace routing_engines
