#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteReplacementBudget.h"
#include "TraceRouteCommon.h"

#include <filesystem>
#include <iostream>

namespace routing_engines
{
namespace
{

// Build the captured requester route from its already mapped Takeoff to the sink pin.
// Called by case890() before proving the two replacement routes.
Route capturedRequester(Task &task)
{
    using namespace fpga;
    using pnr::route_detail::fillTilePinEndpoint;
    const Coord departure{54, 82}, intermediate{57, 81}, target{57, 79};

    Wire takeoff;
    takeoff.from = departure;
    takeoff.to = intermediate;
    takeoff.pos = pnr::route_detail::ROUTE_POS_SOURCE;
    takeoff.local = 164;
    takeoff.jump = 497;
    takeoff.dst = 498;

    Wire transit;
    transit.from = intermediate;
    transit.to = target;
    transit.pos = pnr::route_detail::ROUTE_POS_TRANSIT;
    transit.local = 498;
    transit.jump = 225;
    transit.dst = 225;

    Wire landing;
    landing.from = landing.to = target;
    landing.pos = pnr::route_detail::ROUTE_POS_TRANSIT;
    landing.local = 225;

    Wire pin;
    pin.type = Wire::WIRE_TILE_PIN;
    pin.from = pin.to = target;
    pin.local = 91;
    fillTilePinEndpoint(pin, *task.to, task.to_port, TILE_PIN_INPUT);
    return {takeoff, transit, landing, pin};
}

} // namespace

void case890()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &task = checkpoint.trigger;
    require(router.moving_trunks_stage && task.from->coord == Coord{55, 82} && task.from->pos == 76 &&
                task.to->coord == Coord{56, 79} && task.to_port == "I3",
            "fixture must start after placing the driver of the captured I3 input");

    const std::vector<RouteCutNode> cuts{
        {{54, 82}, CB_NODE_SRC, 497}, {{57, 81}, CB_NODE_DST, 498}};
    const auto victims = findNetRouteCutVictims(cuts);
    require(victims.size() == 2, "the captured Takeoff must displace two branches");
    std::vector<Route> original;
    for (const auto &victim : victims)
        original.push_back(*routeBindingStorage(victim.net->routes[victim.binding_index]));

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest active(router, task, true);
    const auto released = previewNetRouteCuts(victims, cuts, false);
    auto requester = capturedRequester(task);
    // Commit the requester only when both owners have complete replacement routes.
    // Called by case890() with an interrupted proof and a complete proof.
    const auto try_commit = [&]
    {
        return pnr::commitPreparedRouteWithPreemption(requester, released,
            [&] { return router.replacePreemptedRoutes(task, cuts, requester); });
    };
    {
        const RouteReplacementBudget interrupt_after_first_state(1);
        require(!try_commit() && RouteReplacementBudget::exhausted(),
                "a single state must interrupt the replacement before publication");
        for (size_t index = 0; index < victims.size(); ++index)
        {
            const auto &victim = victims[index];
            const auto &live = *routeBindingStorage(victim.net->routes[victim.binding_index]);
            require(std::ranges::equal(live, original[index], pnr::samePhysicalFragment),
                    "a failed proof changed an incumbent route");
        }
    }

    require(try_commit() && !router.routeStageSearchCancelled(),
            "Moving should prove both replacements within its full state allowance");
    prependSourceEndpoint(requester, *task.from, task.from_port);
    task.to->wires.push_back(std::move(requester));
    const auto index = attachNetRoute(*task.net, *task.to, task.to->wires.size() - 1,
                                    task.from, task.to, task.from_port, task.to_port, task.net_name);
    registerNetRouteTiles(*task.net, task.to->wires.back(), index);
    require(router.routeTaskIsComplete(task), "the requester did not retain its completed route");
    for (size_t i = 0; i < victims.size(); ++i)
    {
        const auto &victim = victims[i];
        const auto &live = *routeBindingStorage(victim.net->routes[victim.binding_index]);
        const auto path = traceToDriver(live);
        require(isRouteComplete(live) && !path.empty() && pnr::samePhysicalFragment(path.front(), original[i].front()) &&
                    pnr::samePhysicalFragment(live.back(), original[i].back()),
                "a displaced branch no longer connects its original endpoints");
    }
    for (const auto &cut : cuts)
    {
        auto &tile = *checkpoint.device.getTile(cut.tile.x, cut.tile.y);
        const auto owners = findNetOwnersByNode(tile, cut.type, cut.node);
        require(owners.size() == 1 && owners.front().net == task.net &&
                    owners.front().binding_index == index,
                "a displaced branch still owns the requester's Takeoff");
    }
    std::cout << "Moving proved both replacements for 12640/Q to 28547/I3 within its shared allowance.\n";
}
// Replay the captured replacement transaction with an interrupted proof and a complete proof.
// Called by runRoutingEngineRegression() for 8.90_moving_proves_captured_shared_takeoff_replacements.
} // namespace routing_engines
