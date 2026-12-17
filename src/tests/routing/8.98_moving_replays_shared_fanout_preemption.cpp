#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteDiagnostic.h"
#include "RouteReplacementBudget.h"
#include "TraceRouteCommon.h"

#include <algorithm>
#include <filesystem>
#include <iostream>

namespace routing_engines
{
namespace
{
using namespace fpga;
using namespace pnr::route_detail;

Route capturedInputRoute(const Task &task)
{
    Route route;
    const auto append = [&](Coord from, Coord to, int incoming, int src, int dst)
    {
        auto &edge = route.emplace_back();
        edge.from = from;
        edge.to = to;
        edge.pos = route.size() == 1 ? ROUTE_POS_SOURCE : ROUTE_POS_TRANSIT;
        edge.local = incoming;
        edge.jump = edge.route_jump = src;
        edge.dst = dst;
    };
    // Restore a compact fragment using the captured SRC and resolved DST.
    // Called by capturedInputRoute() for the ten JUMPs and final Landing.
    append({53,90}, {49,86}, 160, 3265, 3265);
    append({49,86}, {50,86}, 3265, 256, 256);
    append({50,86}, {53,86}, 256, 257, 259);
    append({53,86}, {54,86}, 259, 256, 256);
    append({54,86}, {58,86}, 256, 1024, 1024);
    append({58,86}, {54,90}, 1024, 3136, 3136);
    append({54,90}, {50,94}, 3136, 3136, 3136);
    append({50,94}, {58,94}, 3136, 1792, 1792);
    append({58,94}, {58,88}, 1792, 160, 160);
    append({58,88}, {58,87}, 160, 240, 243);
    append({58,87}, {58,87}, 243, -1, -1);
    auto &pin = route.emplace_back();
    pin.type = Wire::WIRE_TILE_PIN;
    pin.from = pin.to = {58,87};
    pin.local = 113;
    pin.pos = task.to->pos;
    fillTilePinEndpoint(pin, *task.to, task.to_port, TILE_PIN_INPUT);
    return route;
}
// Reconstruct the proposed I0 connection at entry to the fourteenth replacement proof.
// Called by case898() after loading the placed driver and sink.
} // namespace

void case898()
{
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &task = checkpoint.trigger;
    auto &router = checkpoint.tech.route;
    require(router.moving_trunks_stage && task.from->coord == Coord{52,90} && task.from->pos == 204 &&
                task.to->coord == Coord{59,87} && task.to->pos == 139 &&
                task.from_port == "Q" && task.to_port == "I0" &&
                task.from->makeName(FULL_NAME_LIMIT).ends_with("$15778") &&
                task.to->makeName(FULL_NAME_LIMIT).ends_with("$37529"),
            "expected the proposed placement of 15778/Q for 37529/I0");
    const std::vector<RouteCutNode> cuts{
        {{53,90}, CB_NODE_SRC, 3265}, {{49,86}, CB_NODE_DST, 3265},
        {{58,87}, CB_NODE_DST, 243}, {{58,88}, CB_NODE_SRC, 240}};
    const auto victims = findNetRouteCutVictims(cuts);
    require(victims.size() == 7, "expected six shared Takeoff branches and one Landing owner");
    constexpr std::array sinks{"$37281", "$28860", "$28869", "$37305", "$28943", "$28978", "$28122"};
    std::vector<Route> original;
    for (size_t i = 0; i < victims.size(); ++i)
    {
        auto &binding = victims[i].net->routes[victims[i].binding_index];
        const auto *route = routeBindingStorage(binding);
        require(route && isRouteComplete(*route) && binding.to->makeName(FULL_NAME_LIMIT).ends_with(sinks[i]) &&
                    binding.from->makeName(FULL_NAME_LIMIT).ends_with(i < 6 ? "passthrough$107" : "passthrough$26"),
                "unexpected owner or connection order at the captured cut");
        original.push_back(*route);
    }
    auto requester = capturedInputRoute(task);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest active(router, task, true);
    const auto released = previewNetRouteCuts(victims, cuts, false);
    constexpr auto engine = static_cast<size_t>(pnr::RouteSearchEngine::preemption_replacement);
    const auto before = pnr::routeSearchCounts()[engine];
    const RouteReplacementBudget budget(moving_trace_budget);
    const bool accepted = pnr::commitPreparedRouteWithPreemption(requester, released,
        [&] { return router.replacePreemptedRoutes(task, cuts, requester); });
    const auto states = pnr::routeSearchCounts()[engine] - before;
    std::cout << "captured accepted=" << accepted << " replacement_states=" << states << '\n';
    require(!router.routeStageSearchCancelled() && states <= moving_trace_budget,
            "attempt exceeded its normal Moving limits");
    if (!accepted)
    {
        for (size_t i = 0; i < victims.size(); ++i)
        {
            auto &binding = victims[i].net->routes[victims[i].binding_index];
            const auto *live = routeBindingStorage(binding);
            require(live && std::ranges::equal(*live, original[i], pnr::samePhysicalFragment),
                    "the rejected proof changed an existing route");
        }
        require(router.route_stats.preempt_success == 0, "failed proof committed a replacement");
    }
    require(accepted, "attempt 14 must replace all seven displaced routes within the Moving budget");
    prependSourceEndpoint(requester, *task.from, task.from_port);
    task.to->wires.push_back(std::move(requester));
    const auto index = attachNetRoute(*task.net, *task.to, task.to->wires.size() - 1,
                                    task.from, task.to, task.from_port, task.to_port, task.net_name);
    registerNetRouteTiles(*task.net, task.to->wires.back(), index);
    require(router.routeTaskIsComplete(task) && router.route_stats.preempt_success == 7,
            "the proposed input and all seven replacements must commit together");
    for (size_t i = 0; i < victims.size(); ++i)
    {
        auto &binding = victims[i].net->routes[victims[i].binding_index];
        const auto *live = routeBindingStorage(binding);
        require(live && isRouteComplete(*live) && pnr::samePhysicalFragment(traceToDriver(*live).front(), original[i].front()) &&
                    pnr::samePhysicalFragment(live->back(), original[i].back()),
                "a displaced branch lost an original endpoint");
    }
    for (const auto &cut : cuts)
    {
        auto &tile = *checkpoint.device.getTile(cut.tile.x, cut.tile.y);
        const auto owners = findNetOwnersByNode(tile, cut.type, cut.node);
        require(owners.size() == 1 && owners.front().net == task.net && owners.front().binding_index == index,
                "the requester must exclusively own each contested node");
    }
}
// Require one production preemption to preserve all seven connections and transfer the four cuts.
// Called by runRoutingEngineRegression() for 8.98_moving_replays_shared_fanout_preemption.
} // namespace routing_engines
