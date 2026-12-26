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
    const std::vector<RouteCutNode> takeoff(cuts.begin(), cuts.begin() + 2);
    const auto check_owners = [&]
    {
        for (size_t i = 0; i < victims.size(); ++i)
        {
            auto &binding = victims[i].net->routes[victims[i].binding_index];
            const auto *live = routeBindingStorage(binding);
            require(live && isRouteComplete(*live) && std::ranges::equal(*live, original[i], pnr::samePhysicalFragment),
                    "the uncommitted proof changed an existing route");
        }
        for (const auto &cut : cuts)
        {
            auto &tile = *checkpoint.device.getTile(cut.tile.x, cut.tile.y);
            const auto owners = findNetOwnersByNode(tile, cut.type, cut.node);
            require(!owners.empty() && std::ranges::none_of(owners, [&](const auto &owner)
                    { return owner.net == task.net; }), "a contested lease transferred before publication");
        }
    };
    // Check every displaced route and all four leases after each transaction.
    // Called by case898() after preview and after rejecting the complete requester.
    // Each binding stores its own physical route and all cut nodes have separate owner lists.
    require(findNetRouteCutVictims(takeoff).size() == 6, "expected six Takeoff branches");
    {
        const RouteReplacementBudget budget(moving_trace_budget);
        require(pnr::canTryPreemptingTakeoff(router, takeoff, std::span(requester).first(9), false),
                "the six shared Takeoff routes cannot reconnect from the preceding fragment");
        require(!RouteReplacementBudget::exhausted(), "the preview exhausted the Moving allowance");
    }
    check_owners();
    const auto preview = pnr::routeSearchCounts()[engine] - before;
    const auto &landing = original.back();
    require(landing.size() == 13 && landing[6].to == Coord{58,88} && landing[6].dst == 32 &&
            landing[7].jump == 240, "the last Landing owner must keep its incoming DST 32");
    const RouteReplacementBudget budget(moving_trace_budget);
    const bool accepted = pnr::commitPreparedRouteWithPreemption(requester, released,
        [&] { return router.replacePreemptedRoutes(task, cuts, requester); });
    const auto states = pnr::routeSearchCounts()[engine] - before - preview;
    std::cout << "Takeoff preview states=" << preview << " complete proof states=" << states << '\n';
    require(!accepted && !router.routeStageSearchCancelled() && !RouteReplacementBudget::exhausted() &&
            states == preview + 6 && states < moving_trace_budget && preview > 0 && preview <= moving_trace_budget,
            "the seventh route must refuse the cut from its retained arrival within the search limits");
    require(router.route_stats.preempt_success == 0 && !router.routeTaskIsComplete(task),
            "the failed proof published a partial transaction");
    check_owners();
}
// Prove the shared Takeoff and refuse the complete request when the seventh route would lose its previous JUMP.
// Called by runRoutingEngineRegression() for 8.98_moving_replays_shared_fanout_preemption.
} // namespace routing_engines
