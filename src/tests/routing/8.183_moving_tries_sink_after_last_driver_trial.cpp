#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteSource.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8183()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).parent_path() /
                    "8.165_moving_keeps_driver_near_its_inputs.jsonl.gz");
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto sibling = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$31350");
    });
    // Locate the second sink served by the source of I4.
    // Called by case8183() before routing the captured request.
    require(sibling != checkpoint.insts.end() && trigger.from && trigger.to &&
            !router.routeTaskIsComplete(trigger), "missing original shared driver fixture");
    const auto at = [](const rtl::Inst &cell) { return std::pair{cell.coord, cell.pos}; };
    // Compare the original resource Tile and slot even when a source gains a passthrough.
    // Called by case8183() when saving and checking endpoints.
    const auto sink = at(*trigger.to);
    const auto driver = at(*trigger.from);
    const auto other = at(**sibling);
    struct Pending
    {
        Task request;
        bool fanout;
        size_t index;
        std::pair<Coord, int> source;
    };
    std::vector<Pending> pending;
    const auto save = [&](const auto &tasks, bool fanout)
    {
        for (size_t i = 0; i < tasks.size(); ++i)
        {
            const auto &task = tasks[i];
            if (task.to == trigger.from || (task.to == *sibling && task.to_port == "I1"))
            {
                require(task.from && !task.attempt && !router.routeTaskIsComplete(task),
                        "the original input must be unstarted");
                pending.push_back({task, fanout, i, at(*task.from)});
            }
        }
    };
    // Remember the unstarted requests for the driver and its shared input's sibling.
    // Called by case8183() for the original Trunks and Fanouts.
    // The connection and queue position are specific to each input.
    save(router.route_todo, false);
    save(router.fanout_route_todo, true);
    require(pending.size() == 7, "expected six driver inputs and one sibling input");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "failed to connect 31372/I1 after driver rejection: " + reason);
    require(at(*trigger.to) != sink && at(*trigger.from) == driver && at(**sibling) == other,
            "only 31372 should change position");
    for (const auto &[prior, fanout, index, source] : pending)
    {
        const auto &queue = fanout ? router.fanout_route_todo : router.route_todo;
        require(index < queue.size(), "lost a pending input");
        const auto &current = queue[index];
        auto physical = current;
        router.canonicalizeRouteTaskSource(physical);
        require(current.to == prior.to && current.to_port == prior.to_port && !current.attempt &&
                current.net_name == prior.net_name && !current.remove_after_pass &&
                at(*prior.from) == source &&
                rtl::sameRouteSource(prior.from, prior.from_port, physical.from, physical.from_port),
                "changed the pending connection on " + prior.to_port);
        const auto *route = pnr::findBoundRoute(physical.net, physical.from, physical.to, physical.from_port,
                                                physical.to_port, physical.net_name);
        require(!route || route->empty(), "left a partial route on " + prior.to_port);
    }
}
// Exercise independent sink placement after the driver has spent its last trial.
// Called by runRoutingEngineRegression() for 8.183_moving_tries_sink_after_last_driver_trial.
} // namespace routing_engines
