#include "ElapsedClock.h"
#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteDiagnostic.h"
#include "RouteTaskObserver.h"
#include <utility>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace routing_engines
{
namespace
{
Route siblingRoute(const Task &input)
{
    for (const auto &binding : input.net->routes)
    {
        if (!binding.to || binding.to_port != "I5" ||
            !binding.to->makeName(pnr::route_detail::FULL_NAME_LIMIT).ends_with("$28920"))
            continue;
        const auto *route = pnr::findBoundRoute(input.net, input.from, binding.to, input.from_port,
                                                 binding.to_port, binding.route_name);
        require(route && fpga::isRouteComplete(*route), "the existing 15778/Q to 28920/I5 route was lost");
        return *route;
    }
    throw std::runtime_error("missing 28920/I5 binding on the captured driver");
}
// Require the sibling to stay connected to the same driver across the move.
// Called by case8100() before and after routeWithDriverMoving().
// Each binding identifies its sink by instance and port, which cannot be selected by a routing mask.

Task restoreInputProtections(pnr::RouteDesign &router, rtl::Inst &sink)
{
    const auto inputs = router.movingInputTasks(sink);
    const auto trigger = std::ranges::find(inputs, "I4", &Task::to_port);
    require(inputs.size() == 5 && trigger != inputs.end() && router.routeTaskIsComplete(*trigger),
            "expected all five inputs with the triggering I4 route already connected");
    for (const auto &task : inputs)
        router.preemption_protected_source_keys.insert(pnr::sourceRouteKey(task.from, task.from_port));
    return *trigger;
}
// Recreate the source protections held by moveInputSources() when it called the driver search.
// Called by case8100() after restoring the physical input bindings.
// Each protected source needs the restored instance address and port, which a node mask cannot encode.
} // namespace

void case8100()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &input = checkpoint.trigger;
    require(input.from->makeName(FULL_NAME_LIMIT).ends_with("$15778") && input.from_port == "Q" &&
                input.to->makeName(FULL_NAME_LIMIT).ends_with("$37529") && input.to_port == "I0",
            "expected the first driver search for 15778/Q to 37529/I0");
    const auto held_sink = [&]
    {
        return input.to->coord == Coord{59, 87} && input.to->pos == 139;
    };
    // Check that the caller still holds 37529 at its first attempted placement.
    // Called by case8100() at the boundaries of the timed search.
    require(input.from->coord == Coord{61, 87} && input.from->pos == 132 &&
                held_sink() && router.moving_input_cells.contains(input.to) &&
                !router.routeTaskIsComplete(input), "expected 37529 held at the first placement with I0 unfinished");
    const auto sibling = siblingRoute(input);
    const auto saved_protections = router.preemption_protected_source_keys;
    const on_return restore([&] { router.preemption_protected_source_keys = saved_protections; });
    const auto trigger = restoreInputProtections(router, *input.to);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    size_t rejected = 0, occupied_takeoffs = 0;
    auto counted = router.failure_decision_sequence;
    const auto count_decisions = [&](const Task &, std::string_view, bool)
    {
        const auto end = router.failure_decision_sequence;
        require(end - counted <= router.failure_decisions.size(),
                "replacement history wrapped within one routing operation");
        while (counted < end)
        {
            const auto &event = router.failure_decisions[counted++ % router.failure_decisions.size()];
            if (!event.contains("TRUNK_LEASE_REJECT phase=replacement_proof") ||
                !event.contains(input.net_name) || !event.contains("occupied_landing=true"))
                continue;
            ++rejected;
            occupied_takeoffs += event.contains("occupied_takeoff=true");
        }
    };
    // Count replacement rejections before the bounded decision history overwrites them.
    // Called by RouteTaskObserver at task boundaries and by case8100() on return.
    // Each new decision has its own sequence, connection name and rejection reason.
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback observer(count_decisions);
    const auto *old = std::exchange(RouteTaskObserver::current, &observer);
    const on_return restore_observer([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, trigger, true);
    const auto before = pnr::routeSearchCounts();
    const auto start = scalepnr::ElapsedClock::now();
    const bool connected = router.routeWithDriverMoving(input, nullptr, &reason, nullptr, nullptr,
                                                         nullptr, &failure);
    const auto elapsed = scalepnr::ElapsedClock::now() - start;
    const auto after = pnr::routeSearchCounts();
    count_decisions(input, {}, false);
    constexpr auto replacement = static_cast<size_t>(pnr::RouteSearchEngine::preemption_replacement);
    std::cout << "15778/Q to 37529/I0 rejected=" << rejected
              << " occupied_takeoffs=" << occupied_takeoffs
              << " replacement_states=" << after[replacement] - before[replacement]
              << " elapsed_ms=" << std::chrono::duration<double, std::milli>(elapsed).count()
              << " reason=" << reason << '\n';
    require(!router.routeStageSearchCancelled() && !router.route_stage_failed,
            "the held input search must return before its deadline");
    if (!connected)
    {
        require(!failure.published_move && router.route_stats.preempt_success == 0 &&
                    input.from->coord == Coord{61, 87} && input.from->pos == 132 && held_sink() &&
                    !router.routeTaskIsComplete(input), "a rejected move left the driver or routes changed");
        expectPath(siblingRoute(input), sibling);
        throw std::runtime_error("Moving failed to connect 15778/Q to the held 37529/I0");
    }
    require(held_sink() && router.routeTaskIsComplete(input) && router.routeTaskIsComplete(trigger),
            "Moving must connect I0 without losing I4 or moving the held sink");
    siblingRoute(input);
}
// Replay the held input search and check its final route and replacement rejections.
// Called by runRoutingEngineRegression() for 8.100_moving_replays_rejected_input_preemptions.
// The ordered decisions distinguish repeated attempts at the same site that a node mask would merge.
} // namespace routing_engines
