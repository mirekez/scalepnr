#include "Mesh.h"
#include "RouteTaskTiming.h"

#include <sstream>

namespace routing_engines
{
namespace
{

// Resume progress sampling when Moving publishes new work after an empty queue.
// Called by case710() to check the watchdog's clock and queue accounting.
void checkRequeuedWatchdog()
{
    using namespace std::chrono_literals;
    pnr::RouteProgressWatchdog watchdog;
    const pnr::RouteProgressWatchdog::Clock::time_point start{};
    watchdog.reset(70, start, 1s, 1, 2);
    const auto drained = watchdog.observe(0, start + 1s);
    require(drained.sampled && drained.completed_tasks == 70 && !watchdog.enabled(),
            "Moving's watchdog did not go idle after the queue drained");

    const auto refilled = watchdog.observe(3, start + 9s);
    require(watchdog.enabled() && !refilled.sampled && !refilled.watchdog_expired,
            "the refilled Moving queue must start a new progress window");
    const auto first = watchdog.observe(3, start + 10s);
    require(first.sampled && first.start_tasks == 3 && first.low_progress_windows == 1 &&
                !first.watchdog_expired,
            "the watchdog did not measure the first full window of the replacement work");
    const auto stalled = watchdog.observe(3, start + 11s);
    require(stalled.watchdog_expired && stalled.low_progress_windows == 2,
            "the watchdog missed the stalled replacement work");
    require(watchdog.observe(0, start + 12s).watchdog_expired,
            "an idle observation cleared a latched stage failure");
}

// Record a Moving stall while its nested input and parent destination are active.
// Called by case710() to check the first deficient stage window.
void checkFirstStalledMovingWindow()
{
    using namespace std::chrono_literals;
    Mesh mesh;
    auto parent = connection(mesh, {0, 3}, {3, 3});
    parent.net_name = "moving_parent";
    auto input = connection(mesh, {0, 5}, {3, 5});
    input.net_name = "moving_input";
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage_name = "Moving destinations";
    router.route_progress_remaining_tasks = 3;
    using Clock = pnr::RouteProgressWatchdog::Clock;
    router.route_progress_watchdog.reset(3, Clock::now() - 60s, 60s, 1, 3);

    pnr::route_detail::TaskCongestionDiagnostic destination(router, parent, "Moving destination");
    pnr::route_detail::TaskCongestionDiagnostic trunk(router, input, "Moving Trunk input");
    require(!router.routeStageSearchCancelled(), "one stalled window cancelled Moving");
    std::ostringstream decisions;
    router.dumpFailureDecisions(decisions);
    const auto history = decisions.str();
    const auto child_report = history.find("operation='Moving Trunk input' net='moving_input'");
    const auto parent_report = history.find("operation='Moving destination' net='moving_parent'");
    require(history.contains("LOW_PROGRESS_TASK") && child_report < parent_report &&
                parent_report != std::string::npos,
            "the first stalled window lost the active input and its enclosing destination");
    const auto recorded = router.failure_decision_sequence;
    require(!router.routeStageSearchCancelled() && router.failure_decision_sequence == recorded,
            "polling inside the same window duplicated the Moving stall report");
}

} // namespace

// Keep the Moving watchdog active after a refill and record the route stack at the first stall.
// Called by runRoutingEngineRegression() for 7.10_watchdog_after_moving_requeue.
void case710()
{
    checkRequeuedWatchdog();
    checkFirstStalledMovingWindow();
}

} // namespace routing_engines
