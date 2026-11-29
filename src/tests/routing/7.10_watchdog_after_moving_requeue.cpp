#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

// Resume progress sampling when Moving publishes new work after an empty queue.
// Called by runRoutingEngineRegression() for 7.10_watchdog_after_moving_requeue.
void case710()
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

} // namespace routing_engines
