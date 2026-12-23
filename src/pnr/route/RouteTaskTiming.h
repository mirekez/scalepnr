#pragma once

#include "ElapsedClock.h"
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>

namespace pnr
{

// Opt-in timing of one task and its nested proofs, never per-node output.
// Exclusive time excludes nested scopes; disabled scopes do not read the clock.
class RouteTaskTiming
{
  public:
    inline static thread_local RouteTaskTiming *current = nullptr;

    // Start a nested timing record for the selected route task and phase.
    // Called by TaskCongestionDiagnostic::TaskCongestionDiagnostic(), with calls in task_timing.cpp.
    RouteTaskTiming(std::string_view phase, std::string_view route = {})
        : parent(current), phase(phase),
          route(route.empty() && parent ? parent->route : route)
    {
        static const std::string selected = []
        {
            const char *value = std::getenv("SCALEPNR_PROFILE_TASK_NET");
            return value ? std::string(value) : std::string{};
        }();
        active = parent || (!selected.empty() && this->route.find(selected) !=
                                                     std::string_view::npos);
        if (!active)
            return;
        id = ++sequence;
        started = Clock::now();
        current = this;
        std::cout << "TASK_TIME_BEGIN id=" << id
                  << " parent=" << (parent ? parent->id : 0)
                  << " phase=" << std::quoted(phase)
                  << " route=" << std::quoted(this->route) << '\n';
    }

    // Report elapsed task time and restore the enclosing timing record.
    // Called on scope exit in TaskCongestionDiagnostic::TaskCongestionDiagnostic(), with calls in task_timing.cpp.
    ~RouteTaskTiming()
    {
        if (!active)
            return;
        const double seconds =
            std::chrono::duration<double>(Clock::now() - started).count();
        std::cout << "TASK_TIME_END id=" << id
                  << " parent=" << (parent ? parent->id : 0)
                  << " phase=" << std::quoted(phase)
                  << " route=" << std::quoted(route) << " seconds=" << seconds
                  << " exclusive_seconds=" << seconds - child_seconds
                  << " target=(" << x << ',' << y << ") pos=" << pos
                  << " anchor=(" << anchor_x << ',' << anchor_y
                  << ") dst=" << dst << " result=" << result
                  << " cached=" << cached << " expanded=" << expanded
                  << " edges=" << edges << " busy=" << busy
                  << " probes=" << probes << " pending=" << pending
                  << " forward_expanded=" << forward_expanded
                  << " region_hits=" << region_hits << '\n';
        if (parent)
            parent->child_seconds += seconds;
        current = parent;
    }

    // Prevent copying the active RouteTaskTiming scope.
    // A deleted overload has no call sites.
    RouteTaskTiming(const RouteTaskTiming &) = delete;
    // Prevent assignment of the active RouteTaskTiming scope.
    // A deleted overload has no call sites.
    RouteTaskTiming &operator=(const RouteTaskTiming &) = delete;

    // Report whether timing is active for this route-task scope.
    // Used in task_timing.cpp.
    bool enabled() const
    {
        return active;
    }

    int x = -1, y = -1, pos = -1, anchor_x = -1, anchor_y = -1, dst = -1;
    bool cached = false;
    std::string_view result = "returned";
    size_t expanded = 0, edges = 0, busy = 0, probes = 0, pending = 0,
           region_hits = 0;
    size_t forward_expanded = 0;

  private:
    using Clock = scalepnr::ElapsedClock;
    inline static thread_local size_t sequence = 0;
    RouteTaskTiming *parent;
    std::string_view phase, route;
    bool active = false;
    size_t id = 0;
    Clock::time_point started{};
    double child_seconds = 0;
};


struct RouteProgressSample
{
    bool sampled = false;
    bool watchdog_expired = false;
    size_t start_tasks = 0;
    size_t remaining_tasks = 0;
    size_t completed_tasks = 0;
    size_t required_tasks = 0;
    unsigned low_progress_windows = 0;
};

// After detection, finish a configurable number of whole outer attempts.
// Neither the interrupted attempt nor its nested input/probe work counts twice.
struct RouteWatchdogDiagnostics
{
    bool watchdog_detected = false;
    unsigned watchdog_attempts = 0;
    unsigned depth = 0;
    bool all_diagnostic_attempts_completed = false;

    // Arm diagnostic sampling once the watchdog detects stalled routing.
    // Called by RouteDesign::routeStageSearchCancelled(), with calls in moving_test.cpp and routing_test.cpp.
    void detect(unsigned attempts)
    {
        if (!watchdog_detected)
        {
            watchdog_detected = true;
            watchdog_attempts = attempts;
            all_diagnostic_attempts_completed = attempts != 0;
        }

    }

    // Mark entry to a routing attempt and count only the outer attempt.
    // Called by TaskCongestionDiagnostic::TaskCongestionDiagnostic(), with calls in routing_test.cpp.
    bool beginAttempt()
    {
        return depth++ == 0 && watchdog_detected && watchdog_attempts != 0;
    }

    // Record whether the outer diagnostic attempt finished its route.
    // Called by RouteDesign::finishWatchdogAttempt(), with calls in routing_test.cpp.
    bool endAttempt(bool counted, bool completed = false)
    {
        if (depth != 0)
            --depth;
        if (!counted || depth != 0 || watchdog_attempts == 0)
            return false;
        all_diagnostic_attempts_completed &= completed;
        --watchdog_attempts;
        return true;
    }

    // Check whether watchdog diagnostics have used their attempt allowance.
    // Called by RouteDesign::routeStageSearchCancelled(), with calls in routing_test.cpp.
    bool exhausted() const
    {
        return watchdog_detected && watchdog_attempts == 0;
    }

};

// Measure committed queue reduction in fixed windows. Several deficient
// windows are tolerated so one expensive route probe does not abort a stage.
class RouteProgressWatchdog
{
  public:
    using Clock = scalepnr::ElapsedClock;
    static constexpr unsigned default_low_progress_windows = 10;

    // Initialize the progress window for a routing stage.
    // Called by RouteDesign::resetRouteProgressWatchdog(), with calls in moving_test.cpp and routing_test.cpp.
    void
    reset(size_t remaining_tasks, Clock::time_point now,
          std::chrono::seconds window = std::chrono::seconds(60),
          unsigned required_percent = 1,
          unsigned allowed_low_progress_windows = default_low_progress_windows)
    {
        baseline_tasks = remaining_tasks;
        current_tasks = remaining_tasks;
        window_started = now;
        window_duration = window;
        progress_percent = std::max(1U, required_percent);
        low_progress_window_limit = std::max(1U, allowed_low_progress_windows);
        low_progress_windows = 0;
        watchdog_latched = false;
        active = remaining_tasks != 0;
    }

    void resumeAfterRecovery(size_t remaining_tasks, Clock::time_point now)
    {
        reset(remaining_tasks, now, window_duration, progress_percent,
              low_progress_window_limit);
    }
    // Start a fresh progress window with the stage's current sampling settings.
    // Called by RouteDesign::finishWatchdogAttempt() when every diagnostic route completes.

    // Measure queue reduction, resuming the observation window when work returns.
    // Called by RouteDesign::routeStageSearchCancelled(), with calls in routing_test.cpp and
    // 7.10_watchdog_after_moving_requeue.cpp.
    RouteProgressSample observe(size_t remaining_tasks, Clock::time_point now)
    {
        current_tasks = remaining_tasks;
        RouteProgressSample sample;
        if (watchdog_latched)
        {
            sample.watchdog_expired = true;
            sample.remaining_tasks = current_tasks;
            sample.low_progress_windows = low_progress_windows;
            return sample;
        }

        if (!active && current_tasks != 0)
        {
            baseline_tasks = current_tasks;
            window_started = now;
            low_progress_windows = 0;
            active = true;
        }

        if (!active || now - window_started < window_duration)
        {
            return sample;
        }

        sample.sampled = true;
        sample.start_tasks = baseline_tasks;
        sample.remaining_tasks = current_tasks;
        sample.completed_tasks =
            baseline_tasks > current_tasks ? baseline_tasks - current_tasks : 0;
        sample.required_tasks =
            std::max<size_t>(1, (baseline_tasks * progress_percent + 99) / 100);

        const auto elapsed_windows = static_cast<unsigned>(std::max<int64_t>(
            1, std::chrono::duration_cast<std::chrono::seconds>(now -
                                                                window_started)
                       .count() /
                   std::max<int64_t>(1, window_duration.count())));
        if (sample.completed_tasks >= sample.required_tasks)
        {
            low_progress_windows = 0;
        }

        else
        {
            low_progress_windows += elapsed_windows;
        }

        sample.low_progress_windows = low_progress_windows;
        sample.watchdog_expired =
            current_tasks != 0 &&
            low_progress_windows >= low_progress_window_limit;
        watchdog_latched = sample.watchdog_expired;

        baseline_tasks = current_tasks;
        window_started = now;
        active = current_tasks != 0;
        return sample;
    }

    // Indicate whether queue work keeps the watchdog active.
    // Used by 7.10_watchdog_after_moving_requeue.cpp.
    bool enabled() const
    {
        return active;
    }

    bool takeDiagnosticSample(Clock::time_point now)
    {
        if (!watchdog_latched || now - window_started < window_duration)
            return false;
        window_started = now;
        return true;
    }
    // Keep reporting active work once per window without rearming the watchdog.
    // Called by RouteDesign::routeStageSearchCancelled() and checkWatchdogDiagnosticRoutes().

    bool sampleDue(Clock::time_point now) const
    {
        return active && !watchdog_latched && now - window_started >= window_duration;
    }
    // Report when the caller needs a live queue count for the next progress sample.
    // Called by RouteDesign::routeStageSearchCancelled().

  private:
    size_t baseline_tasks = 0;
    size_t current_tasks = 0;
    Clock::time_point window_started{};
    std::chrono::seconds window_duration{60};
    unsigned progress_percent = 1;
    unsigned low_progress_window_limit = default_low_progress_windows;
    unsigned low_progress_windows = 0;
    bool watchdog_latched = false;
    bool active = false;
};

// Charge every scheduler iteration to its logical stage, including iterations
// that leave through an early continue before pass statistics are emitted.
class RouteStageTimeCharge
{
  public:
    // Start charging scheduler time to the current stage.
    // Called by RouteDesign::routeDesign(), with calls in repair_prefixes.cpp.
    explicit RouteStageTimeCharge(double &stage_seconds)
        : stage_seconds(stage_seconds), start(scalepnr::ElapsedClock::now())
    {
    }

    // Add elapsed time when a scheduler iteration leaves scope.
    // Called on scope exit in RouteDesign::routeDesign(), with calls in repair_prefixes.cpp.
    ~RouteStageTimeCharge()
    {
        finish();
    }

    // Add elapsed time once and return the charge.
    // Called by RouteDesign::routeDesign() and RouteStageTimeCharge::~RouteStageTimeCharge().
    double finish()
    {
        if (!active)
        {
            return elapsed;
        }

        elapsed = std::chrono::duration<double>(
                      scalepnr::ElapsedClock::now() - start)
                      .count();
        stage_seconds += elapsed;
        active = false;
        return elapsed;
    }

  private:
    double &stage_seconds;
    scalepnr::ElapsedClock::time_point start;
    double elapsed = 0.0;
    bool active = true;
};

// Return the time remaining in the routing stage, clamped at zero.
// Called by RouteDesign::routeDesign(), with calls in repair_prefixes.cpp.
inline double routeStageSecondsRemaining(double elapsed, double budget)
{
    return elapsed < budget ? budget - elapsed : 0.0;
}

// A logical stage has one cumulative budget across all of its re-entries.
// Called by RouteDesign::routeDesign(), with calls in repair_prefixes.cpp.
inline bool routeStageTimeoutIsFatal(double elapsed, double budget,
                                     bool tasks_remain)
{
    return elapsed >= budget && tasks_remain;
}

// Moving stages have no routing successor; Basic/Fanouts finalize their pass.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
inline bool routeStageEntryTimeoutRequiresFailure(bool timeout_reached,
                                                  bool terminal_stage)
{
    return timeout_reached && terminal_stage;
}

// A soft stage report must not prevent the already-selected routing handoff.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool routeStageTimeoutRequiresFailure(bool timeout_reached,
                                             bool can_handoff)
{
    return timeout_reached && !can_handoff;
}

// Soft stages report at pass finalization; terminal stages stop immediately.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool routeStageWatchdogRequiresFailure(bool watchdog_expired,
                                              bool terminal_stage)
{
    return watchdog_expired && terminal_stage;
}

} // namespace pnr

namespace pnr::route_detail
{

struct RouteStageReport
{
    bool started = false;
    bool timed_out = false;
    bool watchdog_expired = false;
    size_t passes = 0;
    size_t start_tasks = 0;
    size_t remaining_tasks = 0;
    size_t attempted = 0;
    size_t completed = 0;
    size_t active = 0;
    size_t advanced = 0;
    size_t changed = 0;
    size_t searches = 0;
    size_t pops = 0;
    size_t edge_trials = 0;
    size_t edge_accepted = 0;
    size_t reject_busy = 0;
    size_t reject_target = 0;
    size_t reject_deadend = 0;
    size_t preempt_attempts = 0;
    size_t preempt_success = 0;
    size_t preempt_complete_victims = 0;
    size_t preempt_partial_victims = 0;
    size_t preempt_removed_fragments = 0;
    size_t preempt_takeoff_complete_victims = 0;
    size_t preempt_takeoff_partial_victims = 0;
    size_t preempt_landing_complete_victims = 0;
    size_t preempt_landing_partial_victims = 0;
    size_t deadend_marks = 0;
    double seconds = 0.0;
};

inline constexpr size_t CLOCK_STAGE_INDEX = 0;
inline constexpr size_t CONSTANT_STAGE_INDEX = 1;
inline constexpr size_t BASIC_STAGE_INDEX = 2;
inline constexpr size_t MOVING_TRUNKS_STAGE_INDEX = 3;
inline constexpr size_t FANOUT_STAGE_INDEX = 4;
inline constexpr size_t MOVING_DESTINATIONS_STAGE_INDEX = 5;
inline constexpr size_t ROUTE_STAGE_COUNT = 6;

} // namespace pnr::route_detail
