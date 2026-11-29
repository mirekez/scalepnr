#pragma once

#include <chrono>
#include <cstdint>
#include <thread>

#if (defined(__i386__) || defined(__x86_64__)) && (defined(__GNUC__) || defined(__clang__))
#include <cpuid.h>
#include <x86intrin.h>
#endif

namespace pnr
{

// Bound the elapsed search time of one routing attempt and its nested calls.
struct RouteNetBudget
{
    using SteadyClock = std::chrono::steady_clock;
    using TimeoutHandler = void (*)();

    explicit RouteNetBudget(TimeoutHandler report_timeout = nullptr)
        : report_timeout(report_timeout)
    {
    }
    // Set the attempt's optional expiration reporter without starting its clock.
    // Called by BlockingRouteRepair and standalone routing tests.

    // Start on the first recursive expansion and report whether search may continue.
    // Called by the fast traces, Docking and Repair.
    static bool enterSearch(RouteNetBudget *budget)
    {
        if (!budget)
            return true;
        if (!budget->started)
        {
            budget->start = ticks(clock());
            budget->started = true;
            return true;
        }

        return !expired(budget);
    }

    static bool expired(RouteNetBudget *budget)
    {
        if (!budget || !budget->started)
            return false;
        if (!budget->timed_out)
        {
            const auto &configuration = clock();
            const auto now = ticks(configuration);
            budget->timed_out = now >= budget->start && now - budget->start >= configuration.ticks_per_second;
            if (budget->timed_out && budget->report_timeout)
                budget->report_timeout();
        }

        return budget->timed_out;
    }
    // Observe and report the first expiration without starting an idle attempt.
    // Called by recursive searches and RouteDesign::routeStageSearchCancelled().

    // Report a timeout already observed by the search before route cleanup.
    // Called by forward tracing, BlockingRouteRepair::finish() and RouteDesign::failRouting().
    static bool timedOut(const RouteNetBudget *budget)
    {
        return budget && budget->timed_out;
    }

private:
    bool started = false;
    bool timed_out = false;
    uint64_t start = 0;
    TimeoutHandler report_timeout;

    struct Clock
    {
        uint64_t ticks_per_second;
        bool use_tsc;
    };

    // Read the configured elapsed-time counter.
    // Called by enterSearch() and expired().
    static uint64_t ticks(const Clock &configuration)
    {
#if (defined(__i386__) || defined(__x86_64__)) && (defined(__GNUC__) || defined(__clang__))
        if (configuration.use_tsc)
            return __rdtsc();
#else
        (void)configuration;
#endif
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            SteadyClock::now().time_since_epoch()).count();
    }

    // Convert one second to invariant TSC ticks, with a steady-clock fallback.
    // Called the first time enterSearch() starts an attempt.
    static const Clock &clock()
    {
        static const Clock configuration = []
        {
#if (defined(__i386__) || defined(__x86_64__)) && (defined(__GNUC__) || defined(__clang__))
            unsigned eax, ebx, ecx, edx;
            if (__get_cpuid(0x80000007, &eax, &ebx, &ecx, &edx) && (edx & (1U << 8)))
            {
                if (__get_cpuid(0x15, &eax, &ebx, &ecx, &edx) && eax && ebx && ecx)
                    return Clock{static_cast<uint64_t>(ecx) * ebx / eax, true};

                constexpr Clock tsc{0, true};
                const auto start = SteadyClock::now();
                const auto first = ticks(tsc);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                const auto last = ticks(tsc);
                const auto elapsed = std::chrono::duration<double>(SteadyClock::now() - start).count();
                if (last > first && elapsed > 0)
                    return Clock{static_cast<uint64_t>((last - first) / elapsed), true};
            }
#endif
            return Clock{1'000'000'000, false};
        }();
        return configuration;
    }
};

} // namespace pnr
