#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#if (defined(__i386__) || defined(__x86_64__)) && (defined(__GNUC__) || defined(__clang__))
#include <cpuid.h>
#include <x86intrin.h>
#endif

namespace pnr
{

struct RouteSearchTimeout : std::runtime_error
{
    using std::runtime_error::runtime_error;
};

// Bound one search root and the recursive calls that use its budget.
struct RouteSearchBudget
{
    using SteadyClock = std::chrono::steady_clock;
    using TimeoutHandler = void (*)(std::string_view);
    inline static thread_local TimeoutHandler report_timeout = nullptr;

    explicit RouteSearchBudget(std::string_view engine)
        : engine(engine)
    {
    }
    // Name the search before its first expansion starts the clock.
    // Called by fast, full and local search roots.

    // Start on the first recursive expansion and report whether search may continue.
    // Called by the fast traces, RouteEndpoints and Repair.
    static bool enterSearch(RouteSearchBudget *budget)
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

    static bool expired(RouteSearchBudget *budget)
    {
        if (!budget || !budget->started)
            return false;
        if (!budget->timed_out)
        {
            const auto &configuration = clock();
            const auto now = budget->paused_at ? budget->paused_at : ticks(configuration);
            budget->timed_out = now >= budget->start && now - budget->start >= configuration.ticks_per_second;
            if (budget->timed_out)
            {
                std::fprintf(stderr, "ROUTE_SEARCH_TIMEOUT engine=%.*s limit_ms=1000\n",
                             static_cast<int>(budget->engine.size()), budget->engine.data());
                if (report_timeout)
                    report_timeout(budget->engine);
                throw RouteSearchTimeout("routing failed: search timeout after 1 second in " +
                                         std::string(budget->engine));
            }
        }

        return budget->timed_out;
    }
    // Throw on the first expiration without starting an idle attempt.
    // Called by the recursive engines and their root result checks.

    // Suspend the parent timer while a nested search or placement probe owns the call stack.
    // Called by the forward and backward traces and the occupied Grounding proof.
    class Pause
    {
    public:
        explicit Pause(RouteSearchBudget *parent)
            : budget(parent && parent->started && !parent->paused_at ? parent : nullptr)
        {
            if (budget)
            {
                expired(budget);
                budget->paused_at = ticks(clock());
            }
        }
        // Stop the caller's timer after checking its deadline at the direction change.
        // Called before entering a nested route search or placement callback.

        Pause(const Pause &) = delete;
        Pause &operator=(const Pause &) = delete;

        ~Pause()
        {
            if (budget)
            {
                const auto now = ticks(clock());
                if (now >= budget->paused_at)
                    budget->start += now - budget->paused_at;
                budget->paused_at = 0;
            }
        }
        // Resume charging only the parent search once control returns to it.
        // Called when the nested search or placement callback leaves scope.

    private:
        RouteSearchBudget *budget;
    };

    // Report a timeout already observed by the search before route cleanup.
    // Called by TraceRouteForward::next() after an interrupted search.
    static bool timedOut(const RouteSearchBudget *budget)
    {
        return budget && budget->timed_out;
    }

private:
    bool started = false;
    bool timed_out = false;
    uint64_t start = 0;
    uint64_t paused_at = 0;
    std::string_view engine;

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
    // Called the first time enterSearch() starts a search.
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
