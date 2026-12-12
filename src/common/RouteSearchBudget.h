#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <string_view>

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

    class Connection
    {
    public:
        using TimeoutHandler = void (*)(void *);
        static constexpr unsigned timeout_seconds = 10;

        Connection(TimeoutHandler report, void *request)
            : report(report), request(request)
        {
            if (!active)
            {
                const auto &configuration = clock();
                deadline = ticks(configuration) + timeout_seconds * configuration.ticks_per_second;
                active = this;
            }
        }
        // Start one wall-clock deadline for the outer connection and all of its nested work.
        // Called by RouteDesign::ActiveRouteRequest().

        Connection(const Connection &) = delete;
        Connection &operator=(const Connection &) = delete;

        ~Connection()
        {
            if (active == this)
                active = nullptr;
        }
        // End the connection deadline when the outer attempt unwinds.
        // Called when RouteDesign::ActiveRouteRequest leaves scope.

        static void stop()
        {
            if (active)
                active->deadline = 0;
        }
        // Stop charging elapsed time once routing has entered failure reporting.
        // Called by RouteDesign::failRouting().

    private:
        friend struct RouteSearchBudget;
        inline static thread_local Connection *active = nullptr;
        TimeoutHandler report;
        void *request;
        uint64_t deadline = 0;
    };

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
        if (!budget || budget->started)
            return !expired(budget);
        const auto now = ticks(clock());
        checkConnection(now);
        budget->start = now;
        budget->started = true;
        return true;
    }
    // Start the individual search clock and check the enclosing connection deadline.
    // Called by the recursive search engines at an expansion.

    static bool expired(RouteSearchBudget *budget)
    {
        if ((!Connection::active || !Connection::active->deadline) &&
            (!budget || !budget->started))
            return false;
        const auto &configuration = clock();
        const auto now = ticks(configuration);
        checkConnection(now);
        if (!budget || !budget->started)
            return false;
        if (!budget->timed_out)
        {
            const auto search_now = budget->paused_at ? budget->paused_at : now;
            budget->timed_out = search_now >= budget->start &&
                search_now - budget->start >= configuration.ticks_per_second;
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
    // Throw when the connection or individual search first reaches its deadline.
    // Called by the recursive engines, their root result checks and RouteDesign::routeStageSearchCancelled().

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
    static void checkConnection(uint64_t now)
    {
        auto *connection = Connection::active;
        if (!connection || !connection->deadline || now < connection->deadline)
            return;
        connection->deadline = 0;
        connection->report(connection->request);
        throw RouteSearchTimeout("routing failed: connection timeout after " +
                                 std::to_string(Connection::timeout_seconds) + " seconds");
    }
    // Report the expired connection once, before failure diagnostics run their own searches.
    // Called by enterSearch() and expired().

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

    // Use the invariant TSC when the CPU reports its frequency, otherwise use the steady clock.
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
            }
#endif
            return Clock{1'000'000'000, false};
        }();
        return configuration;
    }
};

} // namespace pnr
