#pragma once

#include "ElapsedClock.h"

#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <string_view>

namespace pnr
{

struct RouteSearchTimeout : std::runtime_error
{
    using std::runtime_error::runtime_error;
};

// Bound one search root and the recursive calls that use its budget.
struct RouteSearchBudget
{
    using Clock = scalepnr::ElapsedClock;
    using TimeoutHandler = void (*)(std::string_view);
    inline static thread_local TimeoutHandler report_timeout = nullptr;

    // Only a placement pass that holds its neighbors can return to a pass with child moves.
    enum class MovingTimeoutPolicy { hard, retry_search, retry_search_and_connection };
    inline static thread_local MovingTimeoutPolicy moving_timeout = MovingTimeoutPolicy::hard;
    struct FirstMovingAttemptTimeout : RouteSearchTimeout
    {
        using RouteSearchTimeout::RouteSearchTimeout;
    };

    class Connection
    {
    public:
        using TimeoutHandler = void (*)(void *);
        static constexpr unsigned default_timeout_seconds = 20;

        // Read the connection deadline once per process. Invalid values keep the production default.
        // Called by Connection(), startChildMovePass(), enterSearch(), checkConnection() and ActiveRouteRequest::failConnectionTimeout().
        static unsigned timeoutSeconds()
        {
            static const unsigned seconds = []
            {
                const char *raw = std::getenv("SCALEPNR_ROUTE_CONNECTION_TIMEOUT");
                if (!raw)
                    return default_timeout_seconds;
                const std::string_view input(raw);
                unsigned value = 0;
                const auto end = raw + input.size();
                const auto parsed = std::from_chars(raw, end, value);
                return parsed.ec == std::errc{} && parsed.ptr == end && value > 0 ? value : default_timeout_seconds;
            }();
            return seconds;
        }

        // Start the connection timer before the first search root takes over.
        // Called by RouteDesign::ActiveRouteRequest().
        Connection(TimeoutHandler report, void *request)
            : report(report), request(request)
        {
            if (!active)
            {
                deadline = Clock::now() + std::chrono::seconds(timeoutSeconds());
                active = this;
            }
        }

        Connection(const Connection &) = delete;
        Connection &operator=(const Connection &) = delete;

        // End the connection deadline when the outer attempt unwinds.
        // Called when RouteDesign::ActiveRouteRequest leaves scope.
        ~Connection()
        {
            if (active == this)
                active = nullptr;
        }

        // Stop charging elapsed time once routing has entered failure reporting.
        // Called by RouteDesign::failRouting().
        static void stop()
        {
            if (active)
                active->deadline = {};
        }

        // Give the outer move one fresh deadline whether the held pass failed or expired.
        // Called by MovingRollback::restartWithChildMoves() and RouteSearchBudget::checkConnection().
        static bool startChildMovePass()
        {
            if (!active || active->deadline == Clock::time_point{} || active->child_pass_started)
                return false;
            active->child_pass_started = true;
            active->deadline = Clock::now() + std::chrono::seconds(timeoutSeconds());
            return true;
        }

        // Exclude explicitly requested snapshot I/O from the live connection budget.
        // Called by RouteDesign::driverMoving() before its selected diagnostic attempt.
        template <typename Write>
        static void writeDiagnosticSnapshot(Write write)
        {
            auto *connection = active;
            if (!connection || connection->deadline == Clock::time_point{})
            {
                write();
                return;
            }

            const auto started = Clock::now();
            const auto deadline = connection->deadline;
            write();
            const auto finished = Clock::now();
            if (started < deadline && finished >= started)
                connection->deadline += finished - started;
        }

    private:
        friend struct RouteSearchBudget;
        inline static thread_local Connection *active = nullptr;
        TimeoutHandler report;
        void *request;
        Clock::time_point deadline{};
        bool child_pass_started = false;
    };

    static constexpr size_t default_state_limit = 32768;
    size_t states_left;

    // Give each root a fresh stack counter before its first expansion starts the clock.
    // Called by fast and local search roots, including nested searches.
    explicit RouteSearchBudget(std::string_view engine, size_t limit = default_state_limit)
        : states_left(limit), engine(engine)
    {
    }

    // Spend one state without refilling on recursion, STEP retries or repeated timer checks.
    // Called by fast searches, local searches and the root budget regression.
    bool consumeState()
    {
        if (!states_left)
            return false;
        --states_left;
        return true;
    }

    // Renew a live connection once per search root. Recursive expansions and STEP retries reuse its budget.
    // Called by enterExpansion(), RouteAnchorJoins, local searches, TraceRouteBackward and Moving searches.
    static bool enterSearch(RouteSearchBudget *budget)
    {
        if (!budget || budget->started)
            return !expired(budget);
        const auto now = Clock::now();
        checkConnection(now);
        if (auto *connection = Connection::active; connection && connection->deadline != Clock::time_point{})
            connection->deadline = now + std::chrono::seconds(Connection::timeoutSeconds());
        budget->start = now;
        budget->started = true;
        return true;
    }

    // Start each root immediately and check the timer every sixteen recursive expansions.
    // Called by TraceRouteForward::visitAllFastForward() and TraceRouteBackward::visitAllFastBackward().
    static bool enterExpansion(RouteSearchBudget *budget, bool root, size_t expanded)
    {
        if (root || !budget || !budget->started || (expanded & 15u) == 0)
            return enterSearch(budget);
        return !budget->timed_out;
    }

    // Check the enclosing connection and up to two search budgets with one clock reading.
    // Called by the recursive engines, their root result checks and failure handling.
    static bool expired(RouteSearchBudget *budget, RouteSearchBudget *other = nullptr)
    {
        if ((!Connection::active || Connection::active->deadline == Clock::time_point{}) &&
            (!budget || !budget->started) && (!other || !other->started))
            return false;
        const auto now = Clock::now();
        return expiredAt(now, budget) || (other != budget && checkSearch(other, now));
    }

    // Keep a separate counter in each scan. Root, callback and publication
    // boundaries always check the deadline directly.
    template<unsigned interval>
    class PeriodicProbeTimer
    {
        static_assert(interval > 0 && (interval & (interval - 1)) == 0);
    public:
        // Share a clock read across consecutive probes within one scan.
        // Called by expired() and replacePreemptionVictims().
        bool due()
        {
            return (++probes & (interval - 1)) == 0;
        }

        // Check the enclosing connection and any active search clocks together.
        // Called by the forward and backward traces, typed Landing, both join searches and Moving scans.
        bool expired(RouteSearchBudget *budget, RouteSearchBudget *other = nullptr)
        {
            return due() && RouteSearchBudget::expired(budget, other);
        }

    private:
        unsigned probes = 0;
    };

    using ProbeTimer = PeriodicProbeTimer<16>;
    using NodeProbeTimer = PeriodicProbeTimer<64>;

    // Apply the connection and search deadlines to the caller's current timestamp.
    // Called by expired(), Pause and RouteDesign::routeStageSearchCancelled().
    static bool expiredAt(Clock::time_point now, RouteSearchBudget *budget = nullptr)
    {
        checkConnection(now);
        return checkSearch(budget, now);
    }

private:
    // End a held placement pass or report a hard search timeout, excluding paused time.
    // Called by expired() and expiredAt().
    static bool checkSearch(RouteSearchBudget *budget, Clock::time_point now)
    {
        if (!budget || !budget->started)
            return false;
        if (!budget->timed_out)
        {
            const auto search_now = budget->paused_at != Clock::time_point{} ? budget->paused_at : now;
            budget->timed_out = search_now - budget->start >= std::chrono::seconds(1);
            if (budget->timed_out)
            {
                if (moving_timeout != MovingTimeoutPolicy::hard)
                    throw FirstMovingAttemptTimeout(std::string(budget->engine));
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

public:
    // Suspend the parent timer while a nested search or placement probe owns the call stack.
    // Called by the forward and backward traces and the occupied Landing proof.
    class Pause
    {
    public:
        // Stop the caller's timer after checking its deadline at the direction change.
        // Called before entering a nested route search or placement callback.
        explicit Pause(RouteSearchBudget *parent)
            : budget(parent && parent->started && parent->paused_at == Clock::time_point{} ? parent : nullptr)
        {
            if (budget)
            {
                const auto now = Clock::now();
                expiredAt(now, budget);
                budget->paused_at = now;
            }
        }

        Pause(const Pause &) = delete;
        Pause &operator=(const Pause &) = delete;

        // Resume charging only the parent search once control returns to it.
        // Called when the nested search or placement callback leaves scope.
        ~Pause()
        {
            if (budget)
            {
                const auto now = Clock::now();
                if (now >= budget->paused_at)
                    budget->start += now - budget->paused_at;
                budget->paused_at = {};
            }
        }

    private:
        RouteSearchBudget *budget;
    };

    // Report a timeout already observed by the search before route cleanup.
    // Called by TraceRouteForward::visitAllFastForward() after an interrupted search.
    static bool timedOut(const RouteSearchBudget *budget)
    {
        return budget && budget->timed_out;
    }

private:
    // Give an expired outer held pass one fresh deadline for child moves, otherwise report the failure.
    // Called by enterSearch() and expiredAt().
    static void checkConnection(Clock::time_point now)
    {
        auto *connection = Connection::active;
        if (!connection || connection->deadline == Clock::time_point{} || now < connection->deadline)
            return;
        if (moving_timeout == MovingTimeoutPolicy::retry_search_and_connection &&
            Connection::startChildMovePass())
            throw FirstMovingAttemptTimeout("connection");
        connection->deadline = {};
        connection->report(connection->request);
        throw RouteSearchTimeout("routing failed: connection timeout after " +
                                 std::to_string(Connection::timeoutSeconds()) + " seconds");
    }

    bool started = false;
    bool timed_out = false;
    Clock::time_point start{};
    Clock::time_point paused_at{};
    std::string_view engine;
};

} // namespace pnr
