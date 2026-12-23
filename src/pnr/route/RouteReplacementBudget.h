#pragma once

#include <cstddef>
#include <utility>

namespace pnr::route_detail
{

class RouteReplacementBudget
{
public:
    enum class Limit { inherit, cap };

    static size_t *exchangeWork(size_t *work)
    {
        return std::exchange(current, work);
    }
    // Suspend or resume the caller's replacement allowance around independent searches.
    // Called by movePreemptedEndpoints() and its existing cleanup callback.

    explicit RouteReplacementBudget(size_t work, Limit limit = Limit::inherit)
        : parent(current), remaining(work)
    {
        if (work != 0 && !parent)
            current = &remaining;
        if (parent && limit == Limit::cap && work < *parent)
        {
            reserved = *parent - work;
            *parent = work;
        }
    }
    // Use the current replacement allowance, cap its use for a nested probe, or start a new one.
    // Called by RouteDesign::routeTaskOrFail(), RouteDesign::replacePreemptedRoutes(),
    // traceMovingConnectionImpl() and checkPlacedReplacementBudget().

    ~RouteReplacementBudget()
    {
        if (reserved)
            *parent += reserved;
        current = parent;
    }
    // Return the reserved work after charging the work consumed in a capped probe.
    // Called on scope exit in RouteDesign::routeTaskOrFail(), RouteDesign::replacePreemptedRoutes(),
    // traceMovingConnectionImpl() and checkPlacedReplacementBudget().

    RouteReplacementBudget(const RouteReplacementBudget &) = delete;
    RouteReplacementBudget &operator=(const RouteReplacementBudget &) = delete;

    static size_t &workLeft(size_t &candidate_work)
    {
        return current ? *current : candidate_work;
    }
    // Use the active scope's remaining work, with a fallback for unscoped proofs.
    // Called by replacePreemptionVictims().

    static bool exhausted()
    {
        return current && *current == 0;
    }
    // Report when the active transit replacement allowance has no states left.
    // Called by the occupied Landing and Takeoff probes in traceMovingConnectionImpl() and by preemptTakeoff().

private:
    inline static thread_local size_t *current = nullptr;
    size_t *parent;
    size_t remaining;
    size_t reserved = 0;
};

} // namespace pnr::route_detail
