#pragma once

#include <cstddef>

namespace pnr::route_detail
{

class RouteReplacementBudget
{
public:
    explicit RouteReplacementBudget(size_t work)
        : parent(current), remaining(work)
    {
        if (work != 0 && !parent)
            current = &remaining;
    }
    // Share the active allowance or start a new one for the current proof scope.
    // Called by RouteDesign::routeTaskOrFail(), RouteDesign::replacePreemptedRoutes(),
    // traceMovingConnectionImpl() and checkPlacedReplacementBudget().

    ~RouteReplacementBudget()
    {
        current = parent;
    }
    // Restore the enclosing proof allowance when the connection returns.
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

private:
    inline static thread_local size_t *current = nullptr;
    size_t *parent;
    size_t remaining;
};

} // namespace pnr::route_detail
