#pragma once

#include <cstddef>

namespace pnr::route_detail
{

class FanoutReplacementBudget
{
public:
    explicit FanoutReplacementBudget(size_t work)
        : parent(current), remaining(work)
    {
        if (work != 0 && !parent)
            current = &remaining;
    }
    // Share one ordinary Fanout's replacement allowance across occupied candidates.
    // Called by RouteDesign::routeTaskOrFail() before its placed Fanout search.

    ~FanoutReplacementBudget()
    {
        current = parent;
    }
    // Restore the enclosing proof allowance when the connection returns.
    // Called on scope exit in RouteDesign::routeTaskOrFail().

    FanoutReplacementBudget(const FanoutReplacementBudget &) = delete;
    FanoutReplacementBudget &operator=(const FanoutReplacementBudget &) = delete;

    static size_t &workLeft(size_t &candidate_work)
    {
        return current ? *current : candidate_work;
    }
    // Select the active Fanout's remaining proof work, or a standalone candidate's allowance.
    // Called by replacePreemptionVictims().

private:
    inline static thread_local size_t *current = nullptr;
    size_t *parent;
    size_t remaining;
};

} // namespace pnr::route_detail
