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
    // Share a placed search allowance across its occupied candidates.
    // Called by RouteDesign::routeTaskOrFail() before its placed search.

    ~RouteReplacementBudget()
    {
        current = parent;
    }
    // Restore the enclosing proof allowance when the connection returns.
    // Called on scope exit in RouteDesign::routeTaskOrFail().

    RouteReplacementBudget(const RouteReplacementBudget &) = delete;
    RouteReplacementBudget &operator=(const RouteReplacementBudget &) = delete;

    static size_t &workLeft(size_t &candidate_work)
    {
        return current ? *current : candidate_work;
    }
    // Use the active placed search's remaining work, with a per-candidate default.
    // Called by replacePreemptionVictims().

private:
    inline static thread_local size_t *current = nullptr;
    size_t *parent;
    size_t remaining;
};

} // namespace pnr::route_detail
