#pragma once

#include "Mesh.h"
#include "RouteHelpers.h"

namespace routing_engines
{
// A captured Trunks request may finish without moving the other endpoint.
// Preserve its existing requests for inputs that have never started.
class UnstartedInputs
{
    struct Request
    {
        size_t index;
        Task queued;
        Task physical;
        fpga::Coord source;
        int slot;
    };
    const std::vector<Task> &requests;
    const fpga::Coord sink;
    const int slot;
    std::vector<Request> before;

    static bool hasFragments(const Task &input)
    {
        const auto *path = pnr::findBoundRoute(input.net, input.from, input.to, input.from_port,
                                               input.to_port, input.net_name);
        return path && !path->empty();
    }
    // A partly routed connection is already active even if its attempt count is zero.
    // Called by UnstartedInputs() and unchanged().

public:
    UnstartedInputs(pnr::RouteDesign &router, rtl::Inst &cell, const std::vector<Task> &queue)
        : requests(queue), sink(cell.coord), slot(cell.pos)
    {
        for (size_t i = 0; i < queue.size(); ++i)
        {
            const auto &task = queue[i];
            if (task.to != &cell || !task.from || task.attempt || task.remove_after_pass)
                continue;
            auto physical = task;
            router.canonicalizeRouteTaskSource(physical);
            if (!router.routeTaskIsComplete(physical) && !hasFragments(physical))
                before.push_back({i, task, physical, physical.from->coord, physical.from->pos});
        }
    }
    // Record only unstarted requests on this cell before the outer move begins.
    // Called by case8111(), case8125(), case8133(), case8162(), case8165() and case8168().
    // The queue contains distinct connections and the position of each matters.

    bool unchanged(const Task &input) const
    {
        for (const auto &original : before)
        {
            if (!pnr::route_detail::sameRouteTask(original.physical, input) || original.index >= requests.size())
                continue;
            const auto &now = requests[original.index];
            return pnr::route_detail::sameRouteTask(original.queued, now) && !now.attempt &&
                   !now.remove_after_pass && now.fanout == original.queued.fanout &&
                   input.from->coord == original.source && input.from->pos == original.slot &&
                   now.to->coord == sink && now.to->pos == slot && !hasFragments(input);
        }
        return false;
    }
    // An unfinished input must still have its original request and both original placements.
    // Called by case8111(), case8125(), case8133(), case8162(), case8165() and case8168().
    // Compare each saved request by connection identity and queue position.
};
} // namespace routing_engines
