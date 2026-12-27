#pragma once

#include "Tile.h"
#include "RouteVisitLimit.h"

namespace pnr
{

// Associate Tile visit counters with the currently routed net.
struct RouteTileVisit
{
    static constexpr uint8_t limit = COMBINATORIAL_TILE_VISIT_LIMIT;
    inline static const rtl::Net *active_net = nullptr;

    struct Attempt
    {
        const rtl::Net *previous;

        // Select the net for the current routing call.
        // Called by RouteDesign::ActiveRouteRequest and the Tile visit regression.
        explicit Attempt(const rtl::Net *net)
            : previous(std::exchange(active_net, net))
        {
        }

        // Select the enclosing net when a nested routing call ends.
        // Called when the routing call returns.
        ~Attempt()
        {
            active_net = previous;
        }

        Attempt(const Attempt &) = delete;
        Attempt &operator=(const Attempt &) = delete;
    };

    // Check the current path's capacity before trying a physical Tile entrance.
    // Called by the fast traces, RouteEndpoints and RouteTileVisit().
    static bool available(const fpga::Tile *tile)
    {
        return !tile || visits(*tile) < limit;
    }

    static uint8_t visits(const fpga::Tile &tile)
    {
        const auto &cb = tile.cb;
        return cb.last_route_net == active_net ? cb.route_visits : 0;
    }
    // Count only the active net's entrances to this Tile.
    // Called by available(), forward and backward traces, endpoint joins and preemption.

    explicit RouteTileVisit(fpga::Tile *entered, fpga::CBState *view = nullptr)
        : state(entered ? (view ? view : &entered->cb) : nullptr),
          accepted(!state || state->last_route_net != active_net || state->route_visits < limit)
    {
        if (!state || !accepted)
            return;
        auto &cb = *state;
        if (cb.last_route_net != active_net)
        {
            previous_net = cb.last_route_net;
            previous_visits = cb.route_visits;
            cb.last_route_net = active_net;
            cb.route_visits = 0;
        }
        ++cb.route_visits;
    }
    // Count one entrance in the live or projected state for this recursive call.
    // Called by routing traces, endpoint searches, Moving and preemption at Tile boundaries.

    ~RouteTileVisit()
    {
        if (!state || !accepted)
            return;
        auto &cb = *state;
        --cb.route_visits;
        if (previous_visits)
        {
            cb.last_route_net = previous_net;
            cb.route_visits = previous_visits;
        }
    }
    // Remove this entrance and recover any enclosing net's count.
    // Called when a trace, endpoint search, Moving or preemption returns from a Tile.

    RouteTileVisit(const RouteTileVisit &) = delete;
    RouteTileVisit &operator=(const RouteTileVisit &) = delete;

    fpga::CBState *state;
    const rtl::Net *previous_net = nullptr;
    uint8_t previous_visits = 0;
    const bool accepted;
};

} // namespace pnr
