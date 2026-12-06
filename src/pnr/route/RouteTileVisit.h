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
        // Called by RouteDesign::ActiveRouteRequest and standalone Repair.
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

    // Read the current net's entrance count at a Tile.
    // Called by RouteEndpoints joins and by available().
    static uint8_t visits(const fpga::Tile &tile)
    {
        return tile.last_route_net == active_net ? tile.route_visits : 0;
    }

    // Count one entrance for the lifetime of its recursive call.
    // Called by fast tracing, RouteEndpoints and Repair at physical Tile boundaries.
    explicit RouteTileVisit(fpga::Tile *entered)
        : tile(entered), accepted(available(entered))
    {
        if (!tile || !accepted)
            return;
        if (tile->last_route_net != active_net)
        {
            previous_net = tile->last_route_net;
            previous_visits = tile->route_visits;
            tile->last_route_net = active_net;
            tile->route_visits = 0;
        }

        ++tile->route_visits;
    }

    // Remove this entrance and recover any enclosing net's active count.
    // Called when a fast, RouteEndpoints or Repair path returns from a Tile.
    ~RouteTileVisit()
    {
        if (!tile || !accepted)
            return;
        --tile->route_visits;
        if (previous_visits)
        {
            tile->last_route_net = previous_net;
            tile->route_visits = previous_visits;
        }

    }

    RouteTileVisit(const RouteTileVisit &) = delete;
    RouteTileVisit &operator=(const RouteTileVisit &) = delete;

    fpga::Tile *tile;
    const rtl::Net *previous_net = nullptr;
    uint8_t previous_visits = 0;
    const bool accepted;
};

} // namespace pnr
