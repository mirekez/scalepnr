#pragma once

#include "RoutePreemption.h"
#include "Device.h"
#include "Tile.h"

#include <algorithm>
#include <array>

namespace pnr
{
// The owning move keeps one original copy across both search passes.
// A nested move captures its own starting state and also protects its parent.
class MovingRollback
{
    struct SavedNet
    {
        std::vector<rtl::NetRouteBinding> bindings;
        std::vector<std::vector<fpga::Wire>> routes;
        std::vector<bool> captured;
        bool complete = false;
    };
    struct Placement
    {
        fpga::Tile *tile;
        int slot;
        rtl::OutlineInfo outline;
        bool completed;
        bool reopened;
    };
    struct Occupancy
    {
        fpga::CBState cb;
        fpga::TilePinState pins;
    };
    std::unordered_map<rtl::Net *, SavedNet> nets;
    std::unordered_map<rtl::Inst *, Placement> placements;
    std::unordered_map<fpga::Tile *, Occupancy> tiles;
    std::unordered_map<rtl::Inst *, size_t> storage_sizes;
    inline static thread_local MovingRollback *active = nullptr;
    MovingRollback *parent = active;
    bool dirty = false;
    const int exceptions = std::uncaught_exceptions();
    const rtl::Net *net;
    const rtl::Inst *sink;
    const std::string sink_port;
    std::vector<fpga::Tile::RoutedBinding> *const active_cuts;
    const size_t original_cut_count;
    const size_t entry_depth = parent ? parent->depth : 0;
    size_t own_depth = entry_depth;
    size_t &depth;

    using LocalRoots = std::array<fpga::Coord, 4>;
    std::pair<size_t, size_t> save(rtl::Net &net, const LocalRoots *roots = nullptr)
    {
        dirty = true;
        auto [entry, first] = nets.try_emplace(&net);
        if (!first && entry->second.complete)
            return {};
        if (parent)
            parent->save(net, roots);
        auto &saved = entry->second;
        if (first)
        {
            saved.bindings = net.routes;
            saved.routes.resize(net.routes.size());
            saved.captured.resize(net.routes.size());
        }
        size_t count = 0;
        std::vector<fpga::Coord> sites;
        const auto save_tile = [&](fpga::Coord coord)
        {
            auto *tile = fpga::Device::current().getTile(coord.x, coord.y);
            if (tile)
                tiles.try_emplace(tile, tile->cb, tile->pin_state);
            if (roots && std::ranges::find(sites, coord) == sites.end())
                sites.push_back(coord);
        };
        // Capture occupancy once per affected Tile before its first route is shortened.
        // Called by save() for each endpoint of a bound fragment.
        for (size_t i = 0; i < saved.bindings.size(); ++i)
        {
            if (saved.captured[i])
                continue;
            const auto *route = fpga::routeBindingStorage(saved.bindings[i]);
            if (roots && route && !route->empty() && !std::ranges::contains(*roots, route->front().from) &&
                std::ranges::all_of(*route, [&](const auto &wire)
                { return wire.from == route->front().from && wire.to == wire.from; }))
                continue;
            saved.captured[i] = true;
            if (!route)
                continue;
            ++count;
            saved.routes[i] = *route;
            for (const auto &wire : *route)
            {
                save_tile(wire.from);
                if (wire.from != wire.to)
                    save_tile(wire.to);
            }
        }
        saved.complete = !roots;
        return {count, sites.size()};
    }
    // Keep earlier captures and add missing paths when a local save expands to the entire net.
    // Called by changing(), changingLocalRoots() and save() in a nested move.
    // Each variable-length route owns distinct storage and touches different Tiles.

  public:
    static bool canMove(size_t limit)
    {
        return active && active->depth < limit;
    }
    // Both trace directions must have depth left before attempting another placement.
    // Called by moveSinkAndReconnect(), routeWithDriverMoving(), sinkMoving() and driverMoving().

    static bool beginPlacement(size_t limit)
    {
        if (!canMove(limit))
            return false;
        ++active->depth;
        return true;
    }
    // Charge one reached slot before retracing it. Restoring its routes never refunds that step.
    // Called by finish_reached_sink() and finish_reached_position().

    void restartWithChildMoves()
    {
        depth = entry_depth;
    }
    // Start the second trace at the enclosing move's depth, even after trying several slots.
    // Called by moveSinkAndReconnect() and routeWithDriverMoving().

    MovingRollback(const rtl::Net *net, const rtl::Inst *sink, std::string_view port,
                   std::vector<fpga::Tile::RoutedBinding> *cuts = nullptr)
        : net(net), sink(sink), sink_port(port),
          active_cuts(cuts), original_cut_count(cuts ? cuts->size() : 0),
          depth(parent && net == parent->net && sink == parent->sink && port == parent->sink_port
                    ? parent->depth : own_depth)
    {
        active = this;
    }
    // Save the active request’s cut boundary and share depth across directions of one connection.
    // Called by moveSinkAndReconnect(), routeWithDriverMoving() and the rollback regressions.

    ~MovingRollback()
    {
        if (std::uncaught_exceptions() > exceptions)
            restore();
        active = parent;
    }
    // Resume the enclosing checkpoint after this move has returned.
    // Called on return from moveSinkAndReconnect() and routeWithDriverMoving().

    static void changing(rtl::Net *net)
    {
        if (active && net)
            active->save(*net);
    }
    // Save the first version of a tree before editing its route storage.
    // Called by RouteHistoryScope(), publishVictimRoutes(), MovedSourceTrunks::install(),
    // transferSurvivingPrefix(), sinkMoving(), driverMoving() and both Moving entry points.

    static std::pair<size_t, size_t> changingLocalRoots(rtl::Net &net, fpga::Coord from, fpga::Coord to)
    {
        if (!active)
            return {};
        const auto crossbar = [](fpga::Coord coord)
        {
            const auto *tile = fpga::Device::current().getTile(coord.x, coord.y);
            return tile && tile->cb_coord.x >= 0 && tile->cb_coord.y >= 0 ? tile->cb_coord : coord;
        };
        // Locate the Crossbar where a resource's local Const fragments are stored.
        // Called by changingLocalRoots() for both placements.
        const LocalRoots roots{from, to, crossbar(from), crossbar(to)};
        return active->save(net, &roots);
    }
    // Save Const paths on both resource Tiles and their attached routing Tiles.
    // Called by driverMoving() before detaching a cluster and by checkConstRollback().

    static void trying(std::span<const fpga::Wire> path)
    {
        if (!active)
            return;
        const auto remember = [](fpga::Coord coord)
        {
            auto *tile = fpga::Device::current().getTile(coord.x, coord.y);
            if (!tile)
                return;
            for (auto *scope = active; scope; scope = scope->parent)
                scope->tiles.try_emplace(tile, tile->cb, tile->pin_state);
        };
        // Include new Tiles before a nested move can see the trial path as occupied.
        // Called by trying() for each endpoint of a fragment.
        // Each ancestor needs the occupancy at its own entry.
        for (const auto &wire : path)
        {
            remember(wire.from);
            if (wire.from != wire.to)
                remember(wire.to);
        }
    }
    // Capture previously untouched Tiles with the tentative trace leases suspended.
    // Called by finish_reached_sink() and finish_reached_position().
    // A path can introduce distinct transit Tiles outside the original tree.

    static void rememberStorage(rtl::Inst *owner)
    {
        if (owner)
            for (auto *scope = active; scope; scope = scope->parent)
                scope->storage_sizes.try_emplace(owner, owner->wires.size());
    }
    // Preserve the original length before appending new route slots.
    // Called by TaskCongestionDiagnostic(), moveSinkAndReconnect() and routeWithDriverMoving().
    // Each active caller has a distinct rollback boundary.

    static void moving(rtl::Inst &inst)
    {
        for (auto *scope = active; scope; scope = scope->parent)
        {
            scope->dirty = true;
            scope->placements.try_emplace(&inst, inst.tile.peer, inst.pos, inst.outline,
                                           inst.pnr_completed, inst.pnr_reopened);
        }
    }
    // Remember the original placement before detaching a cluster member.
    // Called by unplaceInst().
    // Each enclosing move can start with the same member in a different slot.

    void restore();

    static void rejectDriver()
    {
        if (active)
            active->restore();
    }
    // Undo an installation that failed before reaching the incident-route callback.
    // Called by finish_reached_position() in driverMoving().

};
}
