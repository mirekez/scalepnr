#pragma once

#include "RouteDesign.h"
#include "RoutePreemption.h"
#include "RouteSearchBudget.h"
#include "Device.h"
#include "Tile.h"

#include <algorithm>
#include <array>

namespace pnr::route_detail
{
using PlacementLandingNodes = std::array<NodeMask, fpga::CB_NODE_DST + 1>;

struct InputLandingAllocation
{
    const RouteDesign::RouteTask *input;
    fpga::Tile *tile;
    int pin;
    PlacementLandingNodes nodes;
    NodeMask transit_cuts;
};

struct InputLandingClaim
{
    InputLandingAllocation path;
    PlacementLandingNodes leased;
    bool pin_leased = false;
    bool handed_to_nested_route = false;

    void release();
};
}

namespace pnr
{
// The owning move keeps one original copy across both search passes.
// A nested move captures its own starting state and also protects its parent.
class MovingRollback
{
    using Claims = std::vector<route_detail::InputLandingClaim>;
    struct SavedLandings
    {
        Claims *owner;
        Claims original;
    };
    std::vector<SavedLandings> saved_landings;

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
    // Generated passthroughs may survive a trial. Restore the lookup used
    // by the saved bindings even when the generated cell still exists.
    struct SavedRetarget
    {
        RouteDesign *router;
        std::pair<rtl::Inst *, std::string> endpoint;
    };
    std::unordered_map<std::string, SavedRetarget> retargets;
    inline static thread_local MovingRollback *active = nullptr;
    MovingRollback *parent = active;
    bool dirty = false;
    const int exceptions = std::uncaught_exceptions();
    std::vector<fpga::Tile::RoutedBinding> *const active_cuts;
    const size_t original_cut_count;
    // Placement trials belong to this search. A child saves changes in both
    // checkpoints but never consumes the enclosing search's placement allowance.
    size_t depth = 0;
    bool *held_neighbors = nullptr;

    using LocalRoots = std::array<fpga::Coord, 4>;
    // Keep earlier captures and add missing paths when a local save expands to the entire net.
    // Called by changing(), changingLocalRoots() and save() in a nested move.
    // Each variable-length route owns distinct storage and touches different Tiles.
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
        // Capture occupancy once per affected Tile before its first route is shortened.
        // Called by save() for each endpoint of a bound fragment.
        const auto save_tile = [&](fpga::Coord coord)
        {
            auto *tile = fpga::Device::current().getTile(coord.x, coord.y);
            if (tile)
                tiles.try_emplace(tile, tile->cb, tile->pin_state);
            if (roots && std::ranges::find(sites, coord) == sites.end())
                sites.push_back(coord);
        };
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

  public:
    class LandingScope
    {
        MovingRollback *const boundary = active;

      public:
        // Remember the original input leases before a child borrows a shared Landing.
        // Called by MovingInputLandings::HeldInputHandoff().
        // Each nested move can roll back independently after a deeper move succeeds.
        void beforeHandoff(Claims &claims) const
        {
            // Only moves started inside the owning input frame can restore it.
            for (auto *scope = active; scope && scope != boundary; scope = scope->parent)
            {
                auto &saved = scope->saved_landings;
                if (std::ranges::find(saved, &claims, &SavedLandings::owner) != saved.end())
                    continue;
                saved.push_back({&claims, claims});
                scope->dirty = true;
            }
        }
    };

    // Only the outer move may restart the shared connection clock.
    // Called by tryFirstMovingAttempt().
    bool outermost() const
    {
        return parent == nullptr;
    }

    // Both trace directions must have depth left before attempting another placement.
    // Called by moveSinkAndReconnect(), routeWithDriverMoving(), sinkMoving() and driverMoving().
    static bool canMove(size_t limit)
    {
        return active && active->depth < limit;
    }

    // Report the unspent placement trials of the current move after its children return.
    // Called by TraceRouteForward::visitAllFastForward() when a sink rejects a reached slot.
    static size_t remainingPlacements(size_t limit)
    {
        return canMove(limit) ? limit - active->depth : 0;
    }

    // Charge one reached slot before retracing it. Restoring its routes never refunds that step.
    // Called by finish_reached_sink() and finish_reached_position().
    static bool beginPlacement(size_t limit)
    {
        if (!canMove(limit))
            return false;
        ++active->depth;
        return true;
    }

    // Use the same child-move permission for preemption and incident connections.
    // Called by moveSinkAndReconnect() and routeWithDriverMoving().
    void holdNeighbors(bool *needs_child_moves)
    {
        held_neighbors = needs_child_moves;
    }

    // Ask the enclosing search to enable child moves if its neighbors are still fixed.
    // Called by preemptedEndpoint() when a completed endpoint blocks a proposed route.
    static bool requestChildMove()
    {
        if (!active)
            return false;
        if (active->held_neighbors)
            *active->held_neighbors = true;
        return !active->held_neighbors;
    }

    // Reset placement trials for each restart and renew the deadline only for the outer move.
    // Called by moveSinkAndReconnect() and routeWithDriverMoving().
    void restartWithChildMoves()
    {
        depth = 0;
        held_neighbors = nullptr;
        if (outermost())
            RouteSearchBudget::Connection::startChildMovePass();
    }

    // Start a new driver or sink search with its own placement depth and cut boundary.
    // Called by moveSinkAndReconnect(), routeWithDriverMoving() and the rollback regressions.
    explicit MovingRollback(std::vector<fpga::Tile::RoutedBinding> *cuts = nullptr)
        : active_cuts(cuts), original_cut_count(cuts ? cuts->size() : 0)
    {
        active = this;
    }

    // Resume the enclosing checkpoint after this move has returned.
    // Called on return from moveSinkAndReconnect() and routeWithDriverMoving().
    ~MovingRollback()
    {
        if (std::uncaught_exceptions() > exceptions)
            restore();
        active = parent;
    }

    // Save the first version of a tree before editing its route storage.
    // Called by RouteHistoryScope(), publishVictimRoutes(), MovedSourceTrunks::install(),
    // transferSurvivingPrefix(), sinkMoving(), driverMoving() and both Moving entry points.
    static void changing(rtl::Net *net)
    {
        if (active && net)
            active->save(*net);
    }

    // Save Const paths on both resource Tiles and their attached routing Tiles.
    // Called by driverMoving() before detaching a cluster and by checkConstRollback().
    static std::pair<size_t, size_t> changingLocalRoots(rtl::Net &net, fpga::Coord from, fpga::Coord to)
    {
        if (!active)
            return {};
        // Locate the Crossbar where a resource's local Const fragments are stored.
        // Called by changingLocalRoots() for both placements.
        const auto crossbar = [](fpga::Coord coord)
        {
            const auto *tile = fpga::Device::current().getTile(coord.x, coord.y);
            return tile && tile->cb_coord.x >= 0 && tile->cb_coord.y >= 0 ? tile->cb_coord : coord;
        };
        const LocalRoots roots{from, to, crossbar(from), crossbar(to)};
        return active->save(net, &roots);
    }

    // Capture previously untouched Tiles with the tentative trace leases suspended.
    // Called by both Moving traces, prepared route commits, publishVictimRoutes(), MovedSourceTrunks::install() and movePreemptedEndpoints().
    // A path can introduce distinct transit Tiles outside the original tree.
    static void trying(std::span<const fpga::Wire> path)
    {
        if (!active)
            return;
        // Include new Tiles before a nested move can see the trial path as occupied.
        // Called by trying() for each endpoint of a fragment.
        // Each ancestor needs the occupancy at its own entry.
        const auto remember = [](fpga::Coord coord)
        {
            auto *tile = fpga::Device::current().getTile(coord.x, coord.y);
            if (!tile)
                return;
            for (auto *scope = active; scope; scope = scope->parent)
                scope->tiles.try_emplace(tile, tile->cb, tile->pin_state);
        };
        for (const auto &wire : path)
        {
            remember(wire.from);
            if (wire.from != wire.to)
                remember(wire.to);
        }
    }

    // Preserve the original length before appending new route slots.
    // Called by TaskCongestionDiagnostic(), moveSinkAndReconnect() and routeWithDriverMoving().
    // Each active caller has a distinct rollback boundary.
    static void rememberStorage(rtl::Inst *owner)
    {
        if (owner)
            for (auto *scope = active; scope; scope = scope->parent)
                scope->storage_sizes.try_emplace(owner, owner->wires.size());
    }

    // Keep a permanent passthrough out of a slot that a rejected move must restore.
    // Called by firstFreeNeighbor() before assigning a new generated endpoint.
    static bool needsSlotForRestore(const fpga::Tile &tile, fpga::ElementType type, int slot)
    {
        for (auto *scope = active; scope; scope = scope->parent)
            for (const auto &[inst, saved] : scope->placements)
                if (saved.tile == &tile && saved.slot == slot && fpga::elementTypeForInst(*inst) == type)
                    return true;
        return false;
    }

    // Remember the original placement before detaching a cluster member.
    // Called by unplaceInst().
    // Each enclosing move can start with the same member in a different slot.
    static void moving(rtl::Inst &inst)
    {
        for (auto *scope = active; scope; scope = scope->parent)
        {
            scope->dirty = true;
            scope->placements.try_emplace(&inst, inst.tile.peer, inst.pos, inst.outline,
                                           inst.pnr_completed, inst.pnr_reopened);
        }
    }

    static void changingSourceRetarget(RouteDesign &router, const std::string &key);
    void restore();

    // Undo an installation that failed before reaching the incident-route callback.
    // Called by finish_reached_position() in driverMoving().
    static void rejectDriver()
    {
        if (active)
            active->restore();
    }

};
}
