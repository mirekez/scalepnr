#include "RouteFork.h"
#include "JumpDistance.h"
#include "MovedSourceTrunks.h"
#include "MovingRollback.h"
#include "ElapsedClock.h"
#include "RouteDump.h"
#include "RoutePreemption.h"
#include "RouteBindingAliases.h"
#include "FastSearch.h"
#include "RouteReplacementBudget.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "RouteEndpoints.h"
#include "LocalSearch.h"
#include "InputRepairBudget.h"
#include "RouteDiagnostic.h"
#include "RouteSource.h"
#include "RouteSearchStack.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "Tile.h"
#include "TraceRouteBackward.h"
#include "TraceRouteCommon.h"
#include "TraceRouteForward.h"
#include "Wire.h"
#include "on_return.h"

#include <ranges>
#include <absl/container/flat_hash_map.h>
#include <absl/container/flat_hash_set.h>
#include <absl/container/inlined_vector.h>
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <ostream>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>

#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

// Shared route ownership, victim cuts, and lease publication.

using namespace fpga;
using pnr::afterTileVisit;
using pnr::beginsTileVisit;
using pnr::endWithoutTilePins;
using pnr::findInstPort;
using pnr::firstTakeoffEnd;
using pnr::firstTileFragment;
using pnr::sameCoord;
using pnr::samePhysicalFragment;
using pnr::firstRouteMatch;

namespace
{

thread_local uint64_t route_mutation_revision = 0;

// Visit indexed Tile bindings or fall back to the Tile's registered nets.
// Called by RouteOwnerQueries::allMatch(), findNetRouteCutVictims(), findNetRoutesByNode() and visitNodeRoutes().
// Each registration must be resolved before asking whether it satisfies the query.
template <class Visit>
bool visitTileBindings(Tile &tile, OwnershipQueryWork *work, const Visit &stop)
{
    if (tile.routed_bindings_authoritative)
    {
        for (const auto &ref : tile.routed_bindings)
        {
            if (!ref.net)
                continue;
            if (work)
                ++work->binding_resolutions;
            if (stop(*ref.net, ref.net->findRouteBindingById(ref.route_id), &ref))
                return true;
        }
        return false;
    }

    for (const auto &ref : tile.routedNets)
    {
        rtl::Net *net = ref.peer;
        if (!net)
            continue;
        for (size_t index = 0; index < net->routes.size(); ++index)
        {
            if (work)
                ++work->binding_resolutions;
            if (stop(*net, index, nullptr))
                return true;
        }
    }
    return false;
}

// Return the prefix that is physically shared with another live binding from the same source port; stale Wire::shared flags alone do not prove ownership.
// Called by detachNetRouteDestinationImpl().
size_t liveSharedPrefixLength(
    rtl::Net &net, size_t binding_index,
    const std::unordered_set<const rtl::NetRouteBinding *> *excluded = nullptr)
{
    if (binding_index >= net.routes.size())
    {
        return 0;
    }

    rtl::NetRouteBinding &binding = net.routes[binding_index];
    std::vector<Wire> *route = routeBindingStorage(binding);
    if (!route || route->empty() || !binding.from || binding.from_port.empty())
    {
        return 0;
    }

    size_t longest = 0;
    std::unordered_set<rtl::Net *> visited;
    auto inspect_net = [&](rtl::Net &candidate_net)
    {
        if (!visited.insert(&candidate_net).second)
        {
            return;
        }

        firstRouteMatch(0, candidate_net.routes.size(), [&](size_t candidate_index)
        {
            if (&candidate_net == &net && candidate_index == binding_index)
            {
                return false;
            }

            rtl::NetRouteBinding &candidate_binding =
                candidate_net.routes[candidate_index];
            if (excluded && excluded->contains(&candidate_binding))
            {
                return false;
            }

            if (!rtl::sameRouteSource(candidate_binding.from,
                                      candidate_binding.from_port, binding.from,
                                      binding.from_port))
            {
                return false;
            }

            std::vector<Wire> *candidate = routeBindingStorage(candidate_binding);
            if (!candidate || candidate->empty())
            {
                return false;
            }

            const size_t common = firstRouteMatch(
                0, std::min(route->size(), candidate->size()), [&](size_t index)
                {
                    return !(*route)[index].shared ||
                           !samePhysicalFragment((*route)[index], (*candidate)[index]);
                });

            longest = std::max(longest, common);
            return false;
        });

    };

    inspect_net(net);
    Tile *source_tile =
        Device::current().getTile(route->front().from.x, route->front().from.y);
    if (source_tile)
    {
        firstRouteMatch(0, source_tile->routedNets.size(), [&](size_t index)
        {
            if (auto *peer = source_tile->routedNets[index].peer)
                inspect_net(*peer);
            return false;
        });

    }

    return longest;
}

// Remove this net's binding references from a Tile.
// Called by refreshNetRouteTiles().
void clearTileNetRef(Tile &tile, rtl::Net &net)
{
    tile.removeRoutedBindings(&net);
}

// Collect Tiles touched by the endpoints of the route fragments.
// Called by refreshNetRouteTiles().
// Every fragment can introduce two different Tile coordinates.
void appendRouteTiles(const std::vector<Wire> &route,
                      std::unordered_set<Tile *> &tiles)
{
    for (const Wire &fragment : route)
    {
        if (Tile *tile =
                Device::current().getTile(fragment.from.x, fragment.from.y))
        {
            tiles.insert(tile);
        }

        if (Tile *tile =
                Device::current().getTile(fragment.to.x, fragment.to.y))
        {
            tiles.insert(tile);
        }

    }

}

// Register this net in the Tile's routed-net list.
// Called by registerNetRouteTilesFrom().
void addTileNetRef(Tile &tile, rtl::Net &net)
{
    tile.addRoutedNet(&net);
}

// Release a removed fragment's resources while preserving other owners' leases.
// Called by clearRouteLeases() and releaseRouteFragmentLease().
void releaseFragmentWithOwners(const std::vector<Wire> &route,
                               size_t fragment_index,
                               RouteOwnerQueries &owners);

// Accumulate optional work counters without retaining an index across mutations.
// Called by clearRouteLeases() and releaseRouteFragmentLease().
void addOwnershipWork(OwnershipQueryWork *work, const OwnershipQueryWork &added)
{
    if (!work)
        return;
    work->queries += added.queries;
    work->binding_resolutions += added.binding_resolutions;
    work->fragment_visits += added.fragment_visits;
    work->tile_builds += added.tile_builds;
}

// Clear one typed node's lease after its last owner is removed.
// Called by clearRouteLeases() and releaseTypedNode().
void clearTypedNodeLease(Coord at, int type, int node)
{
    auto *tile = Device::current().getTile(at.x, at.y);
    if (!tile || node < 0)
        return;
    switch (type)
    {
    case CB_NODE_LOCAL:
        tile->cb.local_busy.nodes.clearBit(node);
        tile->pin_state.leased_nodes.clearBit(node);
        break;
    case CB_NODE_JOINT:
        tile->cb.joint_busy.nodes.clearBit(node);
        break;
    case CB_NODE_SRC:
        tile->cb.src_busy.nodes.clearBit(node);
        break;
    case CB_NODE_DST:
        tile->cb.dst_busy.nodes.clearBit(node);
        break;
    }
}

// Release leases for a batch of removed routes, accounting for surviving owners.
// Called by clearRouteLeases(), releaseRouteLeases(), unrouteNet(), unrouteNetRouteTree(), unrouteNetRoutesFromNodes() and unrouteSourceRouteTree().
void clearRouteLeases(const std::vector<const std::vector<Wire> *> &routes,
                      bool clear_shared = false,
                      OwnershipQueryWork *work = nullptr)
{
    if (clear_shared)
    {
        // All victim edits precede this batch; clearing bits does not change
        // owners.
        RouteOwnerQueries owners;
        for (const std::vector<Wire> *route : routes)
        {
            if (!route)
            {
                continue;
            }

            for (size_t fragment_index = 0; fragment_index < route->size();
                 ++fragment_index)
            {
                releaseFragmentWithOwners(*route, fragment_index, owners);
            }

        }

        addOwnershipWork(work, owners.work());
        return;
    }

    for (const std::vector<Wire> *route : routes)
    {
        if (!route)
        {
            continue;
        }

        for (size_t i = 0; i < route->size(); ++i)
        {
            const Wire &fragment = (*route)[i];
            if (fragment.type == Wire::WIRE_CROSSBAR && fragment.owns_anchor &&
                fragment.dst >= 0)
            {
                Tile *anchor_tile =
                    Device::current().getTile(fragment.to.x, fragment.to.y);
                if (anchor_tile)
                {
                    anchor_tile->cb.dst_busy.nodes &=
                        ~(NodeMask{0, 1} << fragment.dst);
                }

            }

            if (fragment.shared)
            {
                continue;
            }

            if (fragment.type == Wire::WIRE_TILE_PIN)
            {
                Tile *route_tile =
                    Device::current().getTile(fragment.from.x, fragment.from.y);
                if (!route_tile || fragment.local < 0)
                {
                    continue;
                }

                NodeMask keep = ~(NodeMask{0, 1} << fragment.local);
                route_tile->pin_state.leased_nodes &= keep;
                route_tile->cb.local_busy.nodes &= keep;
                // A resource endpoint may attach to a distinct route tile.
                // Full-tree teardown releases both sides so its dedicated
                // router can rebuild it.
                Tile *resource_tile = Device::current().getTile(
                    fragment.endpoint().resource.x, fragment.endpoint().resource.y);
                if (resource_tile)
                {
                    resource_tile->pin_state.leased_nodes &= keep;
                }

                continue;
            }

            if (fragment.type == Wire::WIRE_ROUTE_EDGE)
            {
                if (fragment.owns_from)
                    clearTypedNodeLease(fragment.from, fragment.from_node_type, fragment.from_node);
                if (fragment.owns_dst)
                    clearTypedNodeLease(fragment.to, fragment.to_node_type, fragment.to_node);
                continue;
            }

            if (fragment.type != Wire::WIRE_CROSSBAR)
            {
                continue;
            }

            Tile *tile =
                Device::current().getTile(fragment.from.x, fragment.from.y);
            if (!tile)
            {
                continue;
            }

            if (fragment.jump >= 0)
            {
                tile->cb.src_busy.nodes &= ~(NodeMask{0, 1} << fragment.jump);
            }

            if (fragment.joint >= 0)
            {
                tile->cb.joint_busy.nodes &= ~(NodeMask{0, 1} << fragment.joint);
            }

            if (fragment.joint2 >= 0)
            {
                tile->cb.joint_busy.nodes &= ~(NodeMask{0, 1} << fragment.joint2);
            }

            if (fragment.pos == 0 && fragment.local >= 0)
            {
                tile->cb.local_busy.nodes &= ~(NodeMask{0, 1} << fragment.local);
                tile->pin_state.leased_nodes &=
                    ~(NodeMask{0, 1} << fragment.local);
            }

            if (fragment.pos != 0 && fragment.local >= 0 && fragment.owns_dst)
            {
                tile->cb.dst_busy.nodes &= ~(NodeMask{0, 1} << fragment.local);
            }

        }

    }

}

// Release the leases of one removed route with the requested shared-resource policy.
// Called by attachNetRoute(), eraseRouteSuffix(), releaseRouteLeases(), unrouteNetRoute() and unrouteNetRoutesFromNodes().
void clearRouteLeases(const std::vector<Wire> &route, bool clear_shared = false)
{
    clearRouteLeases(std::vector<const std::vector<Wire> *>{&route},
                     clear_shared);
}

// Drop only the anchor claim of an inter-Tile jump.
// Called by eraseRouteSuffix(), previewNetRouteCuts() and unrouteNetRoutesFromNodes().
//
// Its numeric destination remains available to start rebuilding the next Tile.
std::optional<Wire> detachAnchor(Wire &departure)
{
    if (departure.from == departure.to)
        return {};
    if (departure.type == Wire::WIRE_ROUTE_EDGE)
    {
        Wire old = departure;
        departure.anchor_unrouted = true;
        if (!departure.owns_dst)
            return {};
        old.owns_from = false;
        departure.owns_dst = false;
        return old;
    }

    if (departure.type != Wire::WIRE_CROSSBAR || departure.dst < 0)
        return {};
    departure.anchor_unrouted = true;
    if (!departure.owns_anchor)
        return {};

    Wire old;
    old.type = Wire::WIRE_ROUTE_EDGE;
    old.from = departure.from;
    old.to = departure.to;
    old.from_node_type = CB_NODE_SRC;
    old.from_node = departure.jump;
    old.to_node_type = CB_NODE_DST;
    old.to_node = departure.dst;
    departure.owns_anchor = false;
    return old;
}


// Release a typed node when the ownership lookup permits it.
// Called by releaseFragmentWithOwners().
void releaseTypedNode(Coord at, int type, int node, RouteOwnerQueries &owners)
{
    auto *tile = Device::current().getTile(at.x, at.y);
    if (!tile || node < 0 ||
        owners.allMatch(*tile, static_cast<CBNodeNameType>(type), node,
                        [](const NetRouteRef &) { return true; }))
        return;
    clearTypedNodeLease(at, type, node);
}

// Release a removed fragment's resources while preserving other owners' leases.
// Called by clearRouteLeases() and releaseRouteFragmentLease().
void releaseFragmentWithOwners(const std::vector<Wire> &route,
                               size_t fragment_index, RouteOwnerQueries &owners)
{
    if (fragment_index >= route.size())
    {
        return;
    }

    auto unowned = [&](Tile &tile, CBNodeNameType type, int node)
    {
        return !owners.allMatch(tile, type, node,
                                [](const NetRouteRef &) { return true; });
    };

    const Wire &fragment = route[fragment_index];
    if (fragment.type == Wire::WIRE_CROSSBAR && fragment.owns_anchor &&
        fragment.dst >= 0)
    {
        Tile *anchor_tile =
            Device::current().getTile(fragment.to.x, fragment.to.y);
        if (anchor_tile && unowned(*anchor_tile, CB_NODE_DST, fragment.dst))
        {
            anchor_tile->cb.dst_busy.nodes &= ~(NodeMask{0, 1} << fragment.dst);
        }

    }

    if (fragment.type == Wire::WIRE_TILE_PIN)
    {
        // Ordinary takeoff LOCAL leases are released by their CROSSBAR
        // fragment. Dedicated trees have only ROUTE_EDGE fragments, which
        // release their destination nodes, never the root. Release that output
        // pin here too.
        const bool dedicated_root = fragment_index == 0 && route.size() > 1 &&
                                    route[1].type == Wire::WIRE_ROUTE_EDGE;
        if (fragment_index + 1 != route.size() && !dedicated_root)
        {
            return;
        }

        Tile *tile =
            Device::current().getTile(fragment.from.x, fragment.from.y);
        if (!tile || fragment.local < 0)
        {
            return;
        }

        if (unowned(*tile, CB_NODE_LOCAL, fragment.local))
        {
            tile->pin_state.leased_nodes &= ~(NodeMask{0, 1} << fragment.local);
            tile->cb.local_busy.nodes &= ~(NodeMask{0, 1} << fragment.local);
            if (Tile *resource = Device::current().getTile(fragment.endpoint().resource.x,
                                                           fragment.endpoint().resource.y))
            {
                resource->pin_state.leased_nodes &=
                    ~(NodeMask{0, 1} << fragment.local);
            }

        }

        if (fragment_index > 0 &&
            route[fragment_index - 1].type == Wire::WIRE_CROSSBAR &&
            route[fragment_index - 1].local >= 0 &&
            route[fragment_index - 1].owns_dst &&
            unowned(*tile, CB_NODE_DST, route[fragment_index - 1].local))
        {
            tile->cb.dst_busy.nodes &=
                ~(NodeMask{0, 1} << route[fragment_index - 1].local);
        }

        return;
    }

    if (fragment.type == Wire::WIRE_ROUTE_EDGE)
    {
        if (fragment.owns_from)
            releaseTypedNode(fragment.from, fragment.from_node_type,
                             fragment.from_node, owners);
        if (fragment.owns_dst)
            releaseTypedNode(fragment.to, fragment.to_node_type,
                             fragment.to_node, owners);
        return;
    }

    if (fragment.type != Wire::WIRE_CROSSBAR)
    {
        return;
    }

    Tile *tile = Device::current().getTile(fragment.from.x, fragment.from.y);
    if (!tile)
    {
        return;
    }

    if (fragment.jump >= 0)
    {
        if (unowned(*tile, CB_NODE_SRC, fragment.jump))
        {
            tile->cb.src_busy.nodes &= ~(NodeMask{0, 1} << fragment.jump);
        }

    }

    if (fragment.joint >= 0)
    {
        if (unowned(*tile, CB_NODE_JOINT, fragment.joint))
        {
            tile->cb.joint_busy.nodes &= ~(NodeMask{0, 1} << fragment.joint);
        }

    }

    if (fragment.joint2 >= 0)
    {
        if (unowned(*tile, CB_NODE_JOINT, fragment.joint2))
        {
            tile->cb.joint_busy.nodes &= ~(NodeMask{0, 1} << fragment.joint2);
        }

    }

    if (fragment.pos == 0 && fragment.local >= 0)
    {
        if (unowned(*tile, CB_NODE_LOCAL, fragment.local))
        {
            tile->cb.local_busy.nodes &= ~(NodeMask{0, 1} << fragment.local);
            tile->pin_state.leased_nodes &= ~(NodeMask{0, 1} << fragment.local);
        }

    }

    if (fragment.pos != 0 && fragment.local >= 0 && fragment.owns_dst &&
        unowned(*tile, CB_NODE_DST, fragment.local))
    {
        tile->cb.dst_busy.nodes &= ~(NodeMask{0, 1} << fragment.local);
    }

}

// Transfer ownership between two copies of the same physical wire.
// Called by preserveSurvivingSourcePrefix().
void transferSharedWireOwnership(Wire &removed, Wire &survivor)
{
    if (removed.owns_anchor && !survivor.anchor_unrouted)
    {
        survivor.owns_anchor = true;
        removed.owns_anchor = false;
    }
    if (!removed.shared)
    {
        survivor.shared = false;
        survivor.owns_dst |= removed.owns_dst;
        survivor.owns_from |= removed.owns_from;
        removed.shared = true;
    }
}

// Keep the fork DST on the surviving arrival when its old transit owner is removed.
// Called by preserveSurvivingSourcePrefix().
void transferCompactForkArrival(Wire &arrival, Wire &departure)
{
    if (arrival.type == Wire::WIRE_CROSSBAR && arrival.jump >= 0 &&
        arrival.dst >= 0 && !arrival.anchor_unrouted &&
        departure.type == Wire::WIRE_CROSSBAR && !departure.shared &&
        departure.pos != 0 && departure.owns_dst &&
        departure.local == arrival.dst && sameCoord(departure.from, arrival.to))
    {
        arrival.owns_anchor = true;
        departure.owns_dst = false;
    }
}

struct SurvivingFork
{
    rtl::Net *net = nullptr;
    std::vector<Wire> *route = nullptr;
    size_t end = 0;
};

SurvivingFork lastSurvivingFork(rtl::Net &net, rtl::NetRouteBinding &binding,
    const std::unordered_set<const rtl::NetRouteBinding *> *excluded,
    size_t limit = std::numeric_limits<size_t>::max(),
    std::vector<rtl::NetRouteBinding *> *pin_aliases = nullptr)
{
    const auto &route = *routeBindingStorage(binding);
    const auto owner = std::span(route).first(std::min(limit, route.size()));
    SurvivingFork last;
    std::unordered_set<rtl::Net *> seen;
    const auto visit = [&](rtl::Net *other)
    {
        if (!other || !seen.insert(other).second)
            return;
        for (auto &candidate : other->routes)
        {
            if (&candidate == &binding || (excluded && excluded->contains(&candidate)) ||
                !rtl::sameRouteSource(binding.from, binding.from_port, candidate.from, candidate.from_port))
                continue;
            auto *child = routeBindingStorage(candidate);
            if (!child || child->empty() || child->front().type != Wire::WIRE_FORK)
                continue;
            // A second logical input on the same pin follows the owner's new
            // Landing. It has no independent route through the old JOINT.
            if (pin_aliases && child->size() == 2 && child->back().shared &&
                child->back().type == Wire::WIRE_TILE_PIN && route.size() >= 2 &&
                route.back().type == Wire::WIRE_TILE_PIN && child->back().from == route.back().from &&
                child->back().local == route.back().local &&
                forkMatches(child->front(), route[route.size() - 2]))
            {
                pin_aliases->push_back(&candidate);
                continue;
            }
            for (size_t i = owner.size(); i > last.end; --i)
            {
                const auto &step = owner[i - 1];
                if (step.type != Wire::WIRE_TILE_PIN && forkMatches(child->front(), step))
                {
                    last = {other, child, i};
                    break;
                }
            }
        }
    };
    // Look for the child furthest from the driver, whose path covers all earlier forks.
    // Called once per distinct net registered along the removed route.
    // Each binding has a different ordered sequence of physical nodes.
    visit(&net);
    for (const auto &step : owner)
        if (auto *tile = Device::current().getTile(step.to.x, step.to.y))
            for (const auto &ref : tile->routedNets)
                visit(ref.peer);
    return last;
}
// Locate the last dependent fork and optionally collect aliases of the owner's input pin.
// Called by transferSurvivingPrefix(), invalidateMovedSinkRoutes() and preservesBranchPoints().
// Branches register at their individual forks, which can be on different Tiles.

void promoteFork(std::vector<Wire> &owner, size_t begin, const SurvivingFork &child,
                 const rtl::Net *batch = nullptr)
{
    auto &path = *child.route;
    const std::vector<Wire> before = child.net == batch ? std::vector<Wire>{} : path;
    path.erase(path.begin());
    path.insert(path.begin(), owner.begin() + begin, owner.begin() + child.end);
    if (child.end < owner.size())
        transferCompactForkArrival(path[child.end - begin - 1], owner[child.end]);
    if (begin)
        path.insert(path.begin(), forkAfter(owner[begin - 1]));
    if (path.back().type == Wire::WIRE_TILE_PIN && path.back().shared)
        path.back().shared = false;
    if (child.net != batch)
        refreshNetRouteTiles(*child.net, {before});
}
// Transfer the departing owner's steps to one child before the caller releases the old route.
// Called by transferSurvivingPrefix() and invalidateMovedSinkRoutes().

} // namespace

namespace fpga
{
static void transferSurvivingPrefix(
    rtl::Net &net, size_t removed_binding_index,
    const std::unordered_set<const rtl::NetRouteBinding *> *excluded,
    size_t first_removed_fragment, size_t end_removed_fragment, const rtl::Net *batch)
{
    RouteHistoryScope history(&net, __func__);
    if (removed_binding_index >= net.routes.size())
    {
        return;
    }

    rtl::NetRouteBinding &removed_binding = net.routes[removed_binding_index];
    std::vector<Wire> *removed = routeBindingStorage(removed_binding);
    if (!removed || removed->empty() || !removed_binding.from ||
        removed_binding.from_port.empty())
    {
        return;
    }
    const size_t removal_end = std::min(end_removed_fragment, removed->size());
    if (first_removed_fragment >= removal_end)
        return;

    const auto child = lastSurvivingFork(net, removed_binding, excluded, removal_end);
    if (child.end > first_removed_fragment && child.end <= removal_end)
        promoteFork(*removed, first_removed_fragment, child, batch);

    auto promote_from_net = [&](rtl::Net &candidate_net)
    {
        pnr::MovingRollback::changing(&candidate_net);
        for (size_t sibling_index = 0;
             sibling_index < candidate_net.routes.size(); ++sibling_index)
        {
            if (&candidate_net == &net &&
                sibling_index == removed_binding_index)
            {
                continue;
            }

            rtl::NetRouteBinding &sibling_binding =
                candidate_net.routes[sibling_index];
            if (excluded && excluded->contains(&sibling_binding))
            {
                continue;
            }

            if (!rtl::sameRouteSource(
                    sibling_binding.from, sibling_binding.from_port,
                    removed_binding.from, removed_binding.from_port))
            {
                continue;
            }

            std::vector<Wire> *sibling = routeBindingStorage(sibling_binding);
            if (!sibling || sibling->empty() || sibling == removed)
            {
                continue;
            }

            // Partial repairs can make the source prefix private while a later
            // island still borrows its branching DST. Physical continuity and
            // the canonical source above establish sharing; the first
            // fragment's flag cannot decide whether that island needs its
            // owner's lease. A partial cut gives each binding its own
            // non-shared GAP record and may promote the first retained fragment
            // after it. Neither flag ends the physically common path. Continue
            // through identical gaps/islands so their anchor ownership
            // survives a sibling's source replacement.
            const size_t common = firstRouteMatch(
                0, std::min(removed->size(), sibling->size()), [&](size_t index)
                {
                    return !samePhysicalFragment((*removed)[index], (*sibling)[index]);
                });

            // A sibling can fork immediately after the common prefix. Its
            // private FORK does not own the incoming DST: the departing route's
            // next TRANSIT fragment did. Preserve that boundary as a anchor of
            // the surviving prefix before source replacement removes the old
            // fragment. Transferring only explicit owns_anchor flags misses
            // this owner.
            if (common > 0 && common >= first_removed_fragment && common < removal_end)
                transferCompactForkArrival((*sibling)[common - 1], (*removed)[common]);

            const size_t common_removed_end = std::min(common, removal_end);
            for (size_t index = first_removed_fragment; index < common_removed_end; ++index)
            {
                transferSharedWireOwnership((*removed)[index], (*sibling)[index]);
            }

            // A Gap or its replacement can put a shared island at different
            // offsets in the two routes. Match its physical wires and preserve
            // them even when the corresponding prefix positions differ.
            const size_t first = std::max(common, first_removed_fragment);
            if (first >= removal_end)
                continue;
            for (size_t index = common; index < sibling->size(); ++index)
            {
                Wire &survivor = (*sibling)[index];
                if (!survivor.shared)
                    continue;
                const size_t match = firstRouteMatch(first, removal_end, [&](size_t candidate)
                {
                    const Wire &wire = (*removed)[candidate];
                    return (!wire.shared || wire.owns_anchor) && samePhysicalFragment(wire, survivor);
                });
                if (match == removal_end)
                    continue;
                transferSharedWireOwnership((*removed)[match], survivor);
                if (match + 1 < removal_end &&
                    (index + 1 == sibling->size() ||
                     !samePhysicalFragment((*removed)[match + 1], (*sibling)[index + 1])))
                    transferCompactForkArrival(survivor, (*removed)[match + 1]);
            }

        }
    };

    promote_from_net(net);

    // Legacy captures also register copied paths on the first Tile.
    std::unordered_set<rtl::Net *> visited{&net};
    Tile *source_tile = Device::current().getTile(removed->front().from.x,
                                                  removed->front().from.y);
    if (source_tile)
    {
        for (Ref<rtl::Net> &ref : source_tile->routedNets)
        {
            rtl::Net *candidate = ref.peer;
            if (!candidate || !visited.insert(candidate).second)
            {
                continue;
            }

            promote_from_net(*candidate);
        }

    }

}
// Transfer a removed prefix to its surviving owner and defer registration for a batched net.
// Called by preserveSurvivingSourcePrefix() and unrouteNetRouteTree().
} // namespace fpga

// Transfer leases of removed wires to surviving bindings that still use them.
// Called by RouteDesign::routeFanoutConnection(), RouteRepair::repairFromSource(), attachNetRoute(),
// eraseRouteSuffix(), groundFromSiblingAnchor(), installRetainedFork(), invalidateMovedSinkRoute(),
// invalidateMovedSinkRoutes(), unrouteNet(), unrouteNetRoute(), unrouteNetRouteTree() and
// unrouteNetRoutesFromNodes().
void fpga::preserveSurvivingSourcePrefix(
    rtl::Net &net, size_t removed_binding_index,
    const std::unordered_set<const rtl::NetRouteBinding *> *excluded,
    size_t first_removed_fragment, size_t end_removed_fragment)
{
    transferSurvivingPrefix(net, removed_binding_index, excluded, first_removed_fragment,
                             end_removed_fragment, nullptr);
}
// Preserve the trunk on the deepest surviving child and support old expanded captures.
// Called during unroute, preemption, fanout replacement and sink relocation.

// Read physical node use in route fragments; repair and owner queries share these identity and ownership rules.
// Called by RouteDesign::preemptLocalConstBranch(), RouteDesign::preemptTakeoff(),
// RouteOwnerQueries::allMatch(), RouteRepair::collectSharedRepairEdges(), auditTileCongestionImpl(),
// findNetRoutesByNode(), installRetainedFork(), privateLandingJoints(), proveConstCanUseOtherWay(),
// repairBoundaryIsUnshared(), traceHistoryOwnerLookup() and visitNodeRoutes().
bool fpga::routeUsesNode(std::span<const Wire> route, const Tile &tile,
                         CBNodeNameType node_type, int node, bool transit_only,
                         bool owned_only, OwnershipQueryWork *work)
{
    return firstRouteMatch(0, route.size(), [&](size_t index)
    {
        const Wire &fragment = route[index];
        if (work)
            ++work->fragment_visits;
        // Most fragments in a Tile-registered route belong to other nodes
        // (often other Tiles). Reject by numeric ID before coordinate/ownership
        // work. This is only a negative filter; all existing lease rules follow
        // below.
        if (fragment.type == Wire::WIRE_ROUTE_EDGE)
        {
            if (!(fragment.to_node_type == node_type &&
                  fragment.to_node == node) &&
                !((!owned_only || fragment.owns_from) &&
                  fragment.from_node_type == node_type &&
                  fragment.from_node == node))
                return false;
        }

        else if (fragment.type == Wire::WIRE_CROSSBAR)
        {
            switch (node_type)
            {
            case CB_NODE_SRC:
                if (fragment.jump != node)
                    return false;
                break;
            case CB_NODE_DST:
                if (fragment.local != node &&
                    !(fragment.owns_anchor && fragment.dst == node))
                    return false;
                break;
            case CB_NODE_JOINT:
                if (fragment.joint != node && fragment.joint2 != node)
                    return false;
                break;
            case CB_NODE_LOCAL:
                if (fragment.local != node)
                    return false;
                break;
            default:
                return false;
            }

        }

        else if (fragment.type == Wire::WIRE_TILE_PIN)
        {
            if (node_type != CB_NODE_LOCAL || fragment.local != node)
                return false;
        }

        else
            return false;
        // A shared replica can own an explicitly reserved anchor, but that
        // says nothing about its incoming DST on the other end of the hop.
        if (owned_only && fragment.shared &&
            !(fragment.type == Wire::WIRE_CROSSBAR &&
              node_type == CB_NODE_DST && fragment.owns_anchor &&
              sameCoord(fragment.to, tile.coord) && fragment.dst == node))
        {
            return false;
        }

        bool from_tile = sameCoord(fragment.from, tile.coord);
        bool to_tile = sameCoord(fragment.to, tile.coord);
        if (!from_tile && !to_tile)
        {
            return false;
        }

        if (fragment.type == Wire::WIRE_ROUTE_EDGE)
        {
            if ((!owned_only || fragment.owns_from) && from_tile &&
                fragment.from_node_type == node_type &&
                fragment.from_node == node)
            {
                return true;
            }

            if (to_tile && !fragment.anchor_unrouted &&
                (!owned_only || fragment.owns_dst) &&
                fragment.to_node_type == node_type && fragment.to_node == node)
            {
                return true;
            }

            return false;
        }

        if (node_type == CB_NODE_SRC)
        {
            if (from_tile && fragment.type == Wire::WIRE_CROSSBAR &&
                fragment.jump == node)
            {
                if (!transit_only || (fragment.pos != 0 && fragment.jump >= 0 &&
                                      fragment.dst >= 0))
                {
                    return true;
                }

            }

            return false;
        }

        if (node_type == CB_NODE_DST)
        {
            // A fragment leases only its source-tile incoming node. Its anchor
            // is normally owned by the following fragment, except when a
            // partial route explicitly reserves that anchor for its next
            // continuation.
            if (to_tile && fragment.type == Wire::WIRE_CROSSBAR &&
                fragment.owns_anchor && fragment.dst == node &&
                (!transit_only || (fragment.jump >= 0 && fragment.dst >= 0)))
            {
                return true;
            }

            if (from_tile && fragment.type == Wire::WIRE_CROSSBAR &&
                fragment.pos != 0 && fragment.owns_dst &&
                fragment.local == node &&
                (!transit_only || (fragment.jump >= 0 && fragment.dst >= 0)))
            {
                return true;
            }

            return false;
        }

        if (node_type == CB_NODE_LOCAL)
        {
            if (transit_only)
            {
                return false;
            }

            if (fragment.type == Wire::WIRE_TILE_PIN && from_tile &&
                fragment.local == node)
            {
                return true;
            }

            if (fragment.type == Wire::WIRE_CROSSBAR && from_tile &&
                fragment.pos == 0 && fragment.local == node)
            {
                return true;
            }

            return false;
        }

        if (node_type == CB_NODE_JOINT)
        {
            if (from_tile && fragment.type == Wire::WIRE_CROSSBAR &&
                (fragment.joint == node || fragment.joint2 == node))
            {
                if (!transit_only || fragment.pos != 0)
                {
                    // A SRC -> DST hop can stay inside one CB. Only a terminal
                    // fragment (no SRC/anchor DST), not zero distance, is
                    // Landing.
                    if (transit_only && (fragment.jump < 0 || fragment.dst < 0))
                    {
                        return false;
                    }

                    return true;
                }

            }

            return false;
        }

        return false;
    }) != route.size();
}

// Rebuild only tile registrations touched by removed or retargeted routes.
// Called by RouteRepair::repairFromSource(), RouteRepair::run(), attachNetRoute(), eraseRouteSuffix(),
// groundFromSiblingAnchor(), installRetainedFork(), retargetNetRouteBindings(), unrouteNet(),
// unrouteNetRoute(), unrouteNetRouteTree(), unrouteNetRoutesFromNodes() and unrouteSourceRouteTree().
// Surviving bindings must be reindexed on each affected Tile after the routes change.
//
// A local route edit must not scan the complete device grid.
void fpga::refreshNetRouteTiles(rtl::Net &net,
                          const std::vector<std::vector<Wire>> &affected)
{
    ++route_mutation_revision;
    std::unordered_set<Tile *> affected_tiles;
    for (const std::vector<Wire> &route : affected)
    {
        appendRouteTiles(route, affected_tiles);
    }

    for (Tile *tile : affected_tiles)
    {
        clearTileNetRef(*tile, net);
    }

    for (size_t binding_index = 0; binding_index < net.routes.size();
         ++binding_index)
    {
        rtl::NetRouteBinding &remaining = net.routes[binding_index];
        std::vector<Wire> *remaining_route = routeBindingStorage(remaining);
        if (remaining_route && !remaining_route->empty())
        {
            registerNetRouteTiles(net, *remaining_route, binding_index);
        }

    }

}

// Standalone fragment release gets a fresh index of the current live routes.
// Called by RouteRepair::repairFromSource(), with calls in routing_test.cpp.
void fpga::releaseRouteFragmentLease(const std::vector<Wire> &route,
                                     size_t fragment_index,
                                     OwnershipQueryWork *work)
{
    RouteOwnerQueries owners;
    releaseFragmentWithOwners(route, fragment_index, owners);
    addOwnershipWork(work, owners.work());
}

// Release a route fragment set using one owner scan per affected tile.
// Called by RouteDesign::sinkMoving(), RouteDesign::tryCompleteMovingSourcePrefix(),
// groundFromSiblingAnchor(), installRetainedFork() and releaseRouteFragments(), with calls in
// 3.1_start_landing_within_five.cpp, 3.3_endpoint_preemption_proof.cpp and fanout_gap_replay.cpp.
void fpga::releaseRouteLeases(const std::vector<Wire> &route)
{
    clearRouteLeases(route, true);
}

// Repair can replace several aliases together before releasing their old fragments through one live-owner scan.
// Called by RouteRepair::repairFromSource().
void fpga::releaseRouteLeases(
    const std::vector<const std::vector<Wire> *> &routes)
{
    clearRouteLeases(routes, true);
}

// Attach committed storage.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::routeDistributedLocalTask(), RouteDesign::routeFanoutConnection(),
// RouteDesign::routeNetTaskImpl(), RouteRepair::repairFromSource(),
// Tech::basic_string::char_traits::allocator::readDesignState(), attachSharedDestinationLocalFanout(),
// routeTaskTree(), routeTaskTreeBatch() and traceMovingConnection(), with calls in Mesh.cpp, arena_test.cpp,
// basic_landing_detour.cpp, cut_preview_work.cpp, destination_direct_move.cpp, destination_input_order.cpp,
// destination_input_preemption.cpp, destination_output_island.cpp, destination_prefix_output.cpp,
// destination_retained_shared_ce.cpp, destination_triangle.cpp, fanout_complete_input.cpp,
// fanout_diagnostic_work.cpp, fanout_docking_owner.cpp, fanout_gap_replay.cpp, fanout_local_trunk.cpp,
// fanout_numeric_landing.cpp, fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp,
// fanout_transit_local.cpp, landing_preemption.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp, lease_release_owner_work.cpp, moving_completed_retirement.cpp,
// moving_foreign_victim.cpp, moving_input_peer_scope.cpp, moving_local_gap_routing.cpp,
// moving_numeric_input_anchor.cpp, moving_partial_routing.cpp, moving_preemption_cycle.cpp,
// moving_source_exit_preemption.cpp, moving_terminal_ownership.cpp, moving_test.cpp, owner_working_set.cpp,
// ownership_query_work.cpp, partial_preemption.cpp, recursive_moving.cpp, route_region_replay.cpp,
// routing_puzzle.cpp, routing_test.cpp, source_boundary_restarts.cpp, source_candidate_inputs.cpp,
// source_exhausted_retry.cpp, source_fallback_precedence.cpp, source_input_branch_preemption.cpp,
// source_input_frontier.cpp, source_input_preemption.cpp, source_local_input.cpp, source_local_output.cpp,
// source_shared_terminal.cpp and truncated_shared_prefix.cpp.
size_t fpga::attachNetRoute(rtl::Net &net, rtl::Inst &owner, size_t route_index,
                            rtl::Inst *from, rtl::Inst *to,
                            const std::string &from_port,
                            const std::string &to_port,
                            const std::string &route_name)
{
    RouteHistoryScope history(&net, __func__);
    if (!net.src_port.peer)
    {
        if (Referable<rtl::Port> *port = findInstPort(from, from_port))
        {
            net.src_port.set(port);
        }

    }

    if (!net.dst_port.peer)
    {
        if (Referable<rtl::Port> *port = findInstPort(to, to_port))
        {
            net.dst_port.set(port);
        }

    }

    // Resolve the complete endpoint identity through the net's stable index.
    rtl::NetRouteLookup lookup =
        net.findRouteBinding(from, to, from_port, to_port, route_name);
    if (!lookup.count && !net.routes.empty())
    {
        // A retry can reuse a passthrough without inserting another one.
        // Look up the restored binding by each upstream pin, keeping the
        // exact net, sink, sink port and branch name throughout.
        const auto reuse_unfinished = [&](const rtl::Inst *source, const std::string &port)
        {
            const auto candidate = net.findRouteBinding(source, to, port, to_port, route_name);
            if (!candidate.count)
                return false;
            if (candidate.count != 1)
                return true;
            auto &restored = net.routes[candidate.index];
            const auto *path = routeBindingStorage(restored);
            if (path && isRouteComplete(*path))
                return true;
            restored.from = from;
            restored.from_port = from_port;
            net.invalidateRouteLookup();
            lookup = candidate;
            ++route_mutation_revision;
            return true;
        };
        // Reuse a unique unfinished binding without touching a completed source path.
        // Called by attachNetRoute() for pins on the physical and logical source chains.
        rtl::walkRouteSource(from, from_port, reuse_unfinished);

        // The fabric route can also start *before* the generated output.
        // Find that output through the sink pin, without scanning every fanout.
        if (!lookup.count && to && from)
            for (auto &input : to->conns)
            {
                if (!input.port_ref.peer || input.port_ref->type != rtl::Port::PORT_IN ||
                    input.port_ref->makeName() != to_port)
                    continue;
                auto *logical = input.follow();
                if (!logical || !logical->inst_ref.peer || !logical->port_ref.peer ||
                    logical->inst_ref.peer == from)
                    break;
                auto *output = logical->inst_ref.peer;
                const auto port = logical->port_ref->makeName();
                if (rtl::sameRouteSource(output, port, from, from_port) &&
                    !reuse_unfinished(output, port))
                    rtl::walkRouteSource(output, port, reuse_unfinished);
                break;
            }
    }
    if (lookup.index != std::numeric_limits<size_t>::max())
    {
        rtl::NetRouteBinding &binding = net.routes[lookup.index];
        // A repeated attachment to the same storage requires no update.
        if (binding.owner == &owner && binding.route_index == route_index)
        {
            return lookup.index;
        }

        // Preserve a completed physical owner; otherwise transfer the binding.
        std::vector<Wire> *route = routeBindingStorage(binding);
        if (route && isRouteComplete(*route))
        {
            return lookup.index;
        }

        std::vector<Wire> removed;
        if (route && !route->empty())
        {
            // Moving can replace a retained input prefix with a different
            // takeoff. Transfer shared ownership before losing the old
            // binding/storage.
            preserveSurvivingSourcePrefix(net, lookup.index);
            if (route_index < owner.wires.size())
            {
                auto &replacement = owner.wires[route_index];
                size_t common = 0;
                for (size_t &i = common;
                     i < route->size() && i < replacement.size() &&
                     replacement[i].shared &&
                     samePhysicalFragment((*route)[i], replacement[i]);
                     ++i)
                {
                    Wire &old = (*route)[i];
                    if (!old.shared)
                    {
                        replacement[i].shared = false;
                        replacement[i].owns_dst = old.owns_dst;
                    }

                    replacement[i].owns_anchor |= old.owns_anchor;
                }

                // This replacement is not a published sibling yet. Its first
                // fork borrows the DST formerly owned by the removed next
                // TRANSIT hop.
                if (common > 0 && common < route->size())
                {
                    Wire &tip = replacement[common - 1];
                    Wire &next = (*route)[common];
                    if (tip.type == Wire::WIRE_CROSSBAR && tip.jump >= 0 &&
                        tip.dst >= 0 && next.type == Wire::WIRE_CROSSBAR &&
                        !next.shared && next.pos != 0 && next.owns_dst &&
                        next.local == tip.dst && sameCoord(next.from, tip.to))
                    {
                        tip.owns_anchor = true;
                        next.owns_dst = false;
                    }

                }

            }

            removed.swap(*route);
        }

        binding.owner = &owner;
        binding.route_index = route_index;
        ++route_mutation_revision;
        if (!removed.empty())
        {
            // Publish the replacement first: it may reuse the old source LOCAL
            // or prefix. Owner-aware release must see it as well as surviving
            // siblings.
            if (auto *replacement = routeBindingStorage(binding))
            {
                registerNetRouteTiles(net, *replacement, lookup.index);
            }

            clearRouteLeases(removed, true);
            refreshNetRouteTiles(net, {removed});
        }

        return lookup.index;
    }

    // No exact endpoint identity exists; create one independent physical
    // branch.
    ++route_mutation_revision;
    net.appendRouteBinding(rtl::NetRouteBinding{
        &owner, route_index, from, to, from_port, to_port, route_name});
    return net.routes.size() - 1;
}
// Attach a path to its exact binding or the unfinished binding of an equivalent source pin.
// Called by the routing, readback and test callers listed above.

// Move route ownership to replacement physical endpoints while preserving its logical name.
// Called by RouteDesign::prepareRouteTaskEndpoints(), with calls in routing_puzzle.cpp and routing_test.cpp.
size_t fpga::retargetNetRouteBindings(rtl::Net &old_net, rtl::Net &new_net,
                                      rtl::Inst *old_from, rtl::Inst *old_to,
                                      const std::string &old_from_port,
                                      const std::string &old_to_port,
                                      rtl::Inst *new_from, rtl::Inst *new_to,
                                      const std::string &new_from_port,
                                      const std::string &new_to_port,
                                      const std::string &route_name)
{
    size_t changed = 0;
    std::vector<std::vector<Wire>> affected_routes;
    for (size_t index = 0; index < old_net.routes.size();)
    {
        rtl::NetRouteBinding &binding = old_net.routes[index];
        if (binding.from != old_from || binding.to != old_to ||
            binding.from_port != old_from_port ||
            binding.to_port != old_to_port || binding.route_name != route_name)
        {
            ++index;
            continue;
        }

        if (std::vector<Wire> *route = routeBindingStorage(binding);
            route && !route->empty())
        {
            affected_routes.push_back(*route);
        }

        rtl::NetRouteBinding replacement = binding;
        replacement.from = new_from;
        replacement.to = new_to;
        replacement.from_port = new_from_port;
        replacement.to_port = new_to_port;
        if (&old_net == &new_net)
        {
            binding = std::move(replacement);
            ++index;
        }

        else
        {
            old_net.eraseRouteBinding(index);
            replacement.route_id = 0;
            new_net.appendRouteBinding(std::move(replacement));
            // Existing receiver bindings and their stable IDs are unchanged.
            // Only the transferred branch needs registering; rebuilding the
            // receiver here revisits its entire growing fanout tree for every
            // suffix.
            auto &transferred = new_net.routes.back();
            if (auto *route = routeBindingStorage(transferred);
                route && !route->empty())
            {
                registerNetRouteTiles(new_net, *route,
                                      new_net.routes.size() - 1);
            }

        }

        ++changed;
    }

    // Retargeting changes the Net found through each routed tile, including an
    // existing partial prefix.
    if (changed != 0)
    {
        old_net.invalidateRouteLookup();
        new_net.invalidateRouteLookup();
        refreshNetRouteTiles(old_net, affected_routes);
    }

    return changed;
}

size_t fpga::retargetNetRouteSourceBindings(rtl::Net &net, rtl::Inst *old_from,
                                            const std::string &old_from_port,
                                            rtl::Inst *new_from,
                                            const std::string &new_from_port)
{
    size_t changed = 0;
    bool empty_binding = false;
    for (rtl::NetRouteBinding &binding : net.routes)
    {
        const auto *stored = routeBindingStorage(binding);
        empty_binding |= !stored || stored->empty();
        // Rollback can restore the upstream LUT while the generated passthrough
        // remains. Match the same source tree that unrouteSourceTreeImpl released.
        if ((binding.from == new_from && binding.from_port == new_from_port) ||
            !rtl::sameRouteSource(binding.from, binding.from_port, old_from, old_from_port))
        {
            continue;
        }

        binding.from = new_from;
        binding.from_port = new_from_port;
        ++changed;
    }

    if (changed != 0)
    {
        ++route_mutation_revision;
        net.invalidateRouteLookup();
        if (empty_binding)
            discardDuplicateEmptyBindings(net);
    }

    return changed;
}
// Move all bindings of one physical driver to its replacement, including restored aliases.
// Called by prepareRouteTaskEndpoints(), routing_test.cpp and rollbackRetargetsOriginalBinding().
// Each branch stores its own endpoint pointer and port, which a mask cannot update.

// Register the route's Tile ownership starting with its first fragment.
// Called by RouteDesign::ActiveRouteRequest::constRepair(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::routeDistributedLocalTask(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::tryCompleteMovingSourcePrefix(), RouteRepair::repairFromSource(),
// Tech::basic_string::char_traits::allocator::readDesignState(), attachNetRoute(),
// attachSharedDestinationLocalFanout(), groundFromSiblingAnchor(), installRetainedFork(),
// refreshNetRouteTiles(), retargetNetRouteBindings(), routeTaskTree(), routeTaskTreeBatch() and
// traceMovingConnection(), with calls in Mesh.cpp, arena_test.cpp, basic_landing_detour.cpp,
// cut_preview_work.cpp, destination_direct_move.cpp, destination_input_order.cpp,
// destination_input_preemption.cpp, destination_output_island.cpp, destination_prefix_output.cpp,
// destination_retained_shared_ce.cpp, destination_triangle.cpp, fanout_complete_input.cpp,
// fanout_diagnostic_work.cpp, fanout_docking_owner.cpp, fanout_gap_replay.cpp, fanout_local_trunk.cpp,
// fanout_numeric_landing.cpp, fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp,
// fanout_transit_local.cpp, landing_preemption.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp, lease_release_owner_work.cpp, moving_completed_retirement.cpp,
// moving_foreign_victim.cpp, moving_input_peer_scope.cpp, moving_local_gap_routing.cpp,
// moving_numeric_input_anchor.cpp, moving_partial_routing.cpp, moving_preemption_cycle.cpp,
// moving_source_exit_preemption.cpp, moving_terminal_ownership.cpp, moving_test.cpp, owner_working_set.cpp,
// ownership_query_work.cpp, partial_preemption.cpp, recursive_moving.cpp, repair_prefixes.cpp,
// route_region_replay.cpp, routing_puzzle.cpp, routing_test.cpp, source_boundary_restarts.cpp,
// source_candidate_inputs.cpp, source_exhausted_retry.cpp, source_fallback_precedence.cpp,
// source_input_branch_preemption.cpp, source_input_frontier.cpp, source_input_preemption.cpp,
// source_local_input.cpp, source_local_output.cpp, source_shared_terminal.cpp and truncated_shared_prefix.cpp.
void fpga::registerNetRouteTiles(rtl::Net &net, const std::vector<Wire> &route,
                                 size_t binding_index)
{
    registerNetRouteTilesFrom(net, route, 0, binding_index);
}

void fpga::registerNetRouteTilesFrom(rtl::Net &net,
                                     const std::vector<Wire> &route,
                                     size_t first_fragment,
                                     size_t binding_index)
{
    RouteHistoryScope history(&net, __func__);
    if (first_fragment < route.size())
        ++route_mutation_revision;
    if (binding_index == std::numeric_limits<size_t>::max())
    {
        for (size_t index = 0; index < net.routes.size(); ++index)
        {
            if (routeBindingStorage(net.routes[index]) == &route)
            {
                binding_index = index;
                break;
            }

        }

    }

    pnr::warnLongRoute(binding_index < net.routes.size() &&
                               !net.routes[binding_index].route_name.empty()
                           ? net.routes[binding_index].route_name : net.name,
                       route, first_fragment);
    uint64_t route_id = net.routeId(binding_index);
    for (size_t index = first_fragment; index < route.size(); ++index)
    {
        const Wire &fragment = route[index];
        Tile *from_tile =
            Device::current().getTile(fragment.from.x, fragment.from.y);
        if (from_tile)
        {
            addTileNetRef(*from_tile, net);
            from_tile->addRoutedBinding(&net, route_id, index);
        }

        Tile *to_tile = Device::current().getTile(fragment.to.x, fragment.to.y);
        if (to_tile)
        {
            addTileNetRef(*to_tile, net);
            to_tile->addRoutedBinding(&net, route_id, index);
        }

    }

}
// Publish the binding and the fragment indices in each Tile it touches.
// Called by RouteDesign::routeNetTaskImpl(), registerNetRouteTiles(), ownership_query_work.cpp, packing_perf.cpp and repair_trace_snapshots.cpp.
// Each fragment names its own endpoint Tiles.

// Return the first matching net that uses a specified typed Tile node.
// Called by brutalLocalExitFailure(), logTargetTileEntryTable(), nodeOwnerForDump() and
// printMovingTerminalAlternatives(), with calls in landing_preemption.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp, moving_test.cpp and routing_test.cpp.
rtl::Net *fpga::findNetByNode(Tile &tile, CBNodeNameType node_type, int node,
                              bool transit_only)
{
    std::vector<NetRouteRef> routes =
        findNetRoutesByNode(tile, node_type, node, transit_only);
    return routes.empty() ? nullptr : routes.front().net;
}

namespace
{
// Pack Tile coordinates into a key for the congestion audit.
// Called by CongestionAuditIndex::CongestionAuditIndex() and CongestionAuditIndex::bindings().
uint64_t auditCoordKey(Coord coord)
{
    return (uint64_t(uint32_t(coord.x)) << 32) | uint32_t(coord.y);
}

} // namespace

// Bindings are processed contiguously, so the last entry deduplicates repeated visits without a second per-tile hash table or copies of route fragments.
// Called by RouteCongestionTrace::~RouteCongestionTrace(), RouteDesign::failRouting(),
// RouteDesign::routeDesign() and dumpBackwardTerminalReport(), with calls in cut_preview_work.cpp,
// fanout_gap_replay.cpp, owner_working_set.cpp, packing_perf.cpp and route_region_replay.cpp.
// Each binding and its fragments contribute a distinct owner to the affected coordinates.
fpga::CongestionAuditIndex::CongestionAuditIndex(
    const std::vector<rtl::Net *> &nets)
    : design_nets(nets.begin(), nets.end())
{
    for (auto *net : design_nets)
    {
        if (!net)
            continue;
        for (size_t b = 0; b < net->routes.size(); ++b)
        {
            auto *route = routeBindingStorage(net->routes[b]);
            if (!route)
                continue;
            for (const auto &wire : *route)
            {
                auto index_coord = [&](Coord coord)
                {
                    auto &refs = by_tile[auditCoordKey(coord)];
                    if (refs.empty() || refs.back().net != net ||
                        refs.back().binding_index != b)
                        refs.push_back({net, b});
                };

                index_coord(wire.from);
                index_coord(wire.to);
                // Dedicated endpoints may also lease their resource-side pin.
                if (wire.type == Wire::WIRE_TILE_PIN && wire.local >= 0 &&
                    wire.endpoint().resource.x >= 0 && wire.endpoint().resource.y >= 0)
                    index_coord(wire.endpoint().resource);
            }

        }

    }

}

// Return an immutable empty range for coordinates untouched by any live route.
// Called by auditTileCongestionImpl().
const std::vector<fpga::NetRouteRef> &
fpga::CongestionAuditIndex::bindings(Coord tile) const
{
    static const std::vector<NetRouteRef> empty;
    auto found = by_tile.find(auditCoordKey(tile));
    return found == by_tile.end() ? empty : found->second;
}

// Compare a Tile's physical leases with the routed owners that claim them.
// Called by auditTileCongestion().
static fpga::CongestionAudit
auditTileCongestionImpl(fpga::Tile &tile, std::ostream &out,
                        const std::unordered_set<rtl::Net *> &nets,
                        const fpga::CongestionAuditIndex *index)
{
    CongestionAudit audit;
    auto inst_name = [](rtl::Inst *inst)
    {
        return inst && inst->cell_ref.peer ? inst->makeName(1000000)
                                           : std::string("<untyped-or-null>");
    };

    out << "TILE coord=(" << tile.coord.x << ',' << tile.coord.y
        << ") name=" << std::quoted(tile.full_name)
        << " cb=" << std::quoted(tile.cb_type ? tile.cb_type->name : "")
        << " authoritative=" << tile.routed_bindings_authoritative << '\n';
    auto mask = [&](const char *name, NodeMask bits)
    {
        out << "MASK " << name << "=[";
        bits.for_each_set_bit(
            [&](int node)
            {
                out << node << ',';
                return false;
            });
        out << "]\n";
    };

    mask("SRC", tile.cb.src_busy.nodes);
    mask("DST", tile.cb.dst_busy.nodes);
    mask("JOINT", tile.cb.joint_busy.nodes);
    mask("LOCAL", tile.cb.local_busy.nodes);
    mask("PIN", tile.pin_state.leased_nodes);
    mask("DEADEND", tile.cb.src_deadend.nodes);
    mask("DST_DEADEND", tile.cb.dst_deadend.nodes);
    mask("JOINT_DST_DEADEND", tile.cb.joint_dst_deadend.nodes);
    mask("INCOMING", tile.incoming_dst_nodes);
    for (const auto &[node, conn] : tile.input_local_reservations)
    {
        out << "PACKED_LOCAL node=" << node << " driver="
            << std::quoted(inst_name(conn ? conn->inst_ref.peer : nullptr))
            << " port="
            << std::quoted(conn && conn->port_ref.peer
                               ? conn->port_ref->makeName()
                               : "")
            << '\n';
    }

    for (const auto &[conn, bits] : tile.input_joint_reservations)
    {
        out << "PACKED_JOINT driver="
            << std::quoted(inst_name(conn ? conn->inst_ref.peer : nullptr))
            << '\n';
        mask("reserved_joints", bits);
    }

    struct Claim
    {
        rtl::Net *net;
        size_t binding;
        size_t fragment;
        bool owner;
        bool requires_lease;
    };

    std::map<std::pair<int, int>, std::vector<Claim>> claims;
    NodeMask required_tip_anchors;
    NodeMask required_incoming_dsts;
    // The design scope is the authority for object existence. Do not
    // dereference an indexed pointer that has disappeared from that scope.
    for (const auto &ref : tile.routedNets)
    {
        if (ref.peer && !nets.contains(ref.peer))
        {
            ++audit.stale_registrations;
            out << "STALE_NET_REF net_exists=0\n";
        }

    }

    auto inspect_binding = [&](rtl::Net *net, size_t b)
    {
        auto &binding = net->routes[b];
        auto *route = routeBindingStorage(binding);
        if (!route)
            return;
        bool touches = false;
        for (size_t f = 0; f < route->size(); ++f)
        {
            const Wire &wire = (*route)[f];
            // Resource pin leases use the endpoint's route-local number. They
            // do not require CB registrations or a second lease in generic
            // routes.
            if (wire.type == Wire::WIRE_TILE_PIN && wire.local >= 0 &&
                wire.local < CB_MAX_NODES &&
                sameCoord(wire.endpoint().resource, tile.coord) &&
                !sameCoord(wire.from, tile.coord))
                claims[{CB_NODE_LOCAL, wire.local}].push_back(
                    {net, b, f, !wire.shared, false});
            if (!sameCoord(wire.from, tile.coord) &&
                !sameCoord(wire.to, tile.coord))
                continue;
            touches = true;
            std::set<std::pair<int, int>> nodes{
                {CB_NODE_SRC, wire.jump},
                {CB_NODE_DST, wire.local},
                {CB_NODE_DST, wire.dst},
                {CB_NODE_LOCAL, wire.local},
                {CB_NODE_JOINT, wire.joint},
                {CB_NODE_JOINT, wire.joint2},
                {wire.from_node_type, wire.from_node},
                {wire.to_node_type, wire.to_node}};
            for (auto [kind, node] : nodes)
            {
                if (node < 0 || node >= CB_MAX_NODES)
                    continue;
                auto type = static_cast<CBNodeNameType>(kind);
                // A retained unfinished hop physically needs its anchor even
                // if buggy cleanup lost owns_anchor. Do not let the same
                // corrupted flag hide the missing lease from this independent
                // audit.
                bool tip_anchor = f + 1 == route->size() &&
                                   wire.type == Wire::WIRE_CROSSBAR &&
                                   wire.jump >= 0 && !wire.anchor_unrouted &&
                                   !sameCoord(wire.from, wire.to) &&
                                   sameCoord(wire.to, tile.coord) &&
                                   type == CB_NODE_DST && wire.dst == node;
                const bool incoming_dst =
                    wire.type == Wire::WIRE_CROSSBAR && wire.pos != 0 &&
                    sameCoord(wire.from, tile.coord) && type == CB_NODE_DST &&
                    wire.local == node;
                if (!tip_anchor && !incoming_dst &&
                    !routeUsesNode({&wire, 1}, tile, type, node, false,
                                         false))
                    continue;
                if (tip_anchor)
                    required_tip_anchors.setBit(node);
                // A FORK borrows its incoming DST; owns_dst=false does not make
                // that physical dependency optional. Audit it independently of
                // the exact ownership flag whose corruption can lose the lease.
                if (incoming_dst)
                    required_incoming_dsts.setBit(node);
                // Recheck the owning fragment flags directly, not the owner
                // lookup. A shared hop can own its anchor, never its
                // source-side DST.
                bool owns =
                    !wire.shared ||
                    (wire.type == Wire::WIRE_CROSSBAR && type == CB_NODE_DST &&
                     wire.owns_anchor && sameCoord(wire.to, tile.coord) &&
                     wire.dst == node);
                if (tip_anchor)
                    owns = wire.owns_anchor;
                if (incoming_dst && !wire.owns_dst &&
                    !(wire.owns_anchor && sameCoord(wire.to, tile.coord) &&
                      wire.dst == node))
                    owns = false;
                if (wire.type == Wire::WIRE_ROUTE_EDGE)
                    owns = !wire.shared &&
                           ((wire.owns_dst && wire.to == tile.coord &&
                             wire.to_node_type == kind && wire.to_node == node) ||
                            (wire.owns_from && wire.from == tile.coord &&
                             wire.from_node_type == kind && wire.from_node == node));
                // Numeric takeoff deliberately does not lease its LOCAL source:
                // several branches may leave the same physical output.
                // Dedicated routers can lease it, but its absence alone is not
                // an error.
                bool source_reference =
                    type == CB_NODE_LOCAL &&
                    ((wire.type == Wire::WIRE_CROSSBAR && wire.pos == 0) ||
                     (wire.type == Wire::WIRE_TILE_PIN &&
                      wire.endpoint().pin_dir == TILE_PIN_OUTPUT));
                claims[{kind, node}].push_back(
                    {net, b, f, owns, !source_reference});
            }

        }

        if (touches)
        {
            bool registered =
                tile.routed_bindings_authoritative
                    ? std::any_of(tile.routed_bindings.begin(),
                                  tile.routed_bindings.end(),
                                  [&](const auto &ref)
                                  {
                                      return ref.net == net &&
                                             net->findRouteBindingById(
                                                 ref.route_id) == b;
                                  })
                    : std::any_of(tile.routedNets.begin(),
                                  tile.routedNets.end(), [&](const auto &ref)
                                  { return ref.peer == net; });
            if (!registered)
            {
                ++audit.missing_registrations;
                out << "MISSING_REGISTRATION net="
                    << std::quoted(net->makeName(1000000)) << " binding=" << b
                    << " route=" << std::quoted(binding.route_name) << '\n';
            }

        }

    };

    if (index)
    {
        for (const auto &ref : index->bindings(tile.coord))
            inspect_binding(ref.net, ref.binding_index);
    }

    else
    {
        for (rtl::Net *net : nets)
        {
            if (!net)
                continue;
            for (size_t b = 0; b < net->routes.size(); ++b)
                inspect_binding(net, b);
        }

    }

    for (const auto &ref : tile.routed_bindings)
    {
        if (!ref.net || !nets.contains(ref.net))
        {
            ++audit.stale_registrations;
            out << "INDEX route_id=" << ref.route_id
                << " net_exists=0 valid=0\n";
            continue;
        }

        size_t b =
            ref.net ? ref.net->findRouteBindingById(ref.route_id) : SIZE_MAX;
        auto *route = ref.net && b < ref.net->routes.size()
                          ? routeBindingStorage(ref.net->routes[b])
                          : nullptr;
        bool valid =
            route && std::any_of(route->begin(), route->end(),
                                 [&](const Wire &w)
                                 {
                                     return sameCoord(w.from, tile.coord) ||
                                            sameCoord(w.to, tile.coord);
                                 });
        out << "INDEX net="
            << std::quoted(ref.net ? ref.net->makeName(1000000) : "")
            << " route_id=" << ref.route_id << " binding=" << b
            << " net_exists=1 valid=" << valid << '\n';
        if (!valid)
            ++audit.stale_registrations;
    }

    for (auto type : {CB_NODE_SRC, CB_NODE_DST, CB_NODE_JOINT, CB_NODE_LOCAL})
    {
        NodeMask leased = congestionNodeMask(tile.cb, type);
        if (type == CB_NODE_LOCAL)
            leased |= tile.pin_state.leased_nodes;
        leased.for_each_set_bit(
            [&](int n)
            {
                claims[{type, n}];
                return false;
            });
    }

    for (const auto &[key, users] : claims)
    {
        auto [kind, node] = key;
        auto type = static_cast<CBNodeNameType>(kind);
        bool leased = congestionNodeMask(tile.cb, type).testBit(node) ||
                      (type == CB_NODE_LOCAL &&
                       tile.pin_state.leased_nodes.testBit(node));
        size_t owners = std::count_if(users.begin(), users.end(),
                                      [](const Claim &c) { return c.owner; });
        bool requires_lease =
            (type == CB_NODE_DST && (required_tip_anchors.testBit(node) ||
                                     required_incoming_dsts.testBit(node))) ||
            std::any_of(users.begin(), users.end(), [](const Claim &c)
                        { return c.owner && c.requires_lease; });
        const char *label = type == CB_NODE_SRC     ? "SRC"
                            : type == CB_NODE_DST   ? "DST"
                            : type == CB_NODE_JOINT ? "JOINT"
                                                    : "LOCAL";
        const std::string *name =
            tile.cb_type ? tile.cb_type->nodeName(type, node) : nullptr;
        // Multiple same-source replicas/RTL aliases are valid. Different driver
        // ports are not, even when every lease and registration has a live
        // owner.
        const rtl::NetRouteBinding *source = nullptr;
        bool conflicting = false;
        for (const auto &claim : users)
        {
            const auto &binding = claim.net->routes[claim.binding];
            if (!binding.from)
                continue; // no source identity available to compare
            if (!source)
                source = &binding;
            else if (!rtl::sameRouteSource(source->from, source->from_port,
                                           binding.from, binding.from_port))
                conflicting = true;
        }

        audit.conflicting_driver_nodes += conflicting;
        const char *status = leased ? (conflicting ? "CONFLICTING_DRIVERS"
                                       : owners    ? "VERIFIED"
                                                   : "UNOWNED_LEASE")
                                    : (requires_lease ? "MISSING_LEASE"
                                       : owners       ? "SOURCE_REFERENCE"
                                                      : "NONOWNING_REFERENCE");
        audit.leased_nodes += leased;
        audit.orphan_leases += leased && !owners;
        audit.missing_leases += !leased && requires_lease;
        out << "NODE type=" << label << " id=" << node
            << " name=" << std::quoted(name ? *name : "")
            << " leased=" << leased << " claims=" << users.size()
            << " owners=" << owners << " status=" << status << '\n';
        for (const Claim &claim : users)
        {
            const auto &binding = claim.net->routes[claim.binding];
            const Wire &w =
                binding.owner->wires[binding.route_index][claim.fragment];
            out << "PROOF net=" << std::quoted(claim.net->makeName(1000000))
                << " route=" << std::quoted(binding.route_name)
                << " binding=" << claim.binding
                << " storage=" << binding.route_index
                << " fragment=" << claim.fragment << " owns=" << claim.owner
                << " shared=" << w.shared << " owns_dst=" << w.owns_dst
                << " owns_anchor=" << w.owns_anchor << " pos=" << w.pos
                << " type=" << w.type << " pin_dir=" << w.endpoint().pin_dir
                << " from_node=" << w.from_node_type << ':' << w.from_node
                << " to_node=" << w.to_node_type << ':' << w.to_node
                << " from=(" << w.from.x << ',' << w.from.y << ") to=("
                << w.to.x << ',' << w.to.y << ")"
                << " local=" << w.local << " src=" << w.jump << " dst=" << w.dst
                << " joint=" << w.joint << " joint2=" << w.joint2
                << " driver=" << std::quoted(inst_name(binding.from))
                << " sink=" << std::quoted(inst_name(binding.to))
                << " complete="
                << isRouteComplete(binding.owner->wires[binding.route_index])
                << '\n';
        }

    }

    out << "AUDIT leased=" << audit.leased_nodes
        << " unowned=" << audit.orphan_leases
        << " missing_lease=" << audit.missing_leases
        << " missing_registration=" << audit.missing_registrations
        << " stale_registration=" << audit.stale_registrations
        << " conflicting_drivers=" << audit.conflicting_driver_nodes << '\n';
    return audit;
}

// Audit a Tile's leases and owners by scanning the supplied design nets.
// Called by RouteDesign::failRouting() and RouteRepair::repairFromSource(), with calls in Mesh.cpp,
// arena_test.cpp, basic_detour.cpp, basic_free_detour.cpp, basic_landing_detour.cpp,
// basic_local_templates.cpp, basic_search_budget.cpp, basic_transit_local.cpp, fanout_complete_input.cpp,
// fanout_docking_owner.cpp, fanout_gap_replay.cpp, fanout_local_trunk.cpp, fanout_numeric_landing.cpp,
// fanout_numeric_seed.cpp, fanout_search_budget.cpp, fanout_shared_input_repair.cpp,
// fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp, fanout_transit_local.cpp,
// fanout_trunk_handoff.cpp, fixed_endpoint_preemption.cpp, fixed_endpoint_routing.cpp,
// landing_preemption.cpp, incremental_constant_packing.cpp, incremental_landing_packing.cpp,
// lease_release_owner_work.cpp, moving_test.cpp, moving_tile_reentry.cpp, packing_perf.cpp,
// partial_preemption.cpp, recursive_moving.cpp, routing_test.cpp, source_fallback_precedence.cpp,
// source_input_frontier.cpp and src/tests/pnr/pnr.cpp.
//
// The exhaustive entry remains the reference implementation for audit checks.
fpga::CongestionAudit
fpga::auditTileCongestion(Tile &tile, std::ostream &out,
                          const std::vector<rtl::Net *> &design_nets)
{
    std::unordered_set<rtl::Net *> nets(design_nets.begin(), design_nets.end());
    return auditTileCongestionImpl(tile, out, nets, nullptr);
}

// Audit a Tile's leases and owners using the prebuilt binding index.
// Called by RouteCongestionTrace::blocked(), RouteCongestionTrace::~RouteCongestionTrace(),
// RouteDesign::failRouting(), RouteDesign::sinkMoving(), RouteDesign::routeDesign() and
// dumpBackwardTerminalReport(), with calls in cut_preview_work.cpp, fanout_gap_replay.cpp,
// owner_working_set.cpp, packing_perf.cpp and route_region_replay.cpp.
//
// The indexed entry shares all lease and registration verification logic.
fpga::CongestionAudit
fpga::auditTileCongestion(Tile &tile, std::ostream &out,
                          const CongestionAuditIndex &index)
{
    return auditTileCongestionImpl(tile, out, index.nets(), &index);
}

namespace
{
// Read the net selected for route-history diagnostics.
// Called by RouteHistoryScope::RouteHistoryScope() and unrouteNetRoutesFromNodes().
const std::string &routeHistoryNet()
{
    static const std::string selected = []
    {
        const char *value = std::getenv("SCALEPNR_ROUTE_HISTORY_NET");
        return value ? std::string(value) : std::string{};
    }();
    return selected;
}

thread_local std::string_view route_history_actor;
thread_local size_t route_history_sequence = 0;

// Select the configured stream for route-history output.
// Called by RouteHistoryScope::RouteHistoryScope(), RouteHistoryScope::~RouteHistoryScope() and traceHistoryOwnerLookup().
std::ostream &routeHistoryOutput()
{
    // A dash shares stdout with the per-task trace without opening or
    // truncating it.
    const char *path = std::getenv("SCALEPNR_ROUTE_HISTORY_LOG");
    if (path && std::string_view(path) == "-")
        return std::cout;
    static std::ofstream out(
        []
        {
            const char *value = std::getenv("SCALEPNR_ROUTE_HISTORY_LOG");
            return value && *value ? value : "routing_node_history.log";
        }());
    if (!out)
        throw std::runtime_error("cannot write route ownership history");
    return out;
}

struct RouteHistoryWatch
{
    int x = -1, y = -1, node = -1;
    CBNodeNameType type = CB_NODE_DST;
};

// Decode the configured Tile coordinates and typed node to watch for lease changes.
// Called by RouteHistoryScope::RouteHistoryScope(), RouteHistoryScope::~RouteHistoryScope(),
// RouteOwnerQueries::allMatch(), allNetOwnersMatch(), traceHistoryOwnerLookup() and
// unrouteNetRoutesFromNodes().
const RouteHistoryWatch &routeHistoryWatch()
{
    static const RouteHistoryWatch watch = []
    {
        RouteHistoryWatch w;
        const char *value = std::getenv("SCALEPNR_ROUTE_HISTORY_NODE");
        char kind[8] = {};
        if (!value || std::sscanf(value, "%d,%d,%7[^,],%d", &w.x, &w.y, kind,
                                  &w.node) != 4)
            return RouteHistoryWatch{};
        std::string_view label(kind);
        if (label == "SRC")
            w.type = CB_NODE_SRC;
        else if (label == "DST")
            w.type = CB_NODE_DST;
        else if (label == "JOINT")
            w.type = CB_NODE_JOINT;
        else if (label == "LOCAL")
            w.type = CB_NODE_LOCAL;
        else
            return RouteHistoryWatch{};
        if (w.x < 0 || w.y < 0 || w.node < 0 || w.node >= CB_MAX_NODES)
            return RouteHistoryWatch{};
        return w;
    }();
    return watch;
}

std::unordered_set<rtl::Net *> route_history_discovered;

// Check the watched Crossbar or pin resource for an active lease.
// Called by RouteHistoryScope::RouteHistoryScope() and RouteHistoryScope::~RouteHistoryScope().
bool watchedLease(const Tile &tile, const RouteHistoryWatch &watch)
{
    return congestionNodeMask(tile.cb, watch.type).testBit(watch.node) ||
           (watch.type == CB_NODE_LOCAL && tile.isPinNodeLeased(watch.node));
}

// Trace ownership lookups that touch the configured history node.
// Called by findNetOwnersByNode().
// Each matching binding has its own route and fragment position to report.
void traceHistoryOwnerLookup(Tile &tile, CBNodeNameType type, int node,
                             const std::vector<NetRouteRef> &result)
{
    const auto &watch = routeHistoryWatch();
    if (node != watch.node || type != watch.type || tile.coord.x != watch.x ||
        tile.coord.y != watch.y)
        return;
    auto &out = routeHistoryOutput();
    out << "OWNER_LOOKUP tile=(" << watch.x << ',' << watch.y
        << ") kind=" << static_cast<int>(type) << " node=" << node
        << " leased=" << congestionNodeMask(tile.cb, type).testBit(node)
        << " returned=" << result.size()
        << " actor=" << std::quoted(std::string(route_history_actor)) << '\n';
    for (const auto &ref : result)
    {
        auto &binding = ref.net->routes[ref.binding_index];
        auto *route = routeBindingStorage(binding);
        out << "LOOKUP_OWNER net=" << std::quoted(ref.net->makeName(1000000))
            << " binding=" << ref.binding_index
            << " route=" << std::quoted(binding.route_name) << '\n';
        if (!route)
            continue;
        for (size_t f = 0; f < route->size(); ++f)
        {
            const Wire &w = (*route)[f];
            if (!routeUsesNode({&w, 1}, tile, type, node, false, false))
                continue;
            bool owns =
                !w.shared || (w.type == Wire::WIRE_CROSSBAR &&
                              type == CB_NODE_DST && w.owns_anchor &&
                              sameCoord(w.to, tile.coord) && w.dst == node);
            if (w.type == Wire::WIRE_ROUTE_EDGE)
                owns = !w.shared &&
                       ((w.owns_dst && w.to == tile.coord &&
                         w.to_node_type == type && w.to_node == node) ||
                        (w.owns_from && w.from == tile.coord &&
                         w.from_node_type == type && w.from_node == node));
            out << "LOOKUP_PROOF fragment=" << f << " verified_owner=" << owns
                << " from=(" << w.from.x << ',' << w.from.y << ") to=("
                << w.to.x << ',' << w.to.y << ')' << " local=" << w.local
                << " dst=" << w.dst << " shared=" << w.shared
                << " owns_dst=" << w.owns_dst
                << " owns_anchor=" << w.owns_anchor << '\n';
        }

    }

    out.flush();
}

} // namespace

// Record the acting net and initial watched lease for a route-history scope.
// Called by RouteRepair::repairFromSource(), RouteRepair::run(),
// TaskCongestionDiagnostic::TaskCongestionDiagnostic(), attachNetRoute(), detachNetRouteDestinationImpl(),
// discardNetBranch(), preserveSurvivingSourcePrefix(), registerNetRouteTilesFrom(), trimNetRouteToTakeoff(),
// truncateNetRoute(), unrouteLastRouteStep(), unrouteNetBranch(), unrouteNetRoute(), unrouteNetRouteFromNodes()
// and unrouteNetRouteTree(), with calls in routing_test.cpp.
fpga::RouteHistoryScope::RouteHistoryScope(rtl::Net *net, const char *operation,
                                           std::string_view actor)
    : operation(operation)
{
    pnr::MovingRollback::changing(net);
    const auto &watch = routeHistoryWatch();
    if (routeHistoryNet().empty() && watch.node < 0)
        return;
    active = true;
    previous_actor = route_history_actor;
    if (!actor.empty())
        route_history_actor = actor;
    if (watch.node >= 0)
    {
        if (Tile *tile = Device::current().getTile(watch.x, watch.y))
        {
            watch_valid = true;
            watched_net = net;
            watched_lease = watchedLease(*tile, watch);
        }

    }

    if (!net || (!route_history_discovered.contains(net) &&
                 (routeHistoryNet().empty() ||
                  net->makeName(1000000) != routeHistoryNet())))
        return;
    selected = net;
    id = ++route_history_sequence;
    auto &out = routeHistoryOutput();
    out << "HISTORY_BEGIN id=" << id << " operation=" << operation
        << " actor=" << std::quoted(std::string(route_history_actor)) << '\n';
    dumpNetRouteHistory(*selected, out);
    out.flush();
}

// Invalidates diagnostics and request-local free-search snapshots after route edits.
// Called by RouteCongestionTrace::blocked(), RouteCongestionTrace::sameSnapshot(),
// RouteCongestionTrace::~RouteCongestionTrace(), RouteDesign::sinkMoving(),
// RouteOwnerQueries::allMatch(), RouteRepair::RepairPhaseTimer::RepairPhaseTimer() and
// RouteRepair::RepairPhaseTimer::~RepairPhaseTimer(), with calls in cut_preview_work.cpp,
// fanout_gap_replay.cpp, lease_release_owner_work.cpp, packing_perf.cpp, repair_trace_snapshots.cpp and
// route_region_replay.cpp.
uint64_t fpga::routeMutationRevision()
{
    return route_mutation_revision;
}

// Report the watched lease change and restore the enclosing route-history actor.
// Called on scope exit in RouteRepair::repairFromSource(), RouteRepair::run(),
// TaskCongestionDiagnostic::TaskCongestionDiagnostic(), attachNetRoute(), detachNetRouteDestinationImpl(),
// discardNetBranch(), preserveSurvivingSourcePrefix(), registerNetRouteTilesFrom(), trimNetRouteToTakeoff(),
// truncateNetRoute(), unrouteLastRouteStep(), unrouteNetBranch(), unrouteNetRoute(), unrouteNetRouteFromNodes()
// and unrouteNetRouteTree(), with calls in routing_test.cpp.
fpga::RouteHistoryScope::~RouteHistoryScope()
{
    if (watch_valid)
    {
        const auto &watch = routeHistoryWatch();
        Tile *tile = Device::current().getTile(watch.x, watch.y);
        const bool after = tile && watchedLease(*tile, watch);
        if (after != watched_lease)
        {
            auto &out = routeHistoryOutput();
            out << "WATCH_TRANSITION operation=" << operation
                << " actor=" << std::quoted(std::string(route_history_actor))
                << " net="
                << std::quoted(watched_net ? watched_net->makeName(1000000)
                                           : "<none>")
                << " tile=(" << watch.x << ',' << watch.y
                << ") kind=" << static_cast<int>(watch.type)
                << " node=" << watch.node << " before=" << watched_lease
                << " after=" << after << '\n';
            // Discover the actor even when no owner survives. Thereafter record
            // this net's full before/after trees, including mutations that
            // leave bits set.
            if (watched_net)
            {
                route_history_discovered.insert(watched_net);
                if (!selected)
                {
                    selected = watched_net;
                    id = ++route_history_sequence;
                    out << "HISTORY_DISCOVERED id=" << id
                        << " operation=" << operation
                        << " before_tree_unavailable=1\n";
                }

            }

            out.flush();
        }

    }

    if (selected)
    {
        auto &out = routeHistoryOutput();
        out << "HISTORY_AFTER id=" << id << " operation=" << operation
            << " actor=" << std::quoted(std::string(route_history_actor))
            << '\n';
        dumpNetRouteHistory(*selected, out);
        out << "HISTORY_END id=" << id << '\n';
        out.flush();
    }

    if (active)
        route_history_actor = previous_actor;
}

namespace
{
std::span<const Wire> registeredTileFragments(std::span<const Wire> route,
                                             const Tile::RoutedBinding *registration)
{
    if (!registration || registration->first_fragment >= registration->past_last_fragment ||
        registration->past_last_fragment == std::numeric_limits<uint32_t>::max() ||
        registration->past_last_fragment > route.size())
        return route;
    return route.subspan(registration->first_fragment,
                         registration->past_last_fragment - registration->first_fragment);
}
// Select the published range for a Tile or use the whole route when its range is unavailable.
// Called by findNetRoutesByNode(), visitNodeRoutes(), RouteOwnerQueries::allMatch() and findNetRouteCutVictims().
} // namespace

// Return every route binding using a physical node so shared/stale ownership is handled atomically.
// Called by RouteDesign::preemptTakeoff(), findNetByNode(), fixedInputHasUsablePredecessor() and
// proveConstCanUseOtherWay(), with calls in basic_landing_detour.cpp, fanout_shared_input_repair.cpp,
// landing_preemption.cpp, moving_test.cpp, partial_preemption.cpp, routing_test.cpp and
// source_fallback_precedence.cpp.
std::vector<NetRouteRef> fpga::findNetRoutesByNode(Tile &tile,
                                                   CBNodeNameType node_type,
                                                   int node, bool transit_only)
{
    std::vector<NetRouteRef> result;
    visitTileBindings(tile, nullptr, [&](rtl::Net &net, size_t index,
                                         const Tile::RoutedBinding *registration)
    {
        if (index < net.routes.size())
            if (const auto *route = routeBindingStorage(net.routes[index]);
                route && routeUsesNode(registeredTileFragments(*route, registration),
                                       tile, node_type, node, transit_only, false))
                result.push_back({&net, index});
        return false;
    });

    return result;
}
// Return every binding using the node, including shared route fragments.
// Called by RouteDesign::preemptTakeoff(), findNetByNode(), fixedInputHasUsablePredecessor(), proveConstCanUseOtherWay() and routing regressions.

namespace
{
// Apply the predicate to lease owners or to every route that uses the typed node.
// Called by allNetOwnersMatch(), allNetRouteUsersMatch() and findNetOwnersByNode().
// Bindings that share a lease still have separate physical endpoints.
template <bool OwnersOnly = true, class Accept>
bool visitNodeRoutes(Tile &tile, CBNodeNameType node_type, int node,
                     bool transit_only, Accept &&accept,
                     OwnershipQueryWork *work = nullptr)
{
    if (work)
        ++work->queries;
    bool found_owner = false;
    const bool rejected = visitTileBindings(tile, work, [&](rtl::Net &net, size_t index,
                                                           const Tile::RoutedBinding *registration)
    {
        if (index >= net.routes.size())
            return false;
        const auto *route = routeBindingStorage(net.routes[index]);
        if (!route)
            return false;
        const auto fragments = registeredTileFragments(*route, registration);
        if (!routeUsesNode(fragments, tile, node_type, node, transit_only, OwnersOnly, work))
            return false;
        found_owner = found_owner || OwnersOnly ||
            routeUsesNode(fragments, tile, node_type, node, transit_only, true, work);
        return !accept({&net, index});
    });
    return found_owner && !rejected;
}


// Look for each registered binding's use of the node within the Tile's fragment range.
// Called by allNetOwnersMatch(), allNetRouteUsersMatch() and findNetOwnersByNode().
} // namespace

bool fpga::RouteOwnerQueries::allMatch(
    Tile &tile, CBNodeNameType type, int node,
    const std::function<bool(const NetRouteRef &)> &accept, bool transit_only)
{
    ++counts.queries;
    if (node < 0 || node >= CB_MAX_NODES || type > CB_NODE_DST)
        return false;
    // Keep opt-in owner tracing on its exhaustive, uncached diagnostic path.
    const auto &watch = routeHistoryWatch();
    if (node == watch.node && type == watch.type && tile.coord.x == watch.x &&
        tile.coord.y == watch.y)
        return allNetOwnersMatch(tile, type, node, accept, transit_only);
    // Preemption/publication invalidates every stored binding index and owner.
    if (revision != routeMutationRevision())
    {
        tiles.clear();
        revision = routeMutationRevision();
    }

    auto found = tiles.find(&tile);
    if (found == tiles.end())
    {
        // Retain each visited Tile for this search. Clearing the entire index
        // at 64 Tiles made broad searches repeatedly rebuild unchanged route
        // owners. The query object dies with the search; mutations invalidate
        // it above.
        auto &indexed = tiles[&tile];
        ++counts.tile_builds;
        visitTileBindings(tile, &counts, [&](rtl::Net &net, size_t index,
                                            const Tile::RoutedBinding *registration)
        {
            if (index >= net.routes.size())
                return false;
            const auto *route = routeBindingStorage(net.routes[index]);
            if (!route)
                return false;
            for (const Wire &w : registeredTileFragments(*route, registration))
            {
                ++counts.fragment_visits;
                const bool from = sameCoord(w.from, tile.coord);
                const bool to = sameCoord(w.to, tile.coord);
                if (!from && !to)
                    continue;
                // The fragment dispatch below has already identified its owners.
                auto remember = [&](CBNodeNameType kind, int id)
                {
                    if (id < 0 || id >= CB_MAX_NODES || kind > CB_NODE_DST)
                        return;
                    const std::span<const Wire> one(&w, 1);
                    auto &owners = indexed[kind * CB_MAX_NODES + id];
                    const bool same_binding = !owners.empty() &&
                        owners.back().ref.net == &net &&
                        owners.back().ref.binding_index == index;
                    if (same_binding && owners.back().transit)
                        return;
                    const bool transit = routeUsesNode(one, tile, kind, id, true, true, &counts);
                    // All fragments of this binding are consecutive in the scan.
                    if (same_binding)
                    {
                        owners.back().transit = transit;
                        return;
                    }
                    owners.push_back({{&net, index}, transit});
                };
                // Record an owned node in registration order and merge transit eligibility across its fragments.
                // Called by RouteOwnerQueries::allMatch() while indexing the current Tile.

                // A shared replica owns only an explicitly reserved compact anchor.
                if (w.shared)
                {
                    if (to && w.type == Wire::WIRE_CROSSBAR && w.owns_anchor)
                        remember(CB_NODE_DST, w.dst);
                    continue;
                }

                if (w.type == Wire::WIRE_ROUTE_EDGE)
                {
                    if (from && w.owns_from)
                        remember(static_cast<CBNodeNameType>(w.from_node_type),
                                 w.from_node);
                    if (to && !w.anchor_unrouted && w.owns_dst && w.to_node_type >= 0 &&
                        w.to_node_type <= CB_NODE_DST)
                        remember(static_cast<CBNodeNameType>(w.to_node_type),
                                 w.to_node);
                }

                else if (w.type == Wire::WIRE_CROSSBAR)
                {
                    if (from)
                    {
                        remember(CB_NODE_SRC, w.jump);
                        if (w.pos == 0)
                            remember(CB_NODE_LOCAL, w.local);
                        else if (w.owns_dst)
                            remember(CB_NODE_DST, w.local);
                        remember(CB_NODE_JOINT, w.joint);
                        remember(CB_NODE_JOINT, w.joint2);
                    }

                    if (to && w.owns_anchor)
                        remember(CB_NODE_DST, w.dst);
                }

                else if (w.type == Wire::WIRE_TILE_PIN && from)
                {
                    remember(CB_NODE_LOCAL, w.local);
                }

            }

            return false;
        });
        found = tiles.find(&tile);
    }

    const auto owners =
        found->second.find(unsigned(type) * CB_MAX_NODES + node);
    if (owners == found->second.end())
        return false;
    bool any = false;
    const auto &entries = owners->second;
    const size_t rejected = firstRouteMatch(0, entries.size(), [&](size_t i)
    {
        const auto &owner = entries[i];
        if (transit_only && !owner.transit)
            return false;
        any = true;
        return !accept(owner.ref);
    });
    return any && rejected == entries.size();
}
// Index a Tile's typed owners within the fragment ranges of its live bindings.
// Called by movingConnectedPrefixSize(), RouteRepair::visitGapHop(), RouteRepair::repairFromSource(), releaseFragmentWithOwners(), releaseTypedNode(), owner_working_set.cpp and ownership_query_work.cpp.

// Return only bindings that own the node lease; shared route-tree replicas are excluded.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::preemptTakeoff(), RouteDesign::repairTaskGapsImpl(),
// RouteRepair::run(), allNetOwnersMatch(), attachSharedDestinationLocalFanout(), auditRouteReachability(),
// extendPartialRoute(), groundFromSiblingAnchor(), localRouteNodeOwnedByNet(), movingConnectedPrefixSize() and
// reuseCompletedMovedInput(), with calls in 6.1_close_nearby_gap.cpp, fanout_gap_replay.cpp,
// fanout_numeric_landing.cpp, fanout_shared_input_repair.cpp, fixed_endpoint_preemption.cpp,
// lease_release_owner_work.cpp, moving_local_gap_routing.cpp, moving_partial_routing.cpp,
// moving_terminal_ownership.cpp, moving_test.cpp, ownership_query_work.cpp, partial_preemption.cpp,
// repair_prefixes.cpp, routing_test.cpp, source_boundary_restarts.cpp, source_candidate_inputs.cpp,
// source_fallback_precedence.cpp and truncated_shared_prefix.cpp.
std::vector<NetRouteRef> fpga::findNetOwnersByNode(Tile &tile,
                                                   CBNodeNameType node_type,
                                                   int node, bool transit_only,
                                                   OwnershipQueryWork *work)
{
    std::vector<NetRouteRef> result;
    visitNodeRoutes(
        tile, node_type, node, transit_only,
        [&](const NetRouteRef &ref)
        {
            result.push_back(ref);
            return true;
        },
        work);
    traceHistoryOwnerLookup(tile, node_type, node, result);
    return result;
}

// Read-only query: require at least one real owner and every owner to match.
// Called by RouteDesign::sinkMoving(), RouteDesign::preemptLandingTerminal(),
// RouteOwnerQueries::allMatch(), Tile.cpp:constantInputPathAvailable() and repairFromRetainedFork(),
// with calls in partial_preemption.cpp.
bool fpga::allNetOwnersMatch(
    Tile &tile, CBNodeNameType node_type, int node,
    const std::function<bool(const NetRouteRef &)> &accept, bool transit_only)
{
    const auto &watch = routeHistoryWatch();
    if (node == watch.node && node_type == watch.type &&
        tile.coord.x == watch.x && tile.coord.y == watch.y)
    {
        // Keep opt-in ownership proofs exhaustive even for a short-circuit
        // query.
        const auto owners =
            findNetOwnersByNode(tile, node_type, node, transit_only);
        return !owners.empty() &&
               std::all_of(owners.begin(), owners.end(), accept);
    }

    return visitNodeRoutes(tile, node_type, node, transit_only, accept);
}

// Require a physical lease owner and apply the predicate to shared users as well.
// Called by inputMandatoryJointsAvailable() before selecting a placement.
bool fpga::allNetRouteUsersMatch(
    Tile &tile, CBNodeNameType node_type, int node,
    const std::function<bool(const NetRouteRef &)> &accept)
{
    return visitNodeRoutes<false>(tile, node_type, node, false, accept);
}

// Unroute the specified binding and update its resource ownership.
// Called by RouteDesign::driverMoving(), RouteDesign::preemptLocalConstBranch(),
// RouteDesign::routeDesign(), RouteDesign::routeDistributedLocalTask(), discardNetBranch(),
// unrouteLastRouteStep() and unrouteNetConnection(), with calls in 3.3_endpoint_preemption_proof.cpp,
// arena_test.cpp, basic_detour.cpp, basic_landing_detour.cpp, basic_local_templates.cpp,
// basic_search_budget.cpp, basic_transit_local.cpp, fanout_complete_input.cpp, fanout_docking_owner.cpp,
// fanout_gap_replay.cpp, fanout_numeric_landing.cpp, fanout_numeric_seed.cpp, fanout_source_priority.cpp,
// fanout_transit_local.cpp, moving_numeric_input_anchor.cpp, moving_test.cpp, owner_working_set.cpp,
// ownership_query_work.cpp, packing_perf.cpp, recursive_moving.cpp, repair_prefixes.cpp, routing_test.cpp,
// source_candidate_inputs.cpp, source_fallback_precedence.cpp, source_input_branch_preemption.cpp,
// source_input_frontier.cpp, source_shared_terminal.cpp, src/tests/pnr/pnr.cpp and truncated_shared_prefix.cpp.
bool fpga::unrouteNetRoute(rtl::Net &net, size_t route_binding_index)
{
    RouteHistoryScope history(&net, __func__);
    if (route_binding_index >= net.routes.size())
    {
        return false;
    }

    rtl::NetRouteBinding &binding = net.routes[route_binding_index];
    std::vector<Wire> *route = routeBindingStorage(binding);
    if (!route || route->empty())
    {
        return false;
    }

    // Preserve one owner whenever another branch of this source still uses the
    // prefix.
    preserveSurvivingSourcePrefix(net, route_binding_index);
    std::vector<Wire> removed = *route;
    route->clear();
    // A physical node may still be owned by another net, including protected
    // infrastructure. Release only nodes with no remaining live route owner.
    clearRouteLeases(removed, true);

    refreshNetRouteTiles(net, {removed});
    return true;
}

// Remove the suffix beginning at one physical node while retaining the committed prefix immediately before that node.
// Used in routing_test.cpp.
bool fpga::unrouteNetRouteFromNode(rtl::Net &net, size_t route_binding_index,
                                   Coord tile_coord, CBNodeNameType node_type,
                                   int node)
{
    return unrouteNetRouteFromNodes(
        net, route_binding_index, {RouteCutNode{tile_coord, node_type, node}});
}

// Give a completed replacement ownership of a anchor released by a cut.
// Called by RouteDesign::sinkMoving(), RouteDesign::tryCompleteMovingSourcePrefix(),
// extendPartialRoute() and traceMovingConnection(), with calls in moving_test.cpp.
void fpga::leaseRebuiltArrival(Wire &departure, Wire &entry)
{
    const int dst = routeAnchorDst(departure);
    if (dst < 0 || departure.to != entry.from)
        return;
    Tile *tile = Device::current().getTile(entry.from.x, entry.from.y);
    if (!tile)
        return;

    const bool typed = entry.type == Wire::WIRE_ROUTE_EDGE &&
                       entry.from_node_type == CB_NODE_DST &&
                       entry.from_node == dst;
    const bool compact = entry.type == Wire::WIRE_CROSSBAR && entry.pos != 0 &&
                         entry.local == dst;
    if (!typed && !compact)
        return;
    departure.anchor_unrouted = false;
    if (tile->cb.dst_busy.nodes.testBit(dst))
        return;
    if (typed)
        entry.owns_from = true;
    else
    {
        entry.pos = 1;
        entry.owns_dst = true;
    }

    tile->cb.dst_busy.nodes.setBit(dst);
}

namespace
{

// Remove the suffix beginning at the affected Tile visit.
// Called by detachNetRouteDestinationImpl(), truncateNetRoute(), unrouteNetBranch() and unrouteNetRouteFromNodes().
bool eraseRouteSuffix(rtl::Net &net, size_t binding_index, size_t first,
                      const std::unordered_set<const rtl::NetRouteBinding *> *excluded = nullptr,
                      size_t surviving_prefix = 0)
{
    auto &route = *routeBindingStorage(net.routes[binding_index]);
    first = firstTileFragment(route, first);
    preserveSurvivingSourcePrefix(net, binding_index, excluded, first);
    std::vector<Wire> removed(route.begin() + first, route.end());
    const bool was_closed = first > 0 && !route[first - 1].anchor_unrouted;
    std::optional<Wire> anchor;
    if (first > surviving_prefix)
        anchor = detachAnchor(route[first - 1]);

    if (removed.empty() && !anchor &&
        !(was_closed && route[first - 1].anchor_unrouted))
        return false;
    route.resize(first);
    clearRouteLeases(removed, true);
    if (anchor)
    {
        clearRouteLeases(std::vector<Wire>{*anchor}, true);
        removed.push_back(std::move(*anchor));
    }

    refreshNetRouteTiles(net, {removed});
    return true;
}
// Remove a suffix without detaching a shared anchor still owned by another binding.
// Called by detachNetRouteDestinationImpl(), truncateNetRoute(), unrouteNetBranch() and unrouteNetRouteFromNodes().

} // namespace

// Retain an exact fragment prefix and release only its suffix leases.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::tryCompleteMovingSourcePrefix(), traceMovingConnection(), trimNetRouteToTakeoff() and
// unrouteLastRouteStep(), with calls in moving_test.cpp and truncated_shared_prefix.cpp.
bool fpga::truncateNetRoute(rtl::Net &net, size_t route_binding_index,
                            size_t keep_fragments)
{
    RouteHistoryScope history(&net, __func__);
    if (route_binding_index >= net.routes.size())
        return false;
    const auto *route = routeBindingStorage(net.routes[route_binding_index]);
    if (!route || route->empty() || keep_fragments > route->size())
        return false;

    return eraseRouteSuffix(net, route_binding_index, keep_fragments);
}

// Include the incoming hop of a contested DST, not just its outgoing fragment.
// Called by canPreemptNetRouteFromNodes(), findNetRouteCutVictims(), firstCutTileFragment(),
// previewNetRouteCuts(), transitCutEnd() and unrouteNetRouteFromNodes().
// Each ordered fragment must be checked against the requested typed nodes.
static size_t routeNodeCut(std::span<const Wire> route,
                           std::span<const fpga::RouteCutNode> nodes,
                           OwnershipQueryWork *work = nullptr)
{
    auto fragment_uses_node = [&](const Wire &fragment, const RouteCutNode &cut)
    {
        if (cut.node < 0)
        {
            return false;
        }

        const bool from_tile = fragment.from == cut.tile;
        const bool to_tile = fragment.to == cut.tile;
        if (!from_tile && !to_tile)
            return false;
        if (fragment.type == Wire::WIRE_ROUTE_EDGE)
        {
            return (from_tile && fragment.from_node_type == cut.type &&
                    fragment.from_node == cut.node) ||
                   (to_tile && fragment.owns_dst &&
                    fragment.to_node_type == cut.type &&
                    fragment.to_node == cut.node);
        }

        if (fragment.type == Wire::WIRE_TILE_PIN)
        {
            return cut.type == CB_NODE_LOCAL && from_tile &&
                   fragment.local == cut.node;
        }

        if (fragment.type != Wire::WIRE_CROSSBAR)
        {
            return false;
        }

        if (cut.type == CB_NODE_SRC)
        {
            return from_tile && fragment.jump == cut.node;
        }

        if (cut.type == CB_NODE_DST)
        {
            return (from_tile && fragment.pos != 0 &&
                    fragment.local == cut.node) ||
                   (to_tile && fragment.owns_anchor && fragment.dst == cut.node);
        }

        if (cut.type == CB_NODE_LOCAL)
        {
            return from_tile && fragment.pos == 0 && fragment.local == cut.node;
        }

        return cut.type == CB_NODE_JOINT && from_tile &&
               (fragment.joint == cut.node || fragment.joint2 == cut.node);
    };

    for (size_t index = 0; index < route.size(); ++index)
    {
        const Wire &fragment = route[index];
        for (const auto &cut : nodes)
        {
            if (work)
                ++work->fragment_visits;
            if (fragment_uses_node(fragment, cut))
                return index;
        }
    }
    return route.size();
}

// Find the start of the Tile visit affected by a requested node cut.
// Called by canPreemptNetRouteFromNodes(), previewNetRouteCuts(), unrouteNetRouteFromNodes() and unrouteNetRoutesFromNodes().
static size_t firstCutTileFragment(std::span<const Wire> route,
                                   std::span<const RouteCutNode> cuts)
{
    const size_t first = routeNodeCut(route, cuts);
    if (first == route.size())
        return first;

    const auto &wire = route[first];
    if (wire.from != wire.to)
    {
        const bool departure_cut = std::any_of(cuts.begin(), cuts.end(),
            [&](const RouteCutNode &node)
            {
                return node.tile == wire.from &&
                       routeNodeCut(route.subspan(first, 1),
                                    std::span{&node, 1}) == 0;
            });
        if (!departure_cut)
            return first + 1;
    }

    return firstTileFragment(route, first);
}

namespace
{
struct CutTile
{
    Tile *tile;
    absl::InlinedVector<RouteCutNode, 4> nodes;
};

// Find cuts inside each registered Tile range and preserve first-registration order.
// Called by findNetRouteCutVictims() for cuts that span several indexed Tiles.
std::vector<NetRouteRef> indexedCutVictims(std::span<const CutTile> groups, OwnershipQueryWork *work)
{
    struct Match
    {
        NetRouteRef binding;
        size_t tile_order;
        size_t binding_order;
    };
    absl::InlinedVector<Match, 8> matches;
    for (size_t group_index = 0; group_index < groups.size(); ++group_index)
    {
        const auto &group = groups[group_index];
        const auto &registrations = group.tile->routed_bindings;
        for (size_t registration_index = 0; registration_index < registrations.size(); ++registration_index)
        {
            const auto &ref = registrations[registration_index];
            if (!ref.net)
                continue;
            if (work)
                ++work->binding_resolutions;
            const auto index = ref.net->findRouteBindingById(ref.route_id);
            if (index >= ref.net->routes.size())
                continue;
            const auto *route = routeBindingStorage(ref.net->routes[index]);
            if (!route)
                continue;
            const auto fragments = registeredTileFragments(*route, &ref);
            if (routeNodeCut(fragments, group.nodes, work) == fragments.size())
                continue;
            const NetRouteRef binding{ref.net, index};
            if (std::ranges::any_of(matches, [&](const Match &match)
                { return match.binding.net == binding.net && match.binding.binding_index == index; }))
                continue;

            // The first Tile registering a binding need not contain the cut.
            // Preserve the original ordering of victims used by replacement proofs.
            Match match{binding, group_index, registration_index};
            for (size_t earlier = 0; earlier < group_index; ++earlier)
            {
                const auto &registered = groups[earlier].tile->routed_bindings;
                const auto found = std::ranges::find_if(registered, [&](const auto &candidate)
                { return candidate.net == ref.net && candidate.route_id == ref.route_id; });
                if (found != registered.end())
                {
                    match.tile_order = earlier;
                    match.binding_order = found - registered.begin();
                    break;
                }
            }
            matches.push_back(match);
        }
    }
    std::ranges::sort(matches, {}, [](const Match &match)
    { return std::pair(match.tile_order, match.binding_order); });
    std::vector<NetRouteRef> result;
    result.reserve(matches.size());
    for (const auto &match : matches)
        result.push_back(match.binding);
    return result;
}
} // namespace

// Physical dependencies, including shared replicas and fork arrivals whose owns_dst flag is false.
// Called by RouteDesign::preemptLandingTerminal(), RouteDesign::preemptLocalConstBranch(),
// RouteDesign::preemptTakeoff(), RouteRepair::repairFromSource() and unrouteNetRoutesFromNodes(), with calls in
// basic_landing_detour.cpp, cut_preview_work.cpp, destination_direct_move.cpp, fanout_docking_owner.cpp,
// fanout_gap_replay.cpp, fanout_shared_terminal_gap.cpp, landing_preemption.cpp,
// lease_release_owner_work.cpp, moving_foreign_victim.cpp, moving_partial_routing.cpp,
// moving_preemption_cycle.cpp, moving_source_exit_preemption.cpp, moving_test.cpp, partial_preemption.cpp,
// route_region_replay.cpp, source_fallback_precedence.cpp, source_local_output.cpp and
// truncated_shared_prefix.cpp.
std::vector<fpga::NetRouteRef>
fpga::findNetRouteCutVictims(const std::vector<RouteCutNode> &cuts,
                             OwnershipQueryWork *work)
{
    if (work)
        ++work->queries;
    std::vector<NetRouteRef> result;
    if (cuts.empty())
        return result;
    const bool single_tile = std::ranges::all_of(cuts, [&](const RouteCutNode &node)
    { return node.tile == cuts.front().tile; });
    if (!single_tile)
    {
        absl::InlinedVector<CutTile, 4> groups;
        for (const auto &node : cuts)
        {
            auto *tile = Device::current().getTile(node.tile.x, node.tile.y);
            if (!tile || node.node < 0)
                continue;
            auto found = std::ranges::find(groups, tile, &CutTile::tile);
            if (found == groups.end())
                groups.push_back({tile, {node}});
            else
                found->nodes.push_back(node);
        }
        if (std::ranges::all_of(groups, [](const CutTile &group)
            { return group.tile->routed_bindings_authoritative; }))
            return indexedCutVictims(groups, work);
    }
    auto inspect = [&](rtl::Net *net, size_t index, const Tile::RoutedBinding *registration)
    {
        if (!net || index >= net->routes.size())
            return;
        if (std::any_of(
                result.begin(), result.end(), [&](const auto &old)
                { return old.net == net && old.binding_index == index; }))
            return;
        const auto *route = routeBindingStorage(net->routes[index]);
        if (!route)
            return;
        const auto fragments = single_tile ? registeredTileFragments(*route, registration)
                                           : std::span<const Wire>{*route};
        if (routeNodeCut(fragments, cuts, work) < fragments.size())
            result.push_back({net, index});
    };
    // Match one binding against the cut using the published fragment range when it applies.
    // Called for each binding touching a contested Tile in findNetRouteCutVictims().

    for (const auto &node : cuts)
    {
        auto *tile = Device::current().getTile(node.tile.x, node.tile.y);
        if (tile && node.node >= 0)
        {
            visitTileBindings(*tile, work, [&](rtl::Net &net, size_t binding, const Tile::RoutedBinding *registration)
            {
                inspect(&net, binding, registration);
                return false;
            });
            if (single_tile)
                break;
        }
    }

    return result;
}
// Collect bindings affected by typed cuts, using the registered fragment range for cuts on one Tile.
// Called by preemptTakeoff(), preemptLandingTerminal() and the preemption fixtures.
// Each requested Tile has its own registrations and a distinct set of candidate bindings.

// Select whole CB visits to remove while keeping a source prefix and any downstream island.
// Called by previewNetRouteCuts() and unrouteNetRoutesFromNodes().
//
// The two neighboring visits keep their local paths, including a retained suffix DST.
static size_t transitCutEnd(std::span<const Wire> route, size_t &first,
                            std::span<const RouteCutNode> cuts)
{
    const auto from_dst = [](const Wire &wire)
    {
        if (wire.type == Wire::WIRE_CROSSBAR && wire.pos != 0)
            return wire.local;
        if (wire.type == Wire::WIRE_ROUTE_EDGE &&
            wire.from_node_type == CB_NODE_DST)
            return wire.from_node;
        return -1;
    };

    size_t end = first;
    firstRouteMatch(first, route.size(), [&](size_t index)
    {
        if (routeNodeCut(route.subspan(index, 1), cuts) != 0)
            return false;
        size_t hit = index;
        if (route[index].from != route[index].to)
        {
            const auto &wire = route[index];
            const bool departure = std::any_of(cuts.begin(), cuts.end(),
                [&](const RouteCutNode &node)
                {
                    return node.tile == wire.from &&
                           routeNodeCut(route.subspan(index, 1),
                                        std::span{&node, 1}) == 0;
                });
            const bool arrival = std::any_of(cuts.begin(), cuts.end(),
                [&](const RouteCutNode &node)
                {
                    return node.tile == wire.to &&
                           routeNodeCut(route.subspan(index, 1),
                                        std::span{&node, 1}) == 0;
                });
            if (arrival || !departure)
                ++hit;
        }

        end = std::max(end, afterTileVisit(route, hit));
        return false;
    });

    // A cut through the last visit of a detached prefix leaves no island.
    if (first > 0 && first < end && end == route.size() && route.back().anchor_unrouted)
        return end;
    if (first == 0 || end <= first || end >= route.size() ||
        from_dst(route[first]) < 0 || from_dst(route[end]) < 0)
        return first;

    const auto &right = route[end - 1];
    const int anchor = right.type == Wire::WIRE_CROSSBAR ? right.dst :
        right.to_node_type == CB_NODE_DST ? right.to_node : -1;
    return right.to == route[end].from && anchor == from_dst(route[end])
               ? end : first;
}

// Predict the affected suffixes and surviving owners before applying the cuts.
// Called by RouteDesign::preemptLandingTerminal(), RouteDesign::preemptTakeoff() and previewNetRouteCut(),
// with calls in basic_landing_detour.cpp, cut_preview_work.cpp, fanout_gap_replay.cpp,
// landing_preemption.cpp, moving_test.cpp, partial_preemption.cpp and source_fallback_precedence.cpp.
std::vector<fpga::RouteCutNode>
fpga::previewNetRouteCuts(const std::vector<NetRouteRef> &victims,
                          const std::vector<RouteCutNode> &cuts,
                          bool preserve_downstream, OwnershipQueryWork *work)
{
    struct Suffix
    {
        NetRouteRef ref;
        const std::vector<Wire> *route;
        size_t cut, end;
    };

    std::vector<Suffix> suffixes;
    for (const auto &ref : victims)
    {
        if (!ref.net || ref.binding_index >= ref.net->routes.size())
            return {};
        const auto *route = routeBindingStorage(ref.net->routes[ref.binding_index]);
        if (!route || route->empty())
            return {};
        size_t cut = firstCutTileFragment(*route, cuts);
        const bool anchor_only = cut == route->size();
        if (anchor_only && routeNodeCut(*route, cuts) == route->size())
            return {};
        const size_t end = preserve_downstream && !anchor_only
                               ? transitCutEnd(*route, cut, cuts)
                               : route->size();
        if (!anchor_only && end == cut)
            return {};
        suffixes.push_back({ref, route, cut, end});
    }

    std::vector<RouteCutNode> released;
    const auto by_coordinate = [](const Coord &left, const Coord &right)
    { return std::tie(left.x, left.y) < std::tie(right.x, right.y); };
    std::map<Coord, std::array<NodeMask, CB_NODE_DST + 1>, decltype(by_coordinate)>
        pending_by_tile(by_coordinate);
    auto add = [&](Coord coord, CBNodeNameType type, int node)
    {
        if (node < 0 || !Device::current().getTile(coord.x, coord.y))
            return;
        auto &masks = pending_by_tile[coord];
        if (unsigned(type) < masks.size() && node < CB_MAX_NODES)
        {
            auto &pending = masks[type];
            if (pending.testBit(node))
                return;
            pending.setBit(node);
        }
        else if (std::ranges::any_of(released, [&](const auto &old)
                 { return old.tile == coord && old.type == type && old.node == node; }))
            return;
        released.push_back({coord, type, node});
    };

    for (const auto &suffix : suffixes)
    {
        const auto *route = suffix.route;
        const size_t cut = suffix.cut;
        const bool keeps_island = suffix.end < route->size();
        if (cut > 0)
        {
            auto departure = (*route)[cut - 1];
            if (const auto anchor = detachAnchor(departure))
                add(anchor->to, static_cast<CBNodeNameType>(anchor->to_node_type),
                    anchor->to_node);
        }
        for (size_t i = cut; i < suffix.end; ++i)
        {
            const Wire &fragment = (*route)[i];
            if (fragment.type == Wire::WIRE_TILE_PIN)
            {
                if (i + 1 == route->size())
                    add(fragment.from, CB_NODE_LOCAL, fragment.local);
            }

            else if (fragment.type == Wire::WIRE_ROUTE_EDGE)
            {
                if (fragment.owns_from)
                    add(fragment.from,
                        static_cast<CBNodeNameType>(fragment.from_node_type),
                        fragment.from_node);
                if (fragment.owns_dst && !(keeps_island && i + 1 == suffix.end))
                    add(fragment.to,
                        static_cast<CBNodeNameType>(fragment.to_node_type),
                        fragment.to_node);
            }

            else if (fragment.type == Wire::WIRE_CROSSBAR)
            {
                add(fragment.from, CB_NODE_SRC, fragment.jump);
                add(fragment.from, CB_NODE_JOINT, fragment.joint);
                add(fragment.from, CB_NODE_JOINT, fragment.joint2);
                if (fragment.pos == 0)
                    add(fragment.from, CB_NODE_LOCAL, fragment.local);
                else if (fragment.owns_dst)
                    add(fragment.from, CB_NODE_DST, fragment.local);
                if (fragment.owns_anchor && !(keeps_island && i + 1 == suffix.end))
                    add(fragment.to, CB_NODE_DST, fragment.dst);
            }

        }

    }

    // A surviving use clears that candidate from the Tile's release mask.
    // Only legacy bindings without exact Tile ranges need a whole-route scan.
    std::unordered_set<const rtl::NetRouteBinding *> fully_inspected;
    auto inspect = [&](rtl::Net *net, size_t index,
                       const Tile::RoutedBinding *registration, const Coord &tile_coord)
    {
        if (!net || index >= net->routes.size())
            return;
        auto &binding = net->routes[index];
        if (fully_inspected.contains(&binding))
            return;
        const auto *route = routeBindingStorage(binding);
        if (!route || route->empty())
            return;
        auto fragments = registeredTileFragments(*route, registration);
        const bool whole_route = fragments.size() == route->size();
        if (whole_route)
            fully_inspected.insert(&binding);
        auto &local = pending_by_tile.at(tile_coord);
        const auto mark = [&](Coord at, CBNodeNameType type, int node)
        {
            if (node < 0 || unsigned(type) >= local.size())
                return;
            if (at == tile_coord)
                local[type].clearBit(node);
            else if (whole_route)
                if (auto other = pending_by_tile.find(at); other != pending_by_tile.end())
                    other->second[type].clearBit(node);
        };
        // Record survival for each physical endpoint contributed by this fragment.
        // Called while scanning a registered Tile range or an unindexed route.
        const auto selected = std::find_if(
            suffixes.begin(), suffixes.end(), [&](const auto &s)
            { return s.ref.net == net && s.ref.binding_index == index; });
        size_t i = fragments.data() - route->data();
        for (const auto &w : fragments)
        {
            const size_t fragment_index = i++;
            if (selected != suffixes.end() && fragment_index >= selected->cut &&
                fragment_index < selected->end)
                continue;
            if (work)
                ++work->fragment_visits;
            const bool detached_arrival =
                selected != suffixes.end() && fragment_index + 1 == selected->cut;
            // Match routeNodeCut's physical dependencies, including shared
            // replicas, non-owning anchors and both endpoints of explicit
            // graph edges.
            if (w.type == Wire::WIRE_ROUTE_EDGE)
            {
                mark(w.from, static_cast<CBNodeNameType>(w.from_node_type),
                     w.from_node);
                if (w.owns_dst && !detached_arrival)
                    mark(w.to, static_cast<CBNodeNameType>(w.to_node_type),
                         w.to_node);
            }

            else if (w.type == Wire::WIRE_TILE_PIN)
            {
                mark(w.from, CB_NODE_LOCAL, w.local);
            }

            else if (w.type == Wire::WIRE_CROSSBAR)
            {
                mark(w.from, CB_NODE_SRC, w.jump);
                mark(w.from, w.pos == 0 ? CB_NODE_LOCAL : CB_NODE_DST, w.local);
                if (w.owns_anchor && !detached_arrival)
                    mark(w.to, CB_NODE_DST, w.dst);
                mark(w.from, CB_NODE_JOINT, w.joint);
                mark(w.from, CB_NODE_JOINT, w.joint2);
            }

        }

    };

    std::unordered_set<rtl::Net *> visited_fallback_nets;
    for (const auto &[at, masks] : pending_by_tile)
    {
        const auto *tile = Device::current().getTile(at.x, at.y);
        if (work)
            ++work->queries;
        if (tile->routed_bindings_authoritative)
        {
            for (const auto &ref : tile->routed_bindings)
                if (ref.net)
                {
                    if (work)
                        ++work->binding_resolutions;
                    inspect(ref.net, ref.net->findRouteBindingById(ref.route_id), &ref, at);
                }

        }

        else
        {
            for (const auto &ref : tile->routedNets)
                if (ref.peer && visited_fallback_nets.insert(ref.peer).second)
                    for (size_t i = 0; i < ref.peer->routes.size(); ++i)
                    {
                        if (work)
                            ++work->binding_resolutions;
                        inspect(ref.peer, i, nullptr, at);
                    }

        }

    }

    std::erase_if(released, [&](const RouteCutNode &node)
    {
        return unsigned(node.type) <= CB_NODE_DST && node.node < CB_MAX_NODES &&
               !pending_by_tile.at(node.tile)[node.type].testBit(node.node);
    });
    return released;
}

// Read-only footprint of a suffix cut: excludes retained-prefix anchors and resources still owned by another live binding.
// Used in moving_test.cpp.
std::vector<fpga::RouteCutNode>
fpga::previewNetRouteCut(rtl::Net &net, size_t binding_index,
                         const std::vector<RouteCutNode> &cuts)
{
    return previewNetRouteCuts({{&net, binding_index}}, cuts);
}

// Preemption cannot release the source endpoint or its first physical hop.
// Called by RouteDesign::preemptLandingTerminal(), RouteDesign::preemptTakeoff() and
// unrouteNetRoutesFromNodes(), with calls in basic_landing_detour.cpp, fanout_gap_replay.cpp,
// fixed_endpoint_preemption.cpp, moving_preemption_cycle.cpp, moving_source_exit_preemption.cpp,
// moving_test.cpp, route_region_replay.cpp, source_fallback_precedence.cpp and source_local_output.cpp.
// Each fragment before the cut can represent a physical JUMP in one of two formats, so route order matters.
bool fpga::canPreemptNetRouteFromNodes(rtl::Net &net,
                                       size_t route_binding_index,
                                       const std::vector<RouteCutNode> &nodes)
{
    if (!net.routeCanBePreempted() ||
        route_binding_index >= net.routes.size() || nodes.empty())
    {
        return false;
    }

    const std::vector<Wire> *route =
        routeBindingStorage(net.routes[route_binding_index]);
    if (!route || route->empty())
    {
        return false;
    }

    const size_t cut = firstCutTileFragment(*route, nodes);
    for (size_t i = 0; i < cut; ++i)
    {
        const Wire &wire = (*route)[i];
        const bool compact_jump = wire.type == Wire::WIRE_CROSSBAR && wire.jump >= 0;
        const bool typed_jump = wire.type == Wire::WIRE_ROUTE_EDGE &&
            wire.from_node_type == CB_NODE_SRC && wire.to_node_type == CB_NODE_DST;
        if ((compact_jump || typed_jump) && !sameCoord(wire.from, wire.to))
        {
            return cut < route->size() || routeNodeCut(*route, nodes) < route->size();
        }

    }

    return false;
}

// Remove the first conflicting CB visit and the rest of this wire.
// Called by unrouteNetRouteFromNode(), with calls in moving_test.cpp, routing_test.cpp and source_local_output.cpp.
bool fpga::unrouteNetRouteFromNodes(rtl::Net &net, size_t route_binding_index,
                                    const std::vector<RouteCutNode> &nodes)
{
    RouteHistoryScope history(&net, __func__);
    if (route_binding_index >= net.routes.size() || nodes.empty())
    {
        return false;
    }

    std::vector<Wire> *route = routeBindingStorage(net.routes[route_binding_index]);
    if (!route || route->empty())
    {
        return false;
    }

    const size_t cut = firstCutTileFragment(*route, nodes);
    if (cut == route->size() && routeNodeCut(*route, nodes) == route->size())
        return false;
    return eraseRouteSuffix(net, route_binding_index, cut);
}

namespace
{

// Trim a binding back to its retained source Takeoff.
// Called by unrouteNetRouteToTakeoff().
bool trimNetRouteToTakeoff(rtl::Net &net, size_t route_binding_index)
{
    RouteHistoryScope history(&net, __func__);
    if (route_binding_index >= net.routes.size())
    {
        return false;
    }

    std::vector<Wire> *route = routeBindingStorage(net.routes[route_binding_index]);
    if (!route || route->empty())
    {
        return false;
    }

    const size_t keep = firstTakeoffEnd(*route);
    if (keep == route->size())
    {
        return false;
    }

    return truncateNetRoute(net, route_binding_index, keep);
}

} // namespace

// Retain the source endpoint and first physical takeoff while releasing the rest of one incomplete route.
// Used in routing_test.cpp and truncated_shared_prefix.cpp.
bool fpga::unrouteNetRouteToTakeoff(rtl::Net &net, size_t route_binding_index)
{
    return trimNetRouteToTakeoff(net, route_binding_index);
}

// Release one unique route tail step while retaining the preceding committed prefix.
// Called by RouteDesign::routeFanoutConnection() and RouteDesign::routeNetTaskImpl(), with calls in routing_test.cpp.
bool fpga::unrouteLastRouteStep(rtl::Net &net, size_t route_binding_index)
{
    RouteHistoryScope history(&net, __func__);
    if (route_binding_index >= net.routes.size())
    {
        return false;
    }

    std::vector<Wire> *route = routeBindingStorage(net.routes[route_binding_index]);
    if (!route || route->empty())
    {
        return false;
    }

    size_t step_index = endWithoutTilePins(*route);
    if (step_index == 0 || (*route)[step_index - 1].type == Wire::WIRE_FORK ||
        (*route)[step_index - 1].shared)
    {
        return false;
    }

    --step_index;
    // The retained prefix keeps its outgoing SRC and records the free anchor.
    return step_index == 0
               ? unrouteNetRoute(net, route_binding_index)
               : truncateNetRoute(net, route_binding_index, step_index);
}

// Release the selected branch while preserving the reusable source route.
// Called by RouteDesign::routeNetTaskImpl() and unrouteBrunch(), with calls in routing_test.cpp.
bool fpga::unrouteNetBranch(rtl::Net &net, size_t route_binding_index)
{
    RouteHistoryScope history(&net, __func__);
    if (route_binding_index >= net.routes.size())
    {
        return false;
    }

    rtl::NetRouteBinding &binding = net.routes[route_binding_index];
    std::vector<Wire> *route = routeBindingStorage(binding);
    if (!route || route->empty())
    {
        return false;
    }

    const size_t branch_start =
        firstRouteMatch(0, route->size(), [&](size_t index)
        {
            return (*route)[index].type != Wire::WIRE_FORK && !(*route)[index].shared;
        });

    if (branch_start == route->size())
    {
        return false;
    }

    return eraseRouteSuffix(net, route_binding_index, branch_start);
}

// Release only the steps following the reference to the parent path.
// Called by routeNetTaskImpl() and unrouteBrunch().
// Older checkpoint routes can begin with several borrowed fragments.

bool fpga::unrouteFailedFanoutSuffix(rtl::Net &net, size_t binding_index)
{
    if (binding_index >= net.routes.size())
        return false;
    auto *route = routeBindingStorage(net.routes[binding_index]);
    if (!route || route->empty() || isRouteComplete(*route))
        return false;
    if (route->front().type == Wire::WIRE_FORK)
        return route->size() > 1 && eraseRouteSuffix(net, binding_index, 1, nullptr, 1);
    if (!route->front().shared)
        return false;

    const auto first = std::ranges::find(*route, false, &Wire::shared);
    if (first == route->end())
        return false;

    const size_t keep = first - route->begin();
    preserveSurvivingSourcePrefix(net, binding_index, nullptr, keep);
    if (keep)
        transferCompactForkArrival((*route)[keep - 1], *first);
    std::vector<Wire> removed(first, route->end());
    route->resize(keep);
    clearRouteLeases(removed, true);
    refreshNetRouteTiles(net, {removed});
    return true;
}
// Remove only the failed private suffix, keeping the incoming JUMP at the branch point.
// Called by RouteDesign::trimFailedFanout().

// Forward the legacy branch-unroute entry point to unrouteNetBranch().
// No in-tree callers.
bool fpga::unrouteBrunch(rtl::Net &net, size_t route_binding_index)
{
    return unrouteNetBranch(net, route_binding_index);
}

// Match pre-move anchor selection to the fabric retained during sink detachment.
// Called by detachNetRouteDestinationImpl() and invalidateMovedSinkRoutes(), with calls in docking_test.cpp and moving_test.cpp.
size_t fpga::retainedRoutePrefixSize(const std::vector<Wire> &route,
                                     bool source_moves, bool destination_moves)
{
    if (source_moves)
    {
        return 0;
    }

    if (!destination_moves)
    {
        return route.size();
    }

    if (!route.empty() && route.back().type == Wire::WIRE_TILE_PIN)
        return firstTileFragment(route, route.size() - 1);

    size_t keep = endWithoutTilePins(route);
    if (keep > 0 && route[keep - 1].type == Wire::WIRE_CROSSBAR)
    {
        const Wire &entry = route[keep - 1];
        if (entry.jump < 0 || sameCoord(entry.from, entry.to))
        {
            --keep;
        }

    }

    return keep;
}

// Release the terminal while preserving proven private and live shared fabric.
// Called by detachNetRouteDestination(), invalidateMovedSinkRoute() and invalidateMovedSinkRoutes().
static bool detachNetRouteDestinationImpl(
    rtl::Net &net, size_t route_binding_index,
    const std::unordered_set<const rtl::NetRouteBinding *> *excluded,
    bool retain_private_prefix, size_t proven_prefix = 0)
{
    RouteHistoryScope history(&net, __func__);
    if (route_binding_index >= net.routes.size())
    {
        return false;
    }

    rtl::NetRouteBinding &binding = net.routes[route_binding_index];
    std::vector<Wire> *route = routeBindingStorage(binding);
    if (!route || route->empty())
    {
        return false;
    }

    if (route->front().type == Wire::WIRE_FORK && !proven_prefix && excluded)
    {
        if (route->size() == 1)
            return true;
        return eraseRouteSuffix(net, route_binding_index, 1, excluded, 1);
    }
    // A partial visit to the same Crossbar is not an inter-Tile anchor.
    const size_t shared = firstTileFragment(*route, liveSharedPrefixLength(net, route_binding_index, excluded));
    size_t keep = std::max(proven_prefix, shared);

    if (retain_private_prefix && !proven_prefix && (!excluded || !shared))
    {
        // Without an explicit proof, only a completed route supplies a reusable
        // private prefix. Unproven incomplete tails must still be released.
        keep = std::max(keep, retainedRoutePrefixSize(*route, false, true));
    }

    if (keep == route->size() && keep > 1 &&
        (*route)[keep - 1].type == Wire::WIRE_TILE_PIN)
    {
        --keep;
    }

    return eraseRouteSuffix(net, route_binding_index, keep, excluded, shared);
}
// Keep a live fork leased when the route losing its terminal used to own that fork.
// Called by detachNetRouteDestination() and invalidateMovedSinkRoutes().

// Retain the routed fabric prefix and release only the old sink terminal path.
// Used in routing_test.cpp.
bool fpga::detachNetRouteDestination(rtl::Net &net, size_t route_binding_index)
{
    if (route_binding_index >= net.routes.size())
    {
        return false;
    }

    std::vector<Wire> *route = routeBindingStorage(net.routes[route_binding_index]);
    return detachNetRouteDestinationImpl(net, route_binding_index, nullptr,
                                         route && isRouteComplete(*route));
}

bool fpga::invalidateMovedSinkRoute(rtl::Net &net, size_t route_binding_index)
{
    if (route_binding_index >= net.routes.size())
        return false;
    invalidateMovedSinkRoutes({{&net, route_binding_index}});
    return true;
}
// Remove only the moved sink's branch or its unshared trunk, leaving all siblings connected.
// Called by Moving and the single-sink ownership regressions.

// Invalidate affected sink routes after an endpoint moves, respecting the supplied exclusions.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// with calls in moving_incident_retry.cpp and moving_test.cpp.
bool fpga::invalidateMovedSinkRoutes(
    const std::vector<NetRouteRef> &routes,
    const std::vector<ProvenRoutePrefix> &proven_prefixes)
{
    std::unordered_set<const rtl::NetRouteBinding *> excluded;
    for (const auto &ref : routes)
        if (ref.net && ref.binding_index < ref.net->routes.size())
            excluded.insert(&ref.net->routes[ref.binding_index]);

    // Validate every proof before changing ownership or releasing any leases.
    std::unordered_map<const rtl::NetRouteBinding *, size_t> proven;
    for (const ProvenRoutePrefix &prefix : proven_prefixes)
    {
        const NetRouteRef &ref = prefix.route;
        if (!ref.net || ref.binding_index >= ref.net->routes.size())
        {
            return false;
        }

        auto *binding = &ref.net->routes[ref.binding_index];
        const auto *route = routeBindingStorage(*binding);
        if (!excluded.contains(binding) || !route || prefix.fragments == 0 ||
            prefix.fragments > retainedRoutePrefixSize(*route, false, true) ||
            (*route)[prefix.fragments - 1].type != Wire::WIRE_CROSSBAR)
        {
            return false;
        }

        proven[binding] = std::max(proven[binding], prefix.fragments);
    }

    // Transfer ownership only to bindings that survive the complete atomic
    // relocation set.
    for (const NetRouteRef &ref : routes)
    {
        if (!ref.net || ref.binding_index >= ref.net->routes.size())
        {
            continue;
        }

        std::vector<Wire> *route =
            routeBindingStorage(ref.net->routes[ref.binding_index]);
        if (route && !route->empty())
        {
            auto &binding = ref.net->routes[ref.binding_index];
            const auto child = lastSurvivingFork(*ref.net, binding, &excluded);
            if (child.end && !proven.contains(&binding))
            {
                const auto fork = forkAfter((*route)[child.end - 1]);
                promoteFork(*route, 0, child);
                std::vector<Wire> old = std::move(*route);
                route->push_back(fork);
                refreshNetRouteTiles(*ref.net, {old});
                clearRouteLeases(old, true);
            }
            else
                preserveSurvivingSourcePrefix(*ref.net, ref.binding_index, &excluded);
        }

    }

    bool changed = false;
    for (const NetRouteRef &ref : routes)
    {
        if (!ref.net || ref.binding_index >= ref.net->routes.size())
        {
            continue;
        }

        const rtl::NetRouteBinding *binding =
            &ref.net->routes[ref.binding_index];
        // A complete, independent trunk supplies its own anchor when no sibling survives.
        auto prefix = proven.find(binding);
        const auto *route = routeBindingStorage(ref.net->routes[ref.binding_index]);
        changed = detachNetRouteDestinationImpl(
                      *ref.net, ref.binding_index, &excluded,
                      route && isRouteComplete(*route),
                      prefix == proven.end() ? 0 : prefix->second) ||
                  changed;
    }

    return changed;
}
// Promote surviving owners before detaching the private input paths of the entire moving cluster.
// Called by sinkMoving(), driverMoving() and invalidateMovedSinkRoute().

// Discard the branch while preserving fragments still owned by its siblings.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl() and rotateFanoutBranch(), with calls in
// 6.1_close_nearby_gap.cpp, 6.2_finish_source_restart_preemption.cpp, arena_test.cpp, moving_test.cpp and
// routing_test.cpp.
bool fpga::discardNetBranch(rtl::Net &net, size_t route_binding_index)
{
    RouteHistoryScope history(&net, __func__);
    // A branch's private suffix may now be another branch's shared prefix.
    // Preserve those owners before clearing this binding, release only unused
    // leases, and remove registrations on its entire old path (shared part
    // too).
    return unrouteNetRoute(net, route_binding_index);
}

// Clear an atomic route tree, including shared fanout fragments owned by the tree.
// Used in landing_preemption.cpp and routing_test.cpp.
// The selected bindings have separate wire storage and potentially overlapping lease owners.
bool fpga::unrouteNetRouteTree(rtl::Net &net,
                               const std::vector<size_t> &route_binding_indices)
{
    RouteHistoryScope history(&net, __func__);
    bool changed = false;
    std::vector<std::vector<Wire>> removed_routes;
    // Release newer children first so an older trunk usually transfers only once.
    for (size_t route_binding_index : std::views::reverse(route_binding_indices))
    {
        if (route_binding_index >= net.routes.size())
        {
            continue;
        }

        std::vector<Wire> *route =
            routeBindingStorage(net.routes[route_binding_index]);
        if (!route || route->empty())
        {
            continue;
        }

        // Transfer every retained shared prefix before removing its current
        // owner.
        transferSurvivingPrefix(net, route_binding_index, nullptr, 0,
                                std::numeric_limits<size_t>::max(), &net);
        removed_routes.emplace_back(std::move(*route));
        route->clear();
        changed = true;
    }

    if (!changed)
    {
        return false;
    }

    std::vector<const std::vector<Wire> *> removed_refs;
    removed_refs.reserve(removed_routes.size());
    for (const std::vector<Wire> &removed : removed_routes)
    {
        removed_refs.push_back(&removed);
    }

    // Publish all promoted steps before testing which leases have no remaining owner.
    refreshNetRouteTiles(net, removed_routes);
    clearRouteLeases(removed_refs, true);
    return true;
}
// Remove selected branches in one registration update while keeping surviving forks connected.
// Called by RouteClocks::releaseDirtyRoutes() and the routing regressions.
// Bindings store ordered paths and have distinct lease owners.

// Release every binding in one complete physical source tree atomically.
// Called by RouteDesign::routeDesign() and RouteDesign::unrouteSourceTree(), with calls in fanout_gap_replay.cpp and landing_preemption.cpp.
bool fpga::unrouteSourceRouteTree(const std::vector<NetRouteRef> &routes)
{
    std::unordered_map<rtl::Net *, std::vector<std::vector<Wire>>>
        removed_routes_by_net;
    std::unordered_set<const rtl::NetRouteBinding *> removed_bindings;
    for (const NetRouteRef &ref : routes)
    {
        if (!ref.net || ref.binding_index >= ref.net->routes.size())
        {
            continue;
        }

        rtl::NetRouteBinding &binding = ref.net->routes[ref.binding_index];
        if (!removed_bindings.insert(&binding).second)
        {
            continue;
        }

        std::vector<Wire> *route = routeBindingStorage(binding);
        if (!route || route->empty())
        {
            continue;
        }

        std::vector<Wire> &removed =
            removed_routes_by_net[ref.net].emplace_back(*route);
        // The caller supplies the entire source tree, so no shared replica
        // survives.
        for (Wire &fragment : removed)
        {
            fragment.shared = false;
        }

        // Prefix retries can replace this route many times. Return its old
        // backing storage now instead of retaining every historical peak
        // allocation.
        std::vector<Wire>().swap(*route);
    }

    if (removed_routes_by_net.empty())
    {
        return false;
    }

    std::vector<const std::vector<Wire> *> removed_refs;
    removed_refs.reserve(routes.size());
    for (const auto &[net, removed_routes] : removed_routes_by_net)
    {
        (void)net;
        for (const std::vector<Wire> &route : removed_routes)
        {
            removed_refs.push_back(&route);
        }

    }

    // Atomic source ownership makes per-fragment live-owner scans unnecessary.
    clearRouteLeases(removed_refs, false);
    // Rebuild each logical net only from tiles touched by that net's removed
    // bindings; comparing every net with the complete batch is quadratic.
    for (auto &[net, removed_routes] : removed_routes_by_net)
    {
        refreshNetRouteTiles(*net, removed_routes);
    }

    return true;
}

// Remove the net's routes and release their physical leases.
// Used in fanout_gap_replay.cpp, landing_preemption.cpp, incremental_landing_packing.cpp,
// moving_input_crossbar_replay.cpp, moving_test.cpp, partial_preemption.cpp, routing_test.cpp and
// source_boundary_restarts.cpp.
// Each binding must be detached before removing leases from the collected routes.
bool fpga::unrouteNet(rtl::Net &net)
{
    bool changed = false;
    std::vector<std::vector<Wire>> removed_routes;
    for (size_t binding_index = 0; binding_index < net.routes.size();
         ++binding_index)
    {
        rtl::NetRouteBinding &binding = net.routes[binding_index];
        std::vector<Wire> *route = routeBindingStorage(binding);
        if (!route || route->empty())
        {
            continue;
        }

        // A cross-net fanout can survive whole-net removal and inherit
        // ownership.
        preserveSurvivingSourcePrefix(net, binding_index);
        removed_routes.push_back(*route);
        route->clear();
        changed = true;
    }

    if (changed)
    {
        std::vector<const std::vector<Wire> *> removed_refs;
        removed_refs.reserve(removed_routes.size());
        for (const std::vector<Wire> &removed : removed_routes)
        {
            removed_refs.push_back(&removed);
        }

        clearRouteLeases(removed_refs, true);
        refreshNetRouteTiles(net, removed_routes);
    }

    return changed;
}

// Release every binding for one exact driver-to-sink connection while preserving unrelated connections represented by the same rtl::Net object.
// Called by Tile.cpp:markVoidNetsBetween(), with calls in repair_prefixes.cpp and routing_test.cpp.
// The matching endpoint connection can occur in any of the net's binding records.
size_t fpga::unrouteNetConnection(rtl::Net &net, rtl::Inst *from, rtl::Inst *to,
                                  const std::string &from_port,
                                  const std::string &to_port)
{
    size_t cleared = 0;
    for (size_t binding_index = 0; binding_index < net.routes.size();
         ++binding_index)
    {
        const rtl::NetRouteBinding &binding = net.routes[binding_index];
        if (binding.from != from || binding.to != to ||
            binding.from_port != from_port || binding.to_port != to_port)
        {
            continue;
        }

        if (unrouteNetRoute(net, binding_index))
        {
            ++cleared;
        }

    }

    return cleared;
}

namespace pnr
{

// Check the requested prefix and tail and try a legal replacement Landing.
// Called by RouteRepair::repairFromSource().
LandingReplacementResult
tryLandingReplacement(const LandingReplacement &request)
{
    LandingReplacementResult result;
    if (request.prefix.empty() || request.tail.empty() || !request.allowed ||
        !request.preview)
        return result;

    result.path.assign(request.prefix.begin(), request.prefix.end());
    result.hops = request.prefix_hops;
    auto resource = [](const RoutingNode &node)
    {
        const auto [x, y, kind, id] = node;
        return fpga::RouteCutNode{
            {x, y}, static_cast<fpga::CBNodeNameType>(kind), id};
    };

    auto &device = fpga::Device::current();
    const auto anchor = resource(result.path.back()).tile;
    auto *anchor_tile = device.getTile(anchor.x, anchor.y);
    const RouteTileVisit start{
        anchor_tile && RouteTileVisit::visits(*anchor_tile) == 0 ? anchor_tile : nullptr};
    const auto append = [&](const auto &self, size_t index) -> bool
    {
        if (index == request.tail.size())
            return true;
        const auto &next = request.tail[index];
        const auto next_resource = resource(next);
        const auto previous = resource(result.path.back());
        const RouteTileVisit entrance{previous.tile == next_resource.tile
            ? nullptr : device.getTile(next_resource.tile.x, next_resource.tile.y)};
        if (!entrance.accepted || std::ranges::find(result.path, next) != result.path.end())
            return false;

        result.hops += previous.tile != next_resource.tile;
        if (result.hops > request.max_hops)
            return false;
        if (!request.allowed(result.path.back(), next, {}))
        {
            if (next_resource.tile != resource(request.tail.back()).tile ||
                (next_resource.type != fpga::CB_NODE_DST &&
                 next_resource.type != fpga::CB_NODE_JOINT))
                return false;
            result.cuts.push_back(next_resource);
            if (!request.allowed(result.path.back(), next, result.cuts))
                return false;
        }

        result.path.push_back(next);
        return self(self, index + 1);
    };
    if (!append(append, 0))
        return result;

    if (result.cuts.empty())
        return result;
    if (!request.preview(result.cuts, result.released))
        return result;
    if (firstRouteMatch(1, result.path.size(), [&](size_t index)
        {
            return !request.allowed(result.path[index - 1], result.path[index],
                                    result.released);
        }) != result.path.size())
        return result;
    result.success = true;
    return result;
}

} // namespace pnr

namespace pnr
{

// Validate and lease physical resources without applying directional search marks.
// Called by commitPreparedRoute().
bool leasePreparedJump(CBState &cb, int dst, int src, int joint, int joint2,
                       bool source, bool fork)
{
    if (src < 0 || src >= CB_MAX_NODES ||
        (!source && (dst < 0 || dst >= CB_MAX_NODES ||
                     cb.dst_busy.nodes.testBit(dst) != fork)) ||
        cb.src_busy.nodes.testBit(src) || cb.joint_busy.nodes.testBit(joint) ||
        cb.joint_busy.nodes.testBit(joint2))
    {
        return false;
    }

    cb.src_busy.nodes.setBit(src);
    if (!source && !fork)
        cb.dst_busy.nodes.setBit(dst);
    if (joint >= 0)
        cb.joint_busy.nodes.setBit(joint);
    if (joint2 >= 0)
        cb.joint_busy.nodes.setBit(joint2);
    return true;
}

// Lease every selected route fragment and release the additions if a lease fails.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::tryCompleteMovingSourcePrefix(), commitPreparedRouteWithPreemption(), traceFixedConnection() and
// traceMovingConnection(), with calls in Mesh.cpp, arena_test.cpp, backwards_resolve.cpp,
// destination_direct_move.cpp, destination_input_order.cpp, destination_input_preemption.cpp,
// destination_output_island.cpp, destination_triangle.cpp, fanout_diagnostic_work.cpp,
// fanout_docking_owner.cpp, fanout_shared_terminal_gap.cpp, moving_completed_retirement.cpp,
// moving_foreign_victim.cpp, moving_input_peer_scope.cpp, moving_numeric_input_anchor.cpp,
// moving_preemption_cycle.cpp, moving_source_exit_preemption.cpp, moving_terminal_ownership.cpp,
// moving_test.cpp, partial_preemption.cpp, recursive_moving.cpp, source_boundary_restarts.cpp,
// source_candidate_inputs.cpp, source_exhausted_retry.cpp, source_input_branch_preemption.cpp,
// source_input_frontier.cpp, source_input_preemption.cpp, source_local_input.cpp, source_local_output.cpp,
// source_shared_terminal.cpp and truncated_shared_prefix.cpp.
bool commitPreparedRoute(std::vector<Wire> &route, size_t *failed_fragment)
{
    struct Snapshot
    {
        Tile *tile = nullptr;
        CBState cb;
        TilePinState pin;
    };

    std::vector<Snapshot> snapshots;
    auto snapshot = [&](Tile *tile)
    {
        if (!tile ||
            std::any_of(snapshots.begin(), snapshots.end(),
                        [&](const Snapshot &old) { return old.tile == tile; }))
        {
            return;
        }

        snapshots.push_back({tile, tile->cb, tile->pin_state});
    };

    auto rollback = [&]()
    {
        for (Snapshot &old : snapshots)
        {
            old.tile->cb.restoreLeases(old.cb);
            old.tile->pin_state = old.pin;
        }

    };

    for (size_t index = 0; index < route.size(); ++index)
    {
        if (failed_fragment)
        {
            *failed_fragment = index;
        }

        Wire &fragment = route[index];
        Tile *tile =
            fpga::Device::current().getTile(fragment.from.x, fragment.from.y);
        if (!tile)
        {
            rollback();
            return false;
        }

        snapshot(tile);
        if (fragment.type == Wire::WIRE_TILE_PIN)
        {
            // A zero-hop connection still has two resource endpoints. Its input
            // owns the LOCAL and pin even though no crossbar terminal leases
            // them.
            const bool same_local =
                fragment.endpoint().pin_dir == fpga::TILE_PIN_INPUT && index == 1 &&
                route.front().type == Wire::WIRE_TILE_PIN &&
                route.front().endpoint().pin_dir == fpga::TILE_PIN_OUTPUT &&
                sameCoord(route.front().from, fragment.from) &&
                route.front().local == fragment.local;
            if (same_local)
            {
                if (tile->cb.local_busy.nodes.testBit(fragment.local) ||
                    !tile->leasePinNode(fragment.local))
                {
                    rollback();
                    return false;
                }

                tile->cb.local_busy.nodes.setBit(fragment.local);
            }

            // A typed LOCAL arc already owns the local node, but not its
            // endpoint pin lease. Ordinary CROSSBAR terminals acquire that
            // lease below.
            if (fragment.endpoint().pin_dir == fpga::TILE_PIN_INPUT && index > 0 &&
                route[index - 1].type == Wire::WIRE_ROUTE_EDGE &&
                route[index - 1].to_node_type == fpga::CB_NODE_LOCAL &&
                route[index - 1].to_node == fragment.local &&
                sameCoord(route[index - 1].to, fragment.from) &&
                !tile->leasePinNode(fragment.local))
            {
                rollback();
                return false;
            }

            continue;
        }

        if (fragment.type == Wire::WIRE_ROUTE_EDGE)
        {
            // Typed internal arcs own their destination; their source is either
            // the retained anchor or the previous fragment's already committed
            // anchor.
            Tile *to =
                fpga::Device::current().getTile(fragment.to.x, fragment.to.y);
            auto mask = [](Tile *at, int type) -> NodeMask *
            {
                if (!at)
                    return nullptr;
                switch (type)
                {
                case fpga::CB_NODE_LOCAL:
                    return &at->cb.local_busy.nodes;
                case fpga::CB_NODE_JOINT:
                    return &at->cb.joint_busy.nodes;
                case fpga::CB_NODE_SRC:
                    return &at->cb.src_busy.nodes;
                case fpga::CB_NODE_DST:
                    return &at->cb.dst_busy.nodes;
                default:
                    return nullptr;
                }

            };

            NodeMask *source = mask(tile, fragment.from_node_type);
            NodeMask *target = mask(to, fragment.to_node_type);
            if (!source || !target || fragment.from_node < 0 ||
                fragment.to_node < 0 || fragment.from_node >= CB_MAX_NODES ||
                fragment.to_node >= CB_MAX_NODES ||
                (!source->testBit(fragment.from_node) && !fragment.owns_from &&
                 !(index == 1 &&
                   fragment.from_node_type == fpga::CB_NODE_LOCAL &&
                   route.front().type == Wire::WIRE_TILE_PIN &&
                   route.front().endpoint().pin_dir == fpga::TILE_PIN_OUTPUT &&
                   sameCoord(route.front().from, fragment.from) &&
                   route.front().local == fragment.from_node)) ||
                (fragment.owns_from && source->testBit(fragment.from_node)) ||
                (fragment.owns_dst && target->testBit(fragment.to_node)) ||
                !numericRouteEdgeExists(fragment))
            {
                rollback();
                return false;
            }

            if (fragment.owns_from)
                source->setBit(fragment.from_node);
            if (fragment.owns_dst)
            {
                snapshot(to);
                target->setBit(fragment.to_node);
            }

            continue;
        }

        const bool numeric_arrival =
            index > 0 && route[index - 1].type == Wire::WIRE_ROUTE_EDGE &&
            route[index - 1].owns_dst &&
            route[index - 1].to_node_type == fpga::CB_NODE_DST &&
            route[index - 1].to_node == fragment.local &&
            sameCoord(route[index - 1].to, fragment.from);
        if (fragment.jump >= 0)
        {
            // Search has already selected this route, possibly through bounded
            // docking. Commit checks physical leases, not the persistent search
            // heuristic.
            const bool source = fragment.pos == 0;
            const bool fork = !source && (fragment.pos == 2 || numeric_arrival);
            if (!leasePreparedJump(tile->cb, fragment.local, fragment.jump,
                                   fragment.joint, fragment.joint2, source,
                                   fork))
            {
                rollback();
                return false;
            }

            // Typed edges own their destination. A compact jump followed by
            // a typed edge must supply that edge's incoming DST lease.
            if (index + 1 < route.size() &&
                route[index + 1].type == Wire::WIRE_ROUTE_EDGE &&
                route[index + 1].from_node_type == fpga::CB_NODE_DST &&
                route[index + 1].from_node == fragment.dst &&
                sameCoord(route[index + 1].from, fragment.to))
            {
                Tile *anchor = fpga::Device::current().getTile(fragment.to.x,
                                                                fragment.to.y);
                if (!anchor || fragment.dst < 0 ||
                    anchor->cb.dst_busy.nodes.testBit(fragment.dst))
                {
                    rollback();
                    return false;
                }

                snapshot(anchor);
                anchor->cb.dst_busy.nodes.setBit(fragment.dst);
                fragment.owns_anchor = true;
            }

            continue;
        }

        if (index + 1 >= route.size() ||
            route[index + 1].type != Wire::WIRE_TILE_PIN)
        {
            rollback();
            return false;
        }

        int pin = route[index + 1].local;
        if (!leaseLocalInput(
                tile->cb, fragment.local, pin, {fragment.joint, fragment.joint2},
                (fragment.pos == 2 && !fragment.owns_dst) || numeric_arrival) ||
            !tile->leasePinNode(pin))
        {
            rollback();
            return false;
        }

    }

    return true;
}

// Prove every lease with only the specified cut nodes made available.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// installRetainedFork(), traceFixedConnection() and traceMovingConnection(), with calls in
// fanout_gap_replay.cpp and moving_test.cpp.
bool commitPreparedRouteWithPreemption(
    std::vector<Wire> &route, const std::vector<fpga::RouteCutNode> &cuts,
    const std::function<bool()> &preempt, size_t *failed_fragment)
{
    struct State
    {
        Tile *tile;
        CBState original, available;
        TilePinState pins;
        NodeMask added_pins;
    };

    std::vector<State> states;
    auto remember = [&](Tile *tile)
    {
        if (!tile)
            return false;
        if (std::none_of(states.begin(), states.end(), [&](const State &state)
                         { return state.tile == tile; }))
            states.push_back({tile, tile->cb, {}, tile->pin_state, {}});
        return true;
    };

    for (const Wire &fragment : route)
        if (!remember(fpga::Device::current().getTile(fragment.from.x,
                                                      fragment.from.y)))
            return false;
    for (const auto &cut : cuts)
        if (cut.node < 0 ||
            !remember(fpga::Device::current().getTile(cut.tile.x, cut.tile.y)))
            return false;
    auto restore = [&]()
    {
        for (const State &state : states)
        {
            state.tile->cb.restoreLeases(state.original);
            state.tile->pin_state = state.pins;
        }

    };

    for (const auto &cut : cuts)
    {
        Tile *tile = fpga::Device::current().getTile(cut.tile.x, cut.tile.y);
        switch (cut.type)
        {
        case fpga::CB_NODE_SRC:
            tile->cb.src_busy.nodes.clearBit(cut.node);
            break;
        case fpga::CB_NODE_DST:
            tile->cb.dst_busy.nodes.clearBit(cut.node);
            break;
        case fpga::CB_NODE_JOINT:
            tile->cb.joint_busy.nodes.clearBit(cut.node);
            break;
        case fpga::CB_NODE_LOCAL:
            tile->cb.local_busy.nodes.clearBit(cut.node);
            tile->pin_state.leased_nodes.clearBit(cut.node);
            break;
        default:
            restore();
            return false;
        }

    }

    for (State &state : states)
    {
        state.available = state.tile->cb;
        state.added_pins = state.tile->pin_state.leased_nodes;
    }

    if (!commitPreparedRoute(route, failed_fragment))
    {
        restore();
        return false;
    }

    // Save only newly acquired leases. Copying entire post-probe CB states
    // after cutting would resurrect the victim's released tail on shared Tiles.
    for (State &state : states)
    {
        const CBState &after = state.tile->cb;
        state.available.src_busy.nodes = after.src_busy.nodes & ~state.available.src_busy.nodes;
        state.available.dst_busy.nodes = after.dst_busy.nodes & ~state.available.dst_busy.nodes;
        state.available.joint_busy.nodes =
            after.joint_busy.nodes & ~state.available.joint_busy.nodes;
        state.available.local_busy.nodes =
            after.local_busy.nodes & ~state.available.local_busy.nodes;
        state.added_pins =
            state.tile->pin_state.leased_nodes & ~state.added_pins;
    }

    restore();
    if (!preempt)
        return true;
    if (!preempt())
        return false;
    // No search, lease checks or other fallible work remains after the cut.
    for (const State &state : states)
    {
        state.tile->cb.src_busy.nodes |= state.available.src_busy.nodes;
        state.tile->cb.dst_busy.nodes |= state.available.dst_busy.nodes;
        state.tile->cb.joint_busy.nodes |= state.available.joint_busy.nodes;
        state.tile->cb.local_busy.nodes |= state.available.local_busy.nodes;
        state.tile->pin_state.leased_nodes |= state.added_pins;
    }

    return true;
}

} // namespace pnr

namespace pnr
{

// Inspect the leases and foreign transit owners of a mandatory local path.
// Called by RouteDesign::ActiveRouteRequest::constRepair(), RouteDesign::routeDistributedLocalTask(),
// distributedLocalNodeAvailable() and proveConstCanUseOtherWay().
NodeMask &leasedLocalRouteNodes(Tile &tile, fpga::CBNodeNameType type)
{
    switch (type)
    {
    case fpga::CB_NODE_LOCAL:
        return tile.cb.local_busy.nodes;
    case fpga::CB_NODE_JOINT:
        return tile.cb.joint_busy.nodes;
    case fpga::CB_NODE_SRC:
        return tile.cb.src_busy.nodes;
    case fpga::CB_NODE_DST:
        return tile.cb.dst_busy.nodes;
    case fpga::CB_NODE_JUMP:
        break;
    }

    PNR_ASSERT(false, "unsupported local route node type {}",
               static_cast<int>(type));
    return tile.cb.local_busy.nodes;
}

// Check whether the specified net exclusively owns this local routing node.
// Called by RouteDesign::routeDistributedLocalTask() and distributedLocalNodeAvailable().
bool localRouteNodeOwnedByNet(Tile &tile, const LocalEndpointNode &node,
                              const rtl::Net &net)
{
    std::vector<fpga::NetRouteRef> owners =
        fpga::findNetOwnersByNode(tile, node.type, node.value, false);
    return !owners.empty() && std::all_of(owners.begin(), owners.end(),
                                          [&](const fpga::NetRouteRef &owner)
                                          { return owner.net == &net; });
}

// Check a distributed local path uses a free or same-net node.
// Called by findDistributedLocalPath().
bool distributedLocalNodeAvailable(Tile &tile, const LocalEndpointNode &node,
                                   const rtl::Net &net)
{
    return !leasedLocalRouteNodes(tile, node.type).testBit(node.value) ||
           localRouteNodeOwnedByNet(tile, node, net);
}

} // namespace pnr

#ifdef SCALEPNR_ROUTE_DESIGN_PREEMPTION
#include "RouteDesign.h"
#include "RouteFanouts.h"

namespace pnr
{

// Associate cuts and Tile visit ownership with the routing request.
// Called by RouteDesign::moveInputSources(), RouteDesign::moveSinkAndReconnect(),
// RouteDesign::sinkMoving(), RouteDesign::moveUnfinishedDestination(),
// RouteDesign::moveUnfinishedTrunk(), RouteDesign::repairCutRoute(), RouteDesign::repairTaskGaps(),
// RouteDesign::routeFanoutTask(), RouteDesign::routeNetTask(), RouteDesign::routeTaskBatch() and
// RouteDesign::routeTaskOrFail(), with calls in 5.1_repair_after_cut.cpp, fanout_gap_replay.cpp and
// partial_preemption.cpp.
RouteDesign::ActiveRouteRequest::ActiveRouteRequest(
    RouteDesign &router, const RouteTask &request, bool hard_failure)
    : router(router), request(request), previous(router.active_route_request),
      connection_started(previous ? scalepnr::ElapsedClock::time_point{} : scalepnr::ElapsedClock::now()),
      connection_cpu_started(previous ? -1 : scalepnr::processCpuMicroseconds()),
      connection_deadline(failConnectionTimeout, this),
      route_visit_attempt(request.net),
      hard_failure(hard_failure)
{
    if (previous &&
        (&previous->request == &request ||
         (request.net && request.net == previous->request.net &&
          request.to == previous->request.to &&
          request.to_port == previous->request.to_port &&
          request.net_name == previous->request.net_name)))
        return;

    router.active_route_request = this;
}
// Track cuts and measure the outer routing request from the start of its deadline.
// Called by the connection dispatch, relocation and preemption entry points.

// Close the watchdog attempt after the requester and its cut repairs have finished.
// Called on scope exit in RouteDesign::moveInputSources(), RouteDesign::moveSinkAndReconnect(),
// RouteDesign::sinkMoving(), RouteDesign::moveUnfinishedDestination(),
// RouteDesign::moveUnfinishedTrunk(), RouteDesign::repairCutRoute(), RouteDesign::repairTaskGaps(),
// RouteDesign::routeFanoutTask(), RouteDesign::routeNetTask(), RouteDesign::routeTaskBatch(),
// RouteDesign::routeTaskOrFail() and previewNetRouteCuts(), with calls in 5.1_repair_after_cut.cpp,
// fanout_gap_replay.cpp and partial_preemption.cpp.
//
// Used when ActiveRouteRequest leaves scope in routing, Moving, and repair.
RouteDesign::ActiveRouteRequest::~ActiveRouteRequest()
{
    if (watchdog_attempt.has_value())
        router.finishWatchdogAttempt(request, *watchdog_attempt);
    if (router.active_route_request == this)
        router.active_route_request = previous;
}

// Record the outer attempt and resume sampling if every diagnostic route completed.
// Called by RouteDesign::ActiveRouteRequest::~ActiveRouteRequest() and TaskCongestionDiagnostic::~TaskCongestionDiagnostic().
void RouteDesign::finishWatchdogAttempt(const RouteTask &task, bool counted)
{
    const bool completed = counted && !route_stage_failed && routeTaskIsComplete(task);
    if (watchdog_diagnostics.endAttempt(counted, completed))
    {
        PNR_LOG1("ROUT",
                 "routeDesign watchdog cycle finished: stage={}, net='{}', "
                 "watchdog_detected=1 completed={} watchdog_attempts={}",
                 route_progress_stage_name, task.net_name, completed,
                 watchdog_diagnostics.watchdog_attempts);
        if (watchdog_diagnostics.exhausted() &&
            watchdog_diagnostics.all_diagnostic_attempts_completed)
        {
            watchdog_diagnostics = {};
            route_progress_watchdog.resumeAfterRecovery(
                route_progress_remaining_tasks, scalepnr::ElapsedClock::now());
            PNR_LOG1("ROUT", "routeDesign watchdog cleared: stage={}, remaining_tasks={}",
                     route_progress_stage_name, route_progress_remaining_tasks);
        }
    }

}

// Check whether the live request may preempt a route in this stage.
// Called by RouteDesign::sinkMoving(), RouteDesign::preemptLandingTerminal(),
// RouteDesign::preemptTakeoff(), RouteDesign::rememberCutRoute(), RouteDesign::unrouteSourceTree() and
// traceMovingConnection().
bool RouteDesign::canCutRoutes() const
{
    return active_route_request && !route_stage_failed;
}

// Check whether the active requester has displaced a route that needs repair.
// Called by RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving() and RouteDesign::prepareFanoutBatchTask().
bool RouteDesign::hasCutRoutes() const
{
    return active_route_request &&
           !active_route_request->cuts.empty();
}

// Check whether this route task refers to a cut owned by the active repair request.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::prepareRouteTaskEndpoints(), RouteDesign::routeTaskOrFail() and
// RouteDesign::unrouteSourceTree().
// Cut records carry individual net and binding identities.
bool RouteDesign::routeWasCut(const RouteTask &task) const
{
    if (!active_route_request || !task.net)
        return false;

    for (const auto &cut : active_route_request->cuts)
    {
        if (cut.net != task.net)
            continue;
        const size_t index = cut.net->findRouteBindingById(cut.route_id);
        if (index >= cut.net->routes.size())
            continue;
        const auto &binding = cut.net->routes[index];
        if (binding.to == task.to && binding.to_port == task.to_port &&
            binding.route_name == task.net_name)
            return true;
    }

    return false;
}

// Record a cut binding under the active routing request for subsequent repair.
// Called by RouteDesign::sinkMoving(), RouteDesign::preemptLandingTerminal(),
// RouteDesign::preemptTakeoff() and RouteDesign::unrouteSourceTree().
void RouteDesign::rememberCutRoute(rtl::Net &net, size_t index)
{
    PNR_ASSERT(canCutRoutes(), "routing cut outside its requesting connection");
    auto &cuts = active_route_request->cuts;
    const auto id = net.routeId(index);
    if (std::none_of(cuts.begin(), cuts.end(),
                     [&](const auto &cut)
                     { return cut.net == &net && cut.route_id == id; }))
        cuts.push_back({&net, id});
}

// Install the already-proven local branches after the signal owns its route.
// Called by RouteDesign::ActiveRouteRequest::finish() and RouteDesign::driverMoving().
// Each typed edge and its individual lease must be published to its original binding.

bool RouteDesign::ActiveRouteRequest::finish(bool completed)
{
    if (!router.route_stage_failed)
        RouteSearchBudget::expired(nullptr);
    if (cuts.empty())
        return completed && !router.route_stage_failed;

    const bool request_routed = completed && router.routeTaskIsComplete(request);
    bool rebuilt_displaced_routes = true;
    for (const auto &cut : cuts)
    {
        if (!cut.net)
            continue;
        auto &net = *cut.net;
        const auto index = net.findRouteBindingById(cut.route_id);
        if (index >= net.routes.size())
            continue;
        auto &binding = net.routes[index];
        const auto *route = fpga::routeBindingStorage(binding);
        RouteTask task{.from = binding.from, .to = binding.to, .net = &net,
                       .from_port = binding.from_port, .to_port = binding.to_port,
                       .net_name = binding.route_name,
                       .fanout = hasRetainedFanoutPrefix(route),
                       .endpoints_prepared = true};
        if (router.routeTaskIsComplete(task))
            continue;
        if (!request_routed || router.routeStageSearchCancelled())
        {
            rebuilt_displaced_routes = false;
            break;
        }
        const bool can_try_moving = !router.moving_stage &&
            (router.route_progress_stage == route_detail::BASIC_STAGE_INDEX ||
             router.route_progress_stage == route_detail::FANOUT_STAGE_INDEX);
        const bool routed = router.routeTaskOrFail(task, router.route_progress_stage_name,
            hard_failure, router.moving_stage, can_try_moving);
        if (!routed)
        {
            rebuilt_displaced_routes = false;
            break;
        }
    }
    cuts.clear();
    if (!router.route_stage_failed)
        RouteSearchBudget::expired(nullptr);
    return request_routed && rebuilt_displaced_routes && !router.route_stage_failed &&
           !router.route_stage_deadline_expired && !router.route_stage_watchdog_expired &&
           router.routeTaskIsComplete(request);
}
// Complete displaced bindings before releasing the current request's deadline.
// Called by RouteDesign::moveInputSources(), moveSinkAndReconnect(), sinkMoving(), moveUnfinishedDestination(),
// moveUnfinishedTrunk(), driverMoving(), repairCutRoute(), repairTaskGaps(), routeFanoutTask(), routeNetTask(),
// routeTaskBatch() and routeTaskOrFail(), with calls in 8.49_moving_reconnects_displaced_basic_trunk.cpp, 5.1_repair_after_cut.cpp, 5.7_repair_restarts_after_success.cpp and partial_preemption.cpp.
// Each displaced binding can have a separate sink and must complete individually.

static std::vector<Wire> proveConstCanUseOtherWay(
    Tile &tile, const fpga::NetRouteRef &victim, std::span<const Wire> requester);

// Protect the nets and physical source trees of every enclosing requesting connection.
// Called by preemptTakeoff(), preemptLandingTerminal(), and placementInputsCanGround().
// Nested repairs have different active nets and endpoints, which cannot be compared by a node mask.
bool preemptionOwnerIsProtected(const RouteDesign *router, const rtl::Net &net,
                                const rtl::NetRouteBinding &binding)
{
    if (!router)
        return false;
    for (auto *active = router->active_route_request; active;
         active = active->previous)
        if (active->request.net == &net || rtl::sameRouteSource(binding.from, binding.from_port,
                                 active->request.from, active->request.from_port))
            return true;
    return pnr::preemptionOwnerIsTransactionProtected(
        router->preemption_protected_source_keys,
        sourceRouteKey(binding.from, binding.from_port));
}

namespace
{

constexpr size_t FULL_NAME_LIMIT = std::numeric_limits<size_t>::max();
using route_detail::ROUTE_POS_FORK;
using route_detail::ROUTE_POS_SOURCE;
using route_detail::ROUTE_POS_TRANSIT;

using TakeoffVictim = fpga::NetRouteRef;

using RouteNodeMasks = std::array<NodeMask, CB_NODE_DST + 1>;
using RouteMasksByTile = std::map<Coord, RouteNodeMasks, decltype([](Coord a, Coord b)
    { return std::tie(a.x, a.y) < std::tie(b.x, b.y); })>;

static void addRouteNodes(RouteMasksByTile &masks, std::span<const Wire> route)
{
    const auto add = [&](Coord at, int kind, int node)
    {
        if (node >= 0 && kind >= 0 && kind <= CB_NODE_DST)
            masks[at][kind].setBit(node);
    };
    for (const auto &wire : route)
    {
        if (wire.type == Wire::WIRE_ROUTE_EDGE)
        {
            add(wire.from, wire.from_node_type, wire.from_node);
            add(wire.to, wire.to_node_type, wire.to_node);
        }
        else if (wire.type == Wire::WIRE_CROSSBAR)
        {
            add(wire.from, wire.pos == ROUTE_POS_SOURCE ? CB_NODE_LOCAL : CB_NODE_DST, wire.local);
            add(wire.from, CB_NODE_JOINT, wire.joint);
            add(wire.from, CB_NODE_JOINT, wire.joint2);
            add(wire.from, CB_NODE_SRC, wire.jump);
            add(wire.to, CB_NODE_DST, wire.dst);
        }
        else if (wire.type == Wire::WIRE_TILE_PIN)
            add(wire.from, CB_NODE_LOCAL, wire.local);
    }
}
// Reserve every node the requester or a proved replacement needs.
// Called by replacePreemptionVictims() and movePreemptedEndpoints() for the requester and displaced routes.
// Each compact fragment can claim several different node types on two Tiles.

struct ReplacementEndpoint
{
    Coord tile;
    CBNodeNameType type;
    int node;

    bool operator==(const ReplacementEndpoint &) const = default;
};

static Wire replacementEdge(ReplacementEndpoint from, ReplacementEndpoint to)
{
    Wire edge;
    edge.type = Wire::WIRE_ROUTE_EDGE;
    edge.from = from.tile;
    edge.to = to.tile;
    edge.from_node_type = from.type;
    edge.from_node = from.node;
    edge.to_node_type = to.type;
    edge.to_node = to.node;
    return edge;
}
// Represent the proved numeric arc in the ordinary route format.
// Called by proveReplacementSuffix() for Crossbar arcs and resolved JUMPs.

struct ReplacementDepth
{
    size_t next_depth = 0;
    bool exhausted = false;
};

struct ReplacementProofWork
{
    size_t transit_checks = 0;
    size_t jump_targets = 0;
    size_t landing_arcs = 0;
    size_t skipped_bridged_exits = 0;
    size_t reverse_nodes = 0;
    bool disconnected_target = false;
};

using ReplacementTileVisits = absl::flat_hash_map<const Tile *, unsigned>;

static bool countReplacementTileVisits(std::span<const Wire> route, const Tile *&previous,
                                       ReplacementTileVisits &visits)
{
    const auto append = [&](Coord coord)
    {
        const auto *tile = Device::current().getTile(coord.x, coord.y);
        if (!tile || tile == previous)
            return true;
        previous = tile;
        return ++visits[tile] <= RouteTileVisit::limit;
    };
    // Count a new entrance beyond the current Crossbar.
    // Called for both ends of each retained fragment.
    return std::ranges::all_of(route, [&](const Wire &fragment)
    {
        return append(fragment.from) && append(fragment.to);
    });
}
// Count consecutive physical entrances in a retained prefix or tail once.
// Called by proveReplacementSuffix() for the prefix and proveTransitReturn() for the tail.
// Counting a new entrance requires the preceding fragment's last Crossbar.

constexpr size_t quick_replacement_depth = 2;
constexpr size_t short_replacement_depth = 12;

static bool proveReplacementSuffix(ReplacementEndpoint first, ReplacementEndpoint last,
    const rtl::NetRouteBinding &binding, const RouteMasksByTile &released,
    const RouteMasksByTile &reserved, const RouteOvershoot &overshoot, std::vector<Wire> &path,
    size_t &work_left, absl::FunctionRef<bool()> cancelled,
    size_t max_depth = std::numeric_limits<size_t>::max(),
    ReplacementDepth *retained_depth = nullptr, ReplacementProofWork *diagnostic_work = nullptr,
    ReplacementTileVisits retained_visits = {}, size_t state_limit = 32768)
{
    ReplacementDepth initial_depth;
    auto &depth_progress = retained_depth ? *retained_depth : initial_depth;
    if (depth_progress.exhausted)
        return false;
    auto &device = fpga::Device::current();
    const auto *first_tile = device.getTile(first.tile.x, first.tile.y);
    const bool use_jump_span = device.reverse_topology_ready && device.jumps_stay_on_routing_tiles &&
        first_tile && device.routeTile(*first_tile) == first_tile;
    // Without verified routing-Tile spans, allow any displacement in one JUMP.
    constexpr int unlimited = std::numeric_limits<int>::max();
    const JumpDistance distances{last.tile, use_jump_span ? device.maximum_jump_span
                                                         : Coord{unlimited, unlimited}};
    const size_t minimum_hops = distances.minDistance(first.tile);
    if (minimum_hops == std::numeric_limits<size_t>::max() || minimum_hops > max_depth)
        return false;

    const auto finish = device.getTile(last.tile.x, last.tile.y);
    if (!finish || !finish->cb_type)
        return false;
    const auto terminal_reservations = last.type == CB_NODE_LOCAL
        ? fpga::packedInputJointReservations(*finish, binding.to, binding.to_port) : NodeMask{};
    struct ActiveTile
    {
        RouteNodeMasks nodes;
        unsigned visits = 0;
    };
    // Record failed continuations only for this origin, lease projection and overshoot.
    absl::flat_hash_map<std::pair<const Tile *, int>, size_t> failed_depth;
    size_t path_dependencies = 0;
    const bool has_tail_visits = !retained_visits.empty();
    const Tile *last_retained_tile = nullptr;
    if (!countReplacementTileVisits(path, last_retained_tile, retained_visits))
        return false;
    // The first recursive frame counts the prefix's last entrance when the route continues there.
    if (last_retained_tile && last_retained_tile->coord == first.tile)
        --retained_visits[last_retained_tile];

    std::map<const Tile *, ActiveTile> active;
    const auto occupied = [&](Tile &tile, CBNodeNameType type)
    {
        NodeMask mask = fpga::congestionNodeMask(tile.cb, type);
        if (type == CB_NODE_LOCAL)
            mask |= tile.pin_state.leased_nodes;
        if (const auto entry = released.find(tile.coord); entry != released.end())
            mask &= ~entry->second[type];
        if (const auto entry = reserved.find(tile.coord); entry != reserved.end())
            mask |= entry->second[type];
        return mask;
    };
    // Read the occupancy that would remain after admitting the complete requester and its replacements.
    // Called for each departure, arrival, and terminal node during proveReplacementSuffix().

    const auto node_occupied = [&](const Tile &tile, CBNodeNameType type, int node)
    {
        if (const auto claimed = reserved.find(tile.coord);
            claimed != reserved.end() && claimed->second[type].testBit(node))
            return true;
        if (const auto freed = released.find(tile.coord);
            freed != released.end() && freed->second[type].testBit(node))
            return false;
        if (type == CB_NODE_DST)
            return tile.cb.dst_busy.nodes.testBit(node);
        return fpga::congestionNodeMask(tile.cb, type).testBit(node) ||
               (type == CB_NODE_LOCAL && tile.isPinNodeLeased(node));
    };
    // Check a single typed node under the requester and victim leases.
    // Called by find_arrivals(), reaches_origin() and can_follow_jump().

    const size_t max_states = std::min<size_t>(32768, state_limit);
    size_t states = 0;
    bool interrupted = false;
    const auto stopped = [&]
    {
        if (!interrupted)
            interrupted = states >= max_states || !work_left || cancelled();
        return interrupted;
    };
    // Check the state and time limits on every recursive Tile entry and at each depth boundary.
    // Called by the replacement trace, transit checks and iterativeFastSearch().
    unsigned transit_checks = 0;
    const auto stop_transit = [&]
    {
        if (diagnostic_work)
            ++diagnostic_work->transit_checks;
        return interrupted || states >= max_states || !work_left ||
               ((++transit_checks & 63u) == 0 && stopped());
    };
    // Poll deadlines inside long Crossbar walks without rereading the clock on every arc.
    // Called by fastSearch() and the direct and bridged JUMP scans in proveReplacementSuffix().

    // This projection is fixed for one suffix. Active path leases can remove
    // options from it, so the recursive trace still checks the chosen route.
    NodeMask final_arrivals;
    absl::flat_hash_set<const Tile *> final_departures;
    size_t landing_depth = 0;
    bool arrivals_known = false;
    const auto find_arrivals = [&]
    {
        if (arrivals_known)
            return;
        arrivals_known = true;
        if (last.type == CB_NODE_DST)
        {
            final_arrivals.setBit(last.node);
            return;
        }
        const auto &reverse = finish->cb_type->backward_masks;
        if (reverse && finish->cb_type->derived_masks_valid &&
            reverse->local_joints.get(last.node).nodes == NodeMask{} &&
            reverse->local_locals.get(last.node).nodes == NodeMask{})
        {
            final_arrivals = reverse->local_dsts.get(last.node).nodes & ~occupied(*finish, CB_NODE_DST);
            return;
        }
        const auto locals = occupied(*finish, CB_NODE_LOCAL);
        const auto joints = occupied(*finish, CB_NODE_JOINT) | terminal_reservations;
        const auto available = [&](const LocalSearchNode &node)
        {
            if (node.type == CB_NODE_DST)
                return !node_occupied(*finish, CB_NODE_DST, node.node);
            return (node.type == CB_NODE_LOCAL && !locals.testBit(node.node)) ||
                   (node.type == CB_NODE_JOINT && !joints.testBit(node.node));
        };
        // Test the projected leases before searching for a replacement Landing.
        // Called by localSearch() for each predecessor of the destination pin.
        localSearch(*finish, last.node, LocalSearchDirection::input, {CB_NODE_DST, -1},
            available, [&](const LocalNodePath &path)
            {
                if (final_arrivals == NodeMask{})
                    landing_depth = path.size - 2;
                final_arrivals.setBit(path.node.node);
                return SearchStep::stop;
            }, {});
    };
    // The first free DST in depth order gives a lower bound for every off-Tile prefix.
    // Called by proveReplacementSuffix(), can_follow_jump() and can_finish().
    if (first.tile != last.tile && last.type == CB_NODE_LOCAL)
    {
        find_arrivals();
        if (final_arrivals == NodeMask{})
            return false;
        if (minimum_hops + landing_depth > max_depth)
            return false;
    }

    const bool inverse_available = use_jump_span && device.routingTileNeighbors(*finish).has_value();
    bool departures_known = false;
    const auto find_departures = [&]
    {
        if (departures_known)
            return;
        departures_known = true;
        find_arrivals();
        final_arrivals.for_each_set_bit([&](int dst)
        {
            for (const auto &jump : finish->cb_type->src_by_dst.get(dst))
            {
                const auto at = finish->coord + jump.delta;
                auto *source = device.getTile(at.x, at.y);
                if (source && !occupied(*source, CB_NODE_SRC).testBit(jump.node))
                    final_departures.insert(source);
            }
            return false;
        });
    };
    // Collect the possible final SRC Tiles once under the proposed leases.
    // Called by proveReplacementSuffix() before a deep trace and by can_finish() near the target.
    // Each arrival can have several predecessors on different Tiles with independent leases.
    if (inverse_available && first.tile != last.tile && max_depth > quick_replacement_depth)
    {
        find_departures();
        if (final_departures.empty())
            return false;
    }

    if (inverse_available && first.tile != last.tile &&
        (last.type == CB_NODE_LOCAL || last.type == CB_NODE_DST) &&
        max_depth >= short_replacement_depth)
    {
        constexpr size_t reverse_probe_limit = 64;
        absl::flat_hash_set<std::tuple<const Tile *, CBNodeNameType, int>> visited;
        const auto reaches_origin = [&](const auto &visit, const Tile &tile,
                                        CBNodeNameType type, int node) -> bool
        {
            const ReplacementEndpoint point{tile.coord, type, node};
            if (point == first)
                return true;
            if (node < 0 || node >= CB_MAX_NODES ||
                (point != last && node_occupied(tile, type, node)))
                return false;
            if (visited.size() == reverse_probe_limit)
                return !visited.contains({&tile, type, node});
            if (!visited.emplace(&tile, type, node).second)
                return false;
            if (stop_transit() || !routeSearchHasStackRoom())
                return true;

            if (CrossbarTraversal::predecessors(*tile.cb_type, type, node,
                    [&](CBNodeNameType previous_type, int previous)
                    {
                        return visit(visit, tile, previous_type, previous);
                    }))
                return true;
            if (type == CB_NODE_DST)
                for (const auto &jump : tile.cb_type->src_by_dst.get(node))
                {
                    const Coord at = tile.coord + jump.delta;
                    const auto *source = device.getTile(at.x, at.y);
                    if (source && source->cb_type && visit(visit, *source, CB_NODE_SRC, jump.node))
                        return true;
                }
            return false;
        };
        // Check the projected endpoint component without restricting it to the forward corridor.
        // Called before deep replacement at an input LOCAL or a retained DST and for its predecessors.
        // Each incoming JUMP can reach a different Tile and has a separate SRC lease.
        const bool may_reach = reaches_origin(reaches_origin, *finish, last.type, last.node);
        if (diagnostic_work)
        {
            diagnostic_work->reverse_nodes = visited.size();
            diagnostic_work->disconnected_target = !may_reach;
        }
        if (!may_reach)
        {
            depth_progress.exhausted = true;
            return false;
        }
    }

    const auto can_finish = [&](const Tile &from, const fpga::RoutingTileNeighbors &neighbors, size_t remaining)
    {
        find_departures();
        if (final_departures.contains(&from))
            return true;
        return remaining == 2 && std::ranges::any_of(neighbors.jumps, [&](const Tile *via)
        {
            return final_departures.contains(via);
        });
    };
    // Check whether one or two JUMPs can reach a usable arrival under the projected leases.
    // Called by can_follow_jump() only with complete reverse topology.
    // Each arrival has distinct incoming offsets and each departure has its own SRC lease.

    const auto trace = [&](const auto &next, ReplacementEndpoint at, size_t depth,
                           bool &cutoff) -> bool
    {
        if (stopped())
            return false;
        const size_t min_remaining_jumps = distances.minDistance(at.tile);
        if (min_remaining_jumps > depth || (at.tile != last.tile && landing_depth > depth - min_remaining_jumps))
        {
            cutoff |= min_remaining_jumps != std::numeric_limits<size_t>::max();
            return false;
        }
        ++states;
        --work_left;
        countRouteSearchExpansion(RouteSearchEngine::preemption_replacement);
        if (at == last && !has_tail_visits)
        {
            ++path_dependencies;
            return combinatorialRouteVisitsValid(path);
        }
        auto *tile = device.getTile(at.tile.x, at.tile.y);
        if (!tile || !tile->cb_type || at.node < 0)
            return false;
        auto &visit = active[tile];
        if (visit.visits != 0 || at == last)
            ++path_dependencies;
        const auto retained = retained_visits.find(tile);
        const unsigned prior_visits = retained != retained_visits.end() ? retained->second : 0;
        const bool can_enter = prior_visits + visit.visits < RouteTileVisit::limit;
        if (at == last)
            return (can_enter || (!path.empty() && path.back().from == at.tile)) &&
                   combinatorialRouteVisitsValid(path);
        if (!can_enter || visit.nodes[at.type].testBit(at.node))
            return false;
        ++visit.visits;
        visit.nodes[at.type].setBit(at.node);
        const auto release_visit = on_return([&]
        {
            visit.nodes[at.type].clearBit(at.node);
            --visit.visits;
        });

        auto joints = occupied(*tile, CB_NODE_JOINT) | visit.nodes[CB_NODE_JOINT];
        auto locals = occupied(*tile, CB_NODE_LOCAL) | visit.nodes[CB_NODE_LOCAL];
        if (tile == finish && last.type == CB_NODE_LOCAL)
        {
            const auto blocked_joints = joints | terminal_reservations;
            const auto available = [&](const LocalSearchNode &node)
            {
                if (diagnostic_work)
                    ++diagnostic_work->landing_arcs;
                if (stopped())
                    return false;
                if (node.type == at.type && node.node == at.node)
                    return true;
                return (node.type == CB_NODE_LOCAL && !locals.testBit(node.node)) ||
                       (node.type == CB_NODE_JOINT && !blocked_joints.testBit(node.node));
            };
            // Use the projected leases, allowing the arrival already held by this frame.
            // Called by localSearch() in the replacement trace at the sink.
            const auto landing = [&](const LocalNodePath &arc)
            {
                for (auto *part = &arc; part->parent; part = part->parent)
                    path.push_back(replacementEdge({tile->coord, part->node.type, part->node.node},
                        {tile->coord, part->parent->node.type, part->parent->node.node}));
                return SearchStep::done;
            };
            // Emit the Landing edges in signal order at the exact arrival.
            // Called by localSearch() in the replacement trace at the sink.
            // Each parent contributes a separate edge to the replacement route.
            const auto size = path.size();
            if (localSearch(*tile, last.node, LocalSearchDirection::input, {at.type, at.node},
                            available, landing, {depth, &cutoff}))
            {
                if (combinatorialRouteVisitsValid(path))
                    return true;
                ++path_dependencies;
            }
            path.resize(size);
        }
        if (stopped())
            return false;
        if (depth == 0)
        {
            cutoff = true;
            return false;
        }
        auto sources = occupied(*tile, CB_NODE_SRC) | visit.nodes[CB_NODE_SRC];
        joints |= fpga::packedInputJointReservations(*tile);
        for (const auto &reservation : tile->input_local_reservations)
            locals.setBit(reservation.first);
        const auto can_follow_jump = [&](Tile &destination, ReplacementEndpoint arrived, size_t available_depth)
        {
            if ((arrived != last && node_occupied(destination, CB_NODE_DST, arrived.node)) ||
                overshoot.rejects(first.tile, at.tile, arrived.tile, last.tile))
                return false;
            const size_t min_remaining_jumps = distances.minDistance(arrived.tile);
            if (min_remaining_jumps >= available_depth || landing_depth >= available_depth - min_remaining_jumps)
            {
                cutoff |= min_remaining_jumps != std::numeric_limits<size_t>::max();
                return false;
            }
            const auto jump_depth = available_depth - landing_depth;
            if (jump_depth == 1 && &destination == finish)
            {
                find_arrivals();
                if (!final_arrivals.testBit(arrived.node))
                {
                    cutoff = true;
                    return false;
                }
            }
            if (inverse_available && (jump_depth == 2 || jump_depth == 3) && &destination != finish)
            {
                const auto neighbors = device.routingTileNeighbors(destination);
                if (neighbors && !can_finish(destination, *neighbors, jump_depth - 1))
                {
                    // Only a Tile with an available exit can benefit from a deeper pass.
                    if (destination.cb_type && !neighbors->jumps.empty())
                    {
                        destination.cb_type->ensureDerivedMasks();
                        cutoff |= (destination.cb_type->valid_src_nodes & ~occupied(destination, CB_NODE_SRC)) != NodeMask{};
                    }
                    return false;
                }
            }
            const auto failed = failed_depth.find({&destination, arrived.node});
            if (failed == failed_depth.end() || failed->second < available_depth - 1)
                return true;
            cutoff |= failed->second != std::numeric_limits<size_t>::max();
            return false;
        };
        // Check leases and depth, including adjacency for the last two JUMPs.
        // Called before finding an internal bridge and before appending a physical JUMP.
        const auto allow_bridged_exit = [&](int src)
        {
            Device::JumpTargetCursor cursor;
            TileJumpTarget target;
            while (!stop_transit() && device.nextJumpTarget(*tile, src, cursor, target))
                if (can_follow_jump(*target.tile, {target.tile->coord, CB_NODE_DST, target.dst_node}, depth - 1))
                    return true;
            if (diagnostic_work)
                ++diagnostic_work->skipped_bridged_exits;
            return false;
        };
        // Search for an admissible physical destination before building any internal route to the SRC.
        // Called by fastSearch() after all direct departures fail.
        // An SRC can resolve to several Tiles and each arrival has its own live leases and bounds.
        return pnr::fastSearch(*tile->cb_type, last.tile - at.tile, at.type, at.node,
            locals, joints, sources, [&](int src, const CrossbarPath *bridge)
            {
                const size_t remaining = depth - 1 - (bridge ? bridge->depth : 0);
                Device::JumpTargetCursor cursor;
                TileJumpTarget target;
                while (!stop_transit() && device.nextJumpTarget(*tile, src, cursor, target))
                {
                    if (diagnostic_work)
                        ++diagnostic_work->jump_targets;
                    const ReplacementEndpoint arrived{target.tile->coord, CB_NODE_DST, target.dst_node};
                    if (!can_follow_jump(*target.tile, arrived, remaining + 1))
                        continue;
                    const auto size = path.size();
                    ReplacementEndpoint previous = at;
                    const auto append = [&](const auto &emit, const CrossbarPath *relay) -> void
                    {
                        if (!relay)
                            return;
                        emit(emit, relay->previous);
                        const ReplacementEndpoint node{at.tile, relay->bridge.type, relay->bridge.node};
                        path.push_back(replacementEdge(previous, node));
                        previous = node;
                    };
                    // Append the intermediate Crossbar arcs in the order the signal traverses them.
                    // Called for the selected departure and recursively for its intermediate nodes.
                    append(append, bridge);
                    const ReplacementEndpoint departure{at.tile, CB_NODE_SRC, src};
                    if (previous != departure)
                        path.push_back(replacementEdge(previous, departure));
                    auto jump = replacementEdge(departure, arrived);
                    jump.route_jump = target.jump_node;
                    jump.dst_wire_name = target.dst_wire;
                    path.push_back(std::move(jump));
                    for (size_t i = size; i + 1 < path.size(); ++i)
                        visit.nodes[path[i].to_node_type].setBit(path[i].to_node);
                    const size_t dependencies_before = path_dependencies;
                    bool child_cutoff = false;
                    if (next(next, arrived, remaining, child_cutoff))
                        return true;
                    cutoff |= child_cutoff;
                    // A return to an active Tile or a rejected complete path may depend on this prefix.
                    if (dependencies_before == path_dependencies && !stopped())
                        failed_depth[{target.tile, arrived.node}] = child_cutoff
                            ? remaining : std::numeric_limits<size_t>::max();
                    for (size_t i = size; i + 1 < path.size(); ++i)
                        visit.nodes[path[i].to_node_type].clearBit(path[i].to_node);
                    path.resize(size);
                }
                return false;
            }, stop_transit, CrossbarTransit::all, allow_bridged_exit,
               {depth - 1, &cutoff});
    };
    // Charge JUMPs and intermediate LOCALs and JOINTs to the same replacement depth.
    // Called at the retained prefix and recursively for each resolved departure.
    const bool tries_local = first.tile == last.tile && depth_progress.next_depth == 0;
    if (tries_local)
    {
        bool cutoff = false;
        if (trace(trace, first, 0, cutoff))
            return true;
        if (stopped())
            return false;
        depth_progress.next_depth = 1;
    }
    const size_t step = fastSearchStep(first.tile, last.tile);
    const size_t depth = std::min(max_depth, 10 * step);
    const size_t direct_depth = std::max(quick_replacement_depth, minimum_hops + landing_depth);
    // Try the smallest feasible depth before the first full STEP.
    if (direct_depth < std::min(step, depth) && depth_progress.next_depth <= direct_depth)
    {
        bool cutoff = false;
        if (trace(trace, first, direct_depth, cutoff))
            return true;
        if (stopped())
            return false;
        depth_progress.next_depth = direct_depth + 1;
        depth_progress.exhausted = !cutoff;
        if (depth_progress.exhausted)
            return false;
    }
    return iterativeFastSearch(first.tile, last.tile, depth, [&](size_t limit, bool &cutoff)
    {
        if (limit < depth_progress.next_depth)
        {
            cutoff = true;
            return false;
        }
        if (trace(trace, first, limit, cutoff))
            return true;
        if (!stopped())
        {
            depth_progress.next_depth = limit + 1;
            depth_progress.exhausted = !cutoff;
        }
        return false;
    }, stopped);
}
// Screen isolated LOCALs and retained DSTs before searching under the proposed leases and Tile visits.
// Called by proveTransitReturn(), replacePreemptionVictims() and MovedSourceTrunks::planReconnections().

bool samePreemptionVictim(const fpga::NetRouteRef &left,
                          const fpga::NetRouteRef &right)
{
    return left.net == right.net && left.binding_index == right.binding_index;
}
// Compare the stable binding identity of two preemption owners.
// Called by RouteDesign::preemptTakeoff() and RouteDesign::preemptLandingTerminal().

struct ProvedVictimRoute
{
    NetRouteRef victim;
    ReplacementEndpoint first, last;
    size_t replacement_start;
    std::vector<Wire> route;
    bool uses_sibling_prefix = false;
    size_t retained_tail_size = 0;
    std::vector<rtl::NetRouteBinding *> pin_aliases{};
};

static ReplacementEndpoint replacementStart(const Wire &previous)
{
    if (previous.type == Wire::WIRE_ROUTE_EDGE || previous.type == Wire::WIRE_FORK)
        return {previous.to, static_cast<CBNodeNameType>(previous.to_node_type), previous.to_node};
    if (previous.type == Wire::WIRE_CROSSBAR)
        return {previous.to, CB_NODE_DST, previous.dst};
    return {previous.from, CB_NODE_LOCAL, previous.local};
}
// Read the physical node at the end of a retained prefix.
// Called by replacementMayEnterSink() and replacePreemptionVictims() to locate a victim's origins.

static bool replacementMayEnterSink(Tile &tile, const NetRouteRef &victim,
                                    std::span<const RouteCutNode> cuts,
                                    std::span<const RouteCutNode> released,
                                    const RouteNodeMasks *reserved = nullptr)
{
    auto &binding = victim.net->routes[victim.binding_index];
    const auto *original = fpga::routeBindingStorage(binding);
    if (!original || !fpga::isRouteComplete(*original) || original->back().from != tile.coord)
        return true;
    const int pin = original->back().local;

    RouteNodeMasks occupied, cut_nodes, origins, seen;
    for (const auto kind : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
        occupied[kind] = fpga::congestionNodeMask(tile.cb, kind);
    occupied[CB_NODE_LOCAL] |= tile.pin_state.leased_nodes;
    for (const auto &node : released)
        if (node.tile == tile.coord)
            occupied[node.type].clearBit(node.node);
    if (reserved)
        for (const auto kind : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
            occupied[kind] |= (*reserved)[kind];
    for (const auto &node : cuts)
        if (node.tile == tile.coord)
            cut_nodes[node.type].setBit(node.node);

    for (auto &candidate : victim.net->routes)
    {
        RouteSearchBudget::expired(nullptr);
        if (!rtl::sameRouteSource(binding.from, binding.from_port, candidate.from, candidate.from_port))
            continue;
        const auto *path = fpga::routeBindingStorage(candidate);
        if (!path || path->empty())
            continue;
        for (const Wire &wire : *path)
        {
            RouteSearchBudget::expired(nullptr);
            const auto start = replacementStart(wire);
            if (start.tile == tile.coord && start.node >= 0 &&
                (start.type != CB_NODE_LOCAL || start.node != pin))
                origins[start.type].setBit(start.node);
        }
    }

    size_t work_left = 64;
    const auto visit = [&](const LocalArcPath &arc)
    {
        if (!arc.parent)
            return SearchStep::expand;
        const auto type = arc.type;
        const int predecessor = arc.node;
        RouteSearchBudget::expired(nullptr);
        if (seen[type].testBit(predecessor) || cut_nodes[type].testBit(predecessor))
            return SearchStep::stop;
        seen[type].setBit(predecessor);
        if (origins[type].testBit(predecessor))
            return SearchStep::done;
        if (occupied[type].testBit(predecessor))
            return SearchStep::stop;
        if (!work_left || !routeSearchHasStackRoom() || type == CB_NODE_DST)
            return SearchStep::done;
        --work_left;
        return SearchStep::expand;
    };
    // Stop at a retained origin or a free arrival under the proposed releases.
    // Called by localSearch() for each predecessor of the incumbent input.
    seen[CB_NODE_LOCAL].setBit(pin);
    return localSearch(*tile.cb_type, LocalSearchDirection::input, {CB_NODE_LOCAL, pin}, visit);
}
// Reject a disconnected victim input using the proposed releases and any proved requester leases.
// Called by preemptLandingTerminal() and replacePreemptionVictims() for a cut at the victim's input Crossbar.

static size_t collectDownstreamBranches(
    const rtl::NetRouteBinding &owner, std::span<const Wire> route, size_t begin,
    std::unordered_set<const rtl::NetRouteBinding *> &unavailable)
{
    size_t first = route.size();
    for (size_t i = begin; i + 1 < route.size(); ++i)
    {
        const auto &step = route[i];
        auto *tile = Device::current().getTile(step.to.x, step.to.y);
        if (!tile || step.type == Wire::WIRE_TILE_PIN || step.type == Wire::WIRE_FORK)
            continue;
        const auto inspect = [&](rtl::NetRouteBinding &candidate)
        {
            if (unavailable.contains(&candidate))
                return;
            auto *child = routeBindingStorage(candidate);
            if (!child || child->empty() || child->front().type != Wire::WIRE_FORK ||
                !forkMatches(child->front(), step) ||
                !rtl::sameRouteSource(owner.from, owner.from_port, candidate.from, candidate.from_port))
                return;
            // A logical alias follows the original input pin during publication.
            if (child->size() == 2 && child->back().shared && child->back().type == Wire::WIRE_TILE_PIN &&
                route.back().type == Wire::WIRE_TILE_PIN && child->back().from == route.back().from &&
                child->back().local == route.back().local)
                return;
            first = std::min(first, i);
            unavailable.insert(&candidate);
            collectDownstreamBranches(candidate, *child, 1, unavailable);
        };
        // Exclude each dependent path and its children from potential replacement origins.
        // Called for registrations on the current Tile in collectDownstreamBranches().
        if (tile->routed_bindings_authoritative)
        {
            for (const auto &ref : tile->routed_bindings)
                if (ref.net && ref.first_fragment == 0)
                {
                    const auto index = ref.net->findRouteBindingById(ref.route_id);
                    if (index < ref.net->routes.size())
                        inspect(ref.net->routes[index]);
                }
        }
        else
            for (const auto &ref : tile->routedNets)
                if (ref.peer)
                    for (auto &candidate : ref.peer->routes)
                        inspect(candidate);
    }
    return first;
}
// Locate the earliest dependent fork and exclude the disconnected subtree from sibling searches.
// Called by replacePreemptionVictims() and recursively for each child binding.
// Each registration identifies a distinct parent node and a separate set of descendants.

static bool preservesBranchPoints(std::vector<ProvedVictimRoute> &proved,
                                  const std::vector<RouteCutNode> &cuts)
{
    std::unordered_set<const rtl::NetRouteBinding *> replaced;
    for (const auto &proof : proved)
        replaced.insert(&proof.victim.net->routes[proof.victim.binding_index]);
    for (auto &proof : proved)
    {
        auto &net = *proof.victim.net;
        if (net.distributed_source)
            continue;
        auto &binding = net.routes[proof.victim.binding_index];
        const auto &original = *routeBindingStorage(binding);
        const auto size = original.size();
        // When we rejoin through a sibling, preserveSurvivingSourcePrefix
        // transfers the intact path up to its fork to that sibling.
        const auto keep = proof.uses_sibling_prefix
            ? std::min(routeNodeCut(original, cuts), firstCutTileFragment(original, cuts))
            : proof.replacement_start;
        // A transit replacement reconnects the old tail at its identical incoming DST.
        const auto end = proof.retained_tail_size ? size - proof.retained_tail_size - 1 : size;
        const bool same_pin = proof.route.size() >= 2 && original.back().type == Wire::WIRE_TILE_PIN &&
            proof.route.back().type == Wire::WIRE_TILE_PIN && proof.route.back().from == original.back().from &&
            proof.route.back().local == original.back().local;
        if (end > keep && lastSurvivingFork(net, binding, &replaced, end,
                                            same_pin ? &proof.pin_aliases : nullptr).end > keep)
            return false;
    }
    return true;
}
// Verify surviving branch points and plan how shared inputs will follow a replacement.
// Called by proveTransitReturn() and replacePreemptionVictims() before preview or publication.
// Each replacement has a different cut and a different set of child bindings.

static void compactReplacementBranches(std::vector<ProvedVictimRoute> &proved)
{
    for (size_t i = proved.size(); i > 1; --i)
    {
        auto &child = proved[i - 1];
        if (child.victim.net->distributed_source)
            continue;
        const auto &binding = child.victim.net->routes[child.victim.binding_index];
        size_t common = 0;
        for (size_t j = 0; j + 1 < i; ++j)
        {
            const auto &parent = proved[j];
            const auto &other = parent.victim.net->routes[parent.victim.binding_index];
            if (!rtl::sameRouteSource(binding.from, binding.from_port, other.from, other.from_port))
                continue;
            const auto limit = std::min(child.route.size() - child.retained_tail_size, parent.route.size());
            const auto count = firstRouteMatch(0, limit, [&](size_t k)
            {
                return (child.route[k].type == Wire::WIRE_TILE_PIN && k > 0) ||
                       !samePhysicalFragment(child.route[k], parent.route[k]);
            });
            common = std::max(common, count);
        }
        if (common <= child.replacement_start)
            continue;
        child.route.erase(child.route.begin(), child.route.begin() + common - 1);
        child.route.front() = forkAfter(child.route.front());
        child.uses_sibling_prefix = true;
        child.replacement_start = 1;
        if (child.route.size() > 1)
            child.route[1].owns_from = false;
    }
}
// Store a detour used by several victims only on the first binding that proved it.
// Called by publishVictimRoutes() before publishing a multi-victim plan.
// Reverse order keeps earlier proofs available while comparing physical steps.

static void publishVictimRoutes(std::vector<ProvedVictimRoute> &proved)
{
    compactReplacementBranches(proved);
    std::unordered_set<const rtl::NetRouteBinding *> replacing;
    for (auto &proof : proved)
    {
        pnr::MovingRollback::changing(proof.victim.net);
        replacing.insert(&proof.victim.net->routes[proof.victim.binding_index]);
        replacing.insert(proof.pin_aliases.begin(), proof.pin_aliases.end());
    }
    std::map<rtl::Net *, std::vector<std::vector<Wire>>> old_routes;
    for (auto &proof : proved)
    {
        auto &net = *proof.victim.net;
        auto &binding = net.routes[proof.victim.binding_index];
        auto &live = *fpga::routeBindingStorage(binding);
        if (!net.distributed_source)
        {
            for (auto *alias : proof.pin_aliases)
                fpga::routeBindingStorage(*alias)->front() = forkAfter(proof.route[proof.route.size() - 2]);
            fpga::preserveSurvivingSourcePrefix(net, proof.victim.binding_index, &replacing,
                                               proof.uses_sibling_prefix ? 0 : proof.replacement_start,
                                               live.size() - proof.retained_tail_size - (proof.retained_tail_size != 0));
            if (!proof.uses_sibling_prefix)
                std::copy_n(live.begin(), proof.replacement_start, proof.route.begin());
        }
        old_routes[&net].push_back(std::exchange(live, std::move(proof.route)));
        const size_t replacement_size = live.size() - proof.replacement_start - proof.retained_tail_size;
        for (const auto &edge : std::span(live).subspan(proof.replacement_start, replacement_size))
        {
            if (edge.type == Wire::WIRE_TILE_PIN)
                Device::current().getTile(edge.from.x, edge.from.y)->leasePinNode(edge.local);
            else
            {
                auto &to = *Device::current().getTile(edge.to.x, edge.to.y);
                leasedLocalRouteNodes(to, static_cast<CBNodeNameType>(edge.to_node_type))
                    .setBit(edge.to_node);
                if (edge.owns_from)
                {
                    auto &from = *Device::current().getTile(edge.from.x, edge.from.y);
                    leasedLocalRouteNodes(from, static_cast<CBNodeNameType>(edge.from_node_type))
                        .setBit(edge.from_node);
                }
            }
        }
    }
    std::vector<const std::vector<Wire> *> removed;
    for (const auto &[net, routes] : old_routes)
    {
        fpga::refreshNetRouteTiles(*net, routes);
        for (const auto &route : routes)
            removed.push_back(&route);
    }
    clearRouteLeases(removed, true);
}
// Transfer intact prefixes and pin aliases, install replacements and release old unowned resources.
// Called by replacePreemptionVictims(), proveTransitReturn() and constant preemption.

static bool proveTransitReturn(const std::vector<NetRouteRef> &victims,
    const std::vector<RouteCutNode> &cuts, std::span<const Wire> requester,
    size_t &work_left, absl::FunctionRef<bool()> interrupted,
    absl::FunctionRef<bool()> scan_stopped, bool diagnose, bool publish)
{
    if (victims.empty() || requester.empty())
        return false;

    const bool landing_joint = cuts.size() == 1 &&
        cuts.front().type == CB_NODE_JOINT && requester.back().type == Wire::WIRE_TILE_PIN &&
        requester.back().from == cuts.front().tile && routeNodeCut(requester, cuts) < requester.size();
    const auto matches_paired_jump = [&]
    {
        if (cuts.size() != 2)
            return false;
        const auto last_jump = std::find_if(requester.rbegin(), requester.rend(),
            [](const auto &fragment) { return fragment.from != fragment.to; });
        if (last_jump == requester.rend())
            return false;
        const auto has_cut = [&](Coord at, CBNodeNameType type, int node)
        {
            return std::ranges::any_of(cuts, [&](const auto &cut)
            { return cut.tile == at && cut.type == type && cut.node == node; });
        };
        // Match a physical JUMP end to its contested lease.
        // Called for the requesting SRC and DST in matches_paired_jump().
        // The cuts may be listed in either order and refer to separate Tiles.
        const bool compact_jump = last_jump->type == Wire::WIRE_CROSSBAR;
        const bool typed_jump = last_jump->type == Wire::WIRE_ROUTE_EDGE &&
            last_jump->from_node_type == CB_NODE_SRC && last_jump->to_node_type == CB_NODE_DST;
        if ((!compact_jump && !typed_jump) ||
            !has_cut(last_jump->from, CB_NODE_SRC, compact_jump ? last_jump->jump : last_jump->from_node) ||
            !has_cut(last_jump->to, CB_NODE_DST, compact_jump ? last_jump->dst : last_jump->to_node))
            return false;
        const bool final_landing = requester.back().type == Wire::WIRE_TILE_PIN &&
            requester.back().from == last_jump->to;
        const bool shared_direct_takeoff = victims.size() > 1 && compact_jump &&
            last_jump->pos == route_detail::ROUTE_POS_SOURCE &&
            std::ranges::none_of(std::next(last_jump), requester.rend(),
                                [](const auto &fragment) { return fragment.from != fragment.to; });
        return final_landing || shared_direct_takeoff;
    };
    // Check that the two requested cuts are the exact SRC and DST of an eligible JUMP.
    // Called by proveTransitReturn() for SRC and DST cut pairs.
    if (!landing_joint && !matches_paired_jump())
        return false;

    struct Segment
    {
        const std::vector<Wire> *route;
        size_t first, last;
    };
    std::vector<Segment> cuts_by_binding;
    for (const auto &victim : victims)
    {
        if (interrupted() || victim.net != victims.front().net || victim.net->distributed_source)
            return false;
        auto &binding = victim.net->routes[victim.binding_index];
        const auto *route = fpga::routeBindingStorage(binding);
        if (!route || !fpga::isRouteComplete(*route))
            return false;
        size_t first = firstCutTileFragment(*route, cuts);
        if (first == 0 || first >= route->size())
            return false;
        const size_t last = transitCutEnd(*route, first, cuts);
        if (last <= first || last >= route->size())
            return false;
        if (!cuts_by_binding.empty())
        {
            const auto &reference = cuts_by_binding.front();
            if (first != reference.first || last != reference.last ||
                !std::ranges::equal(std::span(*reference.route).first(last),
                                    std::span(*route).first(last), pnr::samePhysicalFragment))
                return false;
        }
        cuts_by_binding.push_back({route, first, last});
    }

    const auto &segment = cuts_by_binding.front();
    const auto start = replacementStart((*segment.route)[segment.first - 1]);
    const auto end = replacementStart((*segment.route)[segment.last - 1]);
    if (start.type != CB_NODE_DST || end.type != CB_NODE_DST || start == end)
        return false;

    ReplacementTileVisits tail_visits;
    for (const auto &cut : cuts_by_binding)
    {
        // The detour counts the entrance to the rejoin Tile itself.
        const Tile *previous = Device::current().getTile(end.tile.x, end.tile.y);
        ReplacementTileVisits visits;
        if (!countReplacementTileVisits(std::span(*cut.route).subspan(cut.last), previous, visits))
            return false;
        // Each binding gets the same detour and its own tail.
        for (const auto &[tile, count] : visits)
        {
            auto &maximum = tail_visits[tile];
            maximum = std::max(maximum, count);
        }
    }

    const auto released_nodes = fpga::previewNetRouteCuts(victims, cuts, true);
    if (!std::ranges::all_of(cuts, [&](const auto &cut)
    {
        return std::ranges::any_of(released_nodes, [&](const auto &released)
        { return released.tile == cut.tile && released.type == cut.type && released.node == cut.node; });
    }))
        return false;
    RouteMasksByTile released, reserved;
    for (const auto &node : released_nodes)
        released[node.tile][node.type].setBit(node.node);
    for (const auto &node : cuts)
        reserved[node.tile][node.type].setBit(node.node);
    addRouteNodes(reserved, requester);
    addRouteNodes(reserved, std::span(*segment.route).first(segment.first));
    if (const auto at = reserved.find(end.tile);
        at != reserved.end() && at->second[end.type].testBit(end.node))
        return false;

    const auto &victim = victims.front();
    auto &binding = victim.net->routes[victim.binding_index];
    std::vector<Wire> path(segment.route->begin(), segment.route->begin() + segment.first);
    const RouteOvershoot overshoot{.tiles = held_route_overshoot_tiles};
    size_t probe = std::min(work_left - work_left / 4,
                            3 * route_detail::full_search_states_per_hop / 2);
    const auto before = probe;
    const auto stopped = [&] { return probe == 0 || scan_stopped(); };
    // Check the transit allowance on every node and share the replacement scan's clock.
    // Called by proveReplacementSuffix() while reconnecting the retained tail.
    const size_t depth_limit = victims.size() == 1 ? std::numeric_limits<size_t>::max() : 8;
    ReplacementProofWork diagnostic_work;
    const bool found = proveReplacementSuffix(start, end, binding, released, reserved,
        overshoot, path, probe, stopped, depth_limit, nullptr,
        diagnose ? &diagnostic_work : nullptr, std::move(tail_visits));
    work_left -= before - probe;
    if (diagnose || found)
    {
        const auto reverse_work = diagnose
            ? std::format(" reverse_nodes={} disconnected_target={}", diagnostic_work.reverse_nodes,
                          diagnostic_work.disconnected_target)
            : std::string{};
        PNR_LOG1("ROUT", "PREEMPTION_TRANSIT_RETURN owners={} from=({},{})/DST_{} to=({},{})/DST_{} "
                 "success={} states={}{}",
                 victims.size(), start.tile.x, start.tile.y, start.node, end.tile.x, end.tile.y,
                 end.node, found, before - probe, reverse_work);
    }
    if (!found || interrupted())
        return false;

    // The removed compact departure may own the retained prefix's last DST.
    path[segment.first].owns_from = true;
    std::vector<ProvedVictimRoute> proofs;
    for (size_t i = 0; i < victims.size(); ++i)
    {
        const auto &original = *cuts_by_binding[i].route;
        ProvedVictimRoute proof{victims[i], start, end, segment.first, path, false,
                                original.size() - segment.last};
        std::copy_n(original.begin(), segment.first, proof.route.begin());
        proof.route.insert(proof.route.end(), original.begin() + segment.last, original.end());
        if (interrupted() || !combinatorialRouteVisitsValid(proof.route))
            return false;
        proofs.push_back(std::move(proof));
    }
    if (!preservesBranchPoints(proofs, cuts))
        return false;
    if (publish)
        publishVictimRoutes(proofs);
    return true;
}
// Keep the retained origin leased and prove a detour to the exact tail, using ordinary depth for a single route.
// Called by replacePreemptionVictims() for paired JUMPs and transit Landing JOINTs during Moving.

static bool replacePreemptionVictims(
    const std::vector<NetRouteRef> &victims, const std::vector<RouteCutNode> &cuts,
    std::span<const Wire> requester, absl::FunctionRef<bool()> cancelled,
    bool diagnose = false, bool publish_replacements = true, bool preserve_transit_tail = false)
{
    size_t unlimited_work = std::numeric_limits<size_t>::max();
    size_t &work_left = route_detail::RouteReplacementBudget::workLeft(unlimited_work);
    if (work_left == 0)
        return false;
    const auto interrupted = [&]
    {
        return !routeSearchHasStackRoom() || cancelled();
    };
    // Enforce the enclosing connection and stage limits while preserving room for stack cleanup.
    // Called by stopped(), proveTransitReturn() and before publishing completed replacements.
    RouteSearchBudget::NodeProbeTimer cancellation_probes;
    bool proof_interrupted = false;
    const auto stopped = [&]
    {
        if (!work_left || proof_interrupted || !routeSearchHasStackRoom() || InputRepairBudget::stopped())
            return true;
        if (cancellation_probes.due())
            proof_interrupted = interrupted();
        return proof_interrupted;
    };
    // Check work and stack on every node and poll the caller for cancellation every 64 probes.
    // Called by the victim, pin and prefix scans and proveReplacementSuffix().
    if (preserve_transit_tail &&
        proveTransitReturn(victims, cuts, requester, work_left,
                           interrupted, stopped, diagnose, publish_replacements))
        return true;

    const auto released_nodes = fpga::previewNetRouteCuts(victims, cuts, false);
    if (!std::ranges::all_of(cuts, [&](const auto &cut)
        {
            return std::ranges::any_of(released_nodes, [&](const auto &released)
            {
                return released.tile == cut.tile && released.type == cut.type && released.node == cut.node;
            });
        }))
        return false;

    RouteMasksByTile released, reserved;
    for (const auto &node : released_nodes)
        released[node.tile][node.type].setBit(node.node);
    for (const auto &node : cuts)
        reserved[node.tile][node.type].setBit(node.node);
    addRouteNodes(reserved, requester);

    std::unordered_set<const rtl::NetRouteBinding *> unavailable;
    for (const auto &victim : victims)
        unavailable.insert(&victim.net->routes[victim.binding_index]);
    struct RetainedRange
    {
        size_t prefix, tail;
    };
    std::vector<RetainedRange> retained;
    retained.reserve(victims.size());
    for (const auto &victim : victims)
    {
        auto &binding = victim.net->routes[victim.binding_index];
        const auto &original = *fpga::routeBindingStorage(binding);
        if (original.empty())
            return false;
        if (victim.net->distributed_source)
        {
            if (!fpga::isRouteComplete(original))
                return false;
            retained.push_back({0, original.size()});
            continue;
        }
        size_t keep = std::min(routeNodeCut(original, cuts), firstCutTileFragment(original, cuts));
        while (keep != 0)
        {
            const auto end = replacementStart(original[keep - 1]);
            if (std::ranges::none_of(cuts, [&](const auto &cut)
                {
                    return cut.tile == end.tile && cut.type == end.type && cut.node == end.node;
                }))
                break;
            --keep;
        }
        if (!keep || keep == original.size())
            return false;
        size_t tail = original.size();
        if (isRouteComplete(original))
        {
            size_t fork = collectDownstreamBranches(binding, original, keep, unavailable);
            if (fork < original.size())
            {
                // A fork on an internal Crossbar edge retains the entry to that Crossbar too.
                while (fork > keep && replacementStart(original[fork]).type != CB_NODE_DST)
                    --fork;
                const auto target = replacementStart(original[fork]);
                if (target.type != CB_NODE_DST || target.node < 0 ||
                    reserved[target.tile][target.type].testBit(target.node))
                    return false;
                tail = fork + 1;
                const auto suffix = std::span(original).subspan(tail);
                if (routeNodeCut(suffix, cuts) != suffix.size())
                    return false;
                addRouteNodes(reserved, suffix);
            }
        }
        retained.push_back({keep, tail});
        addRouteNodes(reserved, std::span(original).first(keep));
    }

    std::vector<ProvedVictimRoute> proved;
    for (size_t index = 0; index < victims.size(); ++index)
    {
        const auto &victim = victims[index];
        if (stopped())
            return false;
        auto &binding = victim.net->routes[victim.binding_index];
        const auto &original = *fpga::routeBindingStorage(binding);
        if (victim.net->distributed_source)
        {
            auto &tile = *Device::current().getTile(original.back().from.x, original.back().from.y);
            auto replacement = proveConstCanUseOtherWay(tile, victim, requester);
            if (replacement.empty())
                return false;
            const auto existing = reserved.find(tile.coord);
            if (existing != reserved.end() && std::ranges::any_of(replacement, [&](const Wire &wire)
                {
                    return wire.type == Wire::WIRE_ROUTE_EDGE &&
                           existing->second[wire.to_node_type].testBit(wire.to_node);
                }))
                return false;
            addRouteNodes(reserved, replacement);
            proved.push_back({victim, {}, {}, 0, std::move(replacement)});
            continue;
        }

        const auto [keep, tail] = retained[index];
        const bool rejoin = tail < original.size();
        ReplacementTileVisits tail_visits;
        if (rejoin)
        {
            const auto coord = original[tail - 1].to;
            const Tile *previous = Device::current().getTile(coord.x, coord.y);
            if (!countReplacementTileVisits(std::span(original).subspan(tail), previous, tail_visits))
                return false;
        }
        const auto first = replacementStart(original[keep - 1]);
        const bool has_original_sink = fpga::isRouteComplete(original);
        const auto prove_destination = [&](const Wire &pin) -> bool
        {
            const auto last = rejoin ? replacementStart(original[tail - 1])
                                     : ReplacementEndpoint{pin.from, CB_NODE_LOCAL, pin.local};
            if (!rejoin && victims.size() == 1 && has_original_sink &&
                std::ranges::any_of(cuts, [&](const auto &cut) { return cut.tile == last.tile; }))
            {
                auto *terminal = Device::current().getTile(last.tile.x, last.tile.y);
                const auto taken = reserved.find(last.tile);
                if (terminal && terminal->cb_type &&
                    !replacementMayEnterSink(*terminal, victim, cuts, released_nodes,
                        taken == reserved.end() ? nullptr : &taken->second))
                    return false;
            }
            if (diagnose)
            {
                PNR_LOG1("ROUT", "PREEMPTION_VICTIM_BEGIN route='{}' retained={} "
                         "from=({},{})/{}:{} target=({},{})/{}_{} retained_tail={}",
                         binding.route_name, keep, first.tile.x, first.tile.y,
                         static_cast<int>(first.type), first.node, last.tile.x, last.tile.y,
                         rejoin ? "DST" : "LOCAL", last.node, original.size() - tail);
                for (const auto &node : released_nodes)
                    PNR_LOG1("ROUT", "PREEMPTION_RELEASE tile=({},{}) type={} node={}",
                             node.tile.x, node.tile.y, static_cast<int>(node.type), node.node);
                for (const auto &node : cuts)
                    PNR_LOG1("ROUT", "PREEMPTION_CUT tile=({},{}) type={} node={}",
                             node.tile.x, node.tile.y, static_cast<int>(node.type), node.node);
            }
            const auto matches = [&](const ProvedVictimRoute &proof)
            {
                const auto &other = proof.victim.net->routes[proof.victim.binding_index];
                if (rejoin || proof.retained_tail_size || last != proof.last || !rtl::sameRouteSource(other.from, other.from_port,
                                                                binding.from, binding.from_port))
                    return false;
                if (proof.uses_sibling_prefix || first == proof.first)
                    return true;
                const size_t shared_prefix = proof.replacement_start;
                return shared_prefix > 0 && shared_prefix <= keep &&
                       std::ranges::equal(std::span(original).first(shared_prefix),
                                          std::span(proof.route).first(shared_prefix),
                                          pnr::samePhysicalFragment);
            };
            // Reuse a proved route to the shared input, including when it starts from an earlier common prefix.
            // Called by replacePreemptionVictims() before considering another search.
            const auto reusable = std::ranges::find_if(proved, matches);
            ProvedVictimRoute proof{victim, first, last, keep, {original.begin(), original.begin() + keep}};
            if (reusable != proved.end())
            {
                if (reusable->uses_sibling_prefix || first != reusable->first)
                {
                    proof.first = reusable->first;
                    proof.replacement_start = reusable->replacement_start;
                    proof.route.resize(proof.replacement_start);
                }
                if (reusable->uses_sibling_prefix)
                {
                    proof.uses_sibling_prefix = true;
                    std::copy_n(reusable->route.begin(), proof.replacement_start, proof.route.begin());
                }
                proof.route.insert(proof.route.end(), reusable->route.begin() + reusable->replacement_start,
                                   std::prev(reusable->route.end()));
            }
            else
            {
                const auto terminal = reserved.find(last.tile);
                if (!rejoin && terminal != reserved.end() && terminal->second[last.type].testBit(last.node))
                    return false;
                const auto matching_prefix_size = [&](const ProvedVictimRoute &earlier)
                {
                    const auto &other = earlier.victim.net->routes[earlier.victim.binding_index];
                    if (!rtl::sameRouteSource(other.from, other.from_port, binding.from, binding.from_port))
                        return size_t{0};
                    if (earlier.first == first)
                        return keep;
                    const size_t prefix = earlier.replacement_start;
                    return prefix && prefix <= keep &&
                        std::ranges::equal(std::span(original).first(prefix),
                                           std::span(earlier.route).first(prefix),
                                           pnr::samePhysicalFragment) ? prefix : size_t{0};
                };
                // Find the retained prefix that can join a proved replacement for the same driver.
                // Called by try_shared_replacement() before joining an earlier replacement.
                bool retained_wider_anchor_seen = false;
                RouteOvershoot retained_bounds{.wider_anchor_seen = &retained_wider_anchor_seen};
                size_t prefix_states = 32768;
                absl::flat_hash_map<const Wire *, ReplacementDepth> shared_depths;
                const auto try_shared_replacement = [&](const ProvedVictimRoute &earlier, size_t max_depth)
                {
                    const size_t prefix = matching_prefix_size(earlier);
                    if (!prefix)
                        return false;
                    proof.route.assign(original.begin(), original.begin() + prefix);
                    const auto suffix = std::span(earlier.route).subspan(earlier.replacement_start);
                    for (size_t i = suffix.size(); i > 0 && !stopped(); --i)
                    {
                        const auto &edge = suffix[i - 1];
                        if (edge.type != Wire::WIRE_ROUTE_EDGE || edge.to_node_type != CB_NODE_DST)
                            continue;
                        auto &depth = shared_depths[&edge];
                        if (depth.exhausted || depth.next_depth > max_depth)
                            continue;
                        proof.route.insert(proof.route.end(), suffix.begin(), suffix.begin() + i);
                        if (proveReplacementSuffix(replacementStart(edge), last, binding, released, reserved,
                                                   retained_bounds, proof.route, work_left, stopped, max_depth, &depth, nullptr, tail_visits, prefix_states))
                        {
                            proof.first = replacementStart(original[prefix - 1]);
                            proof.replacement_start = prefix;
                            return true;
                        }
                        proof.route.resize(prefix);
                    }
                    if (prefix != keep)
                        proof.route.assign(original.begin(), original.begin() + keep);
                    return false;
                };
                // Try departures from a proved replacement using the victim's matching retained prefix.
                // Called by try_origins() after a shared transit cut.
                // The departure DSTs have different path lengths, leases and continuations.
                size_t tried_prefixes = 0;
                std::vector<ReplacementDepth> retained_depths(keep);
                ReplacementDepth wider_first_depth;
                constexpr size_t full_replacement_depth = std::numeric_limits<size_t>::max();
                const auto try_retained_origin = [&](size_t kept, ReplacementEndpoint start, size_t max_depth,
                                                     const RouteOvershoot &bounds, ReplacementDepth *depth_progress)
                {
                    proof.route.assign(original.begin(), original.begin() + kept);
                    if (diagnose)
                        PNR_LOG1("ROUT", "PREEMPTION_SUFFIX_BEGIN route='{}' prefix={} "
                                 "from=({},{})/{}:{} max_depth={} first_unsearched={} overshoot={}",
                                 binding.route_name, kept, start.tile.x, start.tile.y,
                                 static_cast<int>(start.type), start.node, max_depth,
                                 depth_progress ? depth_progress->next_depth : 0, bounds.tiles);
                    const auto begin = diagnose ? scalepnr::ElapsedClock::now()
                                                : scalepnr::ElapsedClock::time_point{};
                    constexpr auto replacement_engine = static_cast<size_t>(RouteSearchEngine::preemption_replacement);
                    const auto states_before = diagnose ? routeSearchCounts()[replacement_engine] : 0;
                    ReplacementProofWork diagnostic_work;
                    const bool found = proveReplacementSuffix(start, last, binding, released, reserved,
                        bounds, proof.route, work_left, stopped, max_depth, depth_progress,
                        diagnose ? &diagnostic_work : nullptr, tail_visits, prefix_states);
                    if (diagnose)
                        PNR_LOG1("ROUT", "PREEMPTION_SUFFIX_END prefix={} success={} states={} "
                                 "elapsed_us={} "
                                 "transit_checks={} jump_targets={} landing_arcs={} skipped_bridged_exits={} "
                                 "reverse_nodes={} disconnected_target={}",
                                 kept, found, routeSearchCounts()[replacement_engine] - states_before,
                                 std::chrono::duration_cast<std::chrono::microseconds>(
                                     scalepnr::ElapsedClock::now() - begin).count(),
                                 diagnostic_work.transit_checks, diagnostic_work.jump_targets,
                                 diagnostic_work.landing_arcs, diagnostic_work.skipped_bridged_exits,
                                 diagnostic_work.reverse_nodes, diagnostic_work.disconnected_target);
                    if (!found)
                        return false;
                    proof.first = start;
                    proof.replacement_start = kept;
                    return true;
                };
                // Prove and record a replacement from one exact retained node.
                // Called by the retained-origin scan and the early seven-Tile proof.

                const auto try_retained_origins = [&](size_t max_depth,
                                                      size_t minimum_return_prefix = std::numeric_limits<size_t>::max())
                {
                    size_t tried = 0;
                    auto previous_start = first;
                    const bool narrow = retained_bounds.tiles == route_overshoot_tiles;
                    for (size_t kept = keep; kept > 0 && !stopped(); --kept)
                    {
                        const auto start = replacementStart(original[kept - 1]);
                        if (kept != keep && (start == previous_start || start.node < 0 ||
                            (start.type != CB_NODE_DST && start.type != CB_NODE_LOCAL)))
                            continue;
                        previous_start = start;
                        if (!narrow && first.tile == last.tile &&
                            (start.type != CB_NODE_DST || (start.tile == last.tile && kept < minimum_return_prefix)))
                            continue;
                        auto *depth_progress = narrow ? &retained_depths[kept - 1]
                                                      : kept == keep ? &wider_first_depth : nullptr;
                        if (depth_progress && (depth_progress->exhausted || depth_progress->next_depth > max_depth))
                            continue;
                        ++tried;
                        if (try_retained_origin(kept, start, max_depth, retained_bounds, depth_progress))
                            return true;

                        // Give the retained DST its observed wider JUMP before tracing earlier prefixes.
                        if (narrow && kept == keep && max_depth == short_replacement_depth &&
                            depth_progress->exhausted && retained_wider_anchor_seen &&
                            first.type == CB_NODE_DST && first.tile != last.tile && !stopped())
                        {
                            const RouteOvershoot wider{.tiles = held_route_overshoot_tiles};
                            if (try_retained_origin(keep, first, max_depth, wider, &wider_first_depth))
                                return true;
                        }
                    }
                    tried_prefixes = std::max(tried_prefixes, tried);
                    return false;
                };
                // Trace retained prefixes and allow wider returns after a proved earlier visit to the sink.
                // Called by the quick, short, normal and wider replacement passes in replacePreemptionVictims().
                // Each retained origin has its own exact node and remaining depths.
                bool sibling_wider_anchor_seen = false;
                struct SiblingPrefixProof
                {
                    std::span<const Wire> prefix;
                    ReplacementDepth depth;
                };
                using SiblingPrefixKey = std::tuple<int, int, int, size_t, int>;
                absl::flat_hash_map<SiblingPrefixKey, std::vector<SiblingPrefixProof>> sibling_prefix_proofs;
                const auto try_sibling_origins = [&](size_t max_depth, int overshoot_tiles = route_overshoot_tiles)
                {
                    for (size_t sibling_index = 0; !stopped() && sibling_index < victim.net->routes.size();
                         ++sibling_index)
                    {
                        auto &sibling = victim.net->routes[sibling_index];
                        if (!rtl::sameRouteSource(sibling.from, sibling.from_port, binding.from, binding.from_port) ||
                            unavailable.contains(&sibling))
                            continue;
                        const auto *sibling_route = fpga::routeBindingStorage(sibling);
                        if (!sibling_route || !fpga::isRouteComplete(*sibling_route))
                            continue;
                        const size_t common = firstRouteMatch(0, std::min(keep, sibling_route->size()),
                            [&](size_t i) { return !pnr::samePhysicalFragment(original[i], (*sibling_route)[i]); });
                        // The displaced route's own proof has already checked the common prefix.
                        const RouteOvershoot sibling_bounds{
                            .tiles = overshoot_tiles,
                            .wider_anchor_seen = overshoot_tiles == route_overshoot_tiles
                                ? &sibling_wider_anchor_seen : nullptr};
                        if (sibling_route->size() < 2)
                            continue;
                        for (size_t size = sibling_route->size() - 1; size > std::max(common, size_t{1}) && !stopped(); --size)
                        {
                            const auto start = replacementStart((*sibling_route)[size - 1]);
                            if (start.type != CB_NODE_DST || start.node < 0)
                                continue;
                            const auto prefix = std::span(*sibling_route).first(size);
                            auto &proofs = sibling_prefix_proofs[{start.tile.x, start.tile.y, start.node,
                                                                 size, overshoot_tiles}];
                            const auto earlier = std::ranges::find_if(proofs, [&](const auto &attempt)
                            {
                                return attempt.prefix.data() == prefix.data() ||
                                       std::ranges::equal(attempt.prefix, prefix, pnr::samePhysicalFragment);
                            });
                            auto &depth = earlier != proofs.end() ? earlier->depth
                                : proofs.emplace_back(SiblingPrefixProof{prefix, {}}).depth;
                            if (depth.exhausted || depth.next_depth > max_depth)
                                continue;
                            ++tried_prefixes;
                            proof.route.assign(prefix.begin(), prefix.end());
                            const auto begin = diagnose ? scalepnr::ElapsedClock::now()
                                                        : scalepnr::ElapsedClock::time_point{};
                            constexpr auto replacement_engine = static_cast<size_t>(RouteSearchEngine::preemption_replacement);
                            const auto states_before = diagnose ? routeSearchCounts()[replacement_engine] : 0;
                            if (diagnose)
                                PNR_LOG1("ROUT", "PREEMPTION_SIBLING_BEGIN route='{}' prefix={} "
                                         "from=({},{})/DST_{} max_depth={} overshoot={}",
                                         sibling.route_name, size, start.tile.x, start.tile.y,
                                         start.node, max_depth, overshoot_tiles);
                            const bool found = proveReplacementSuffix(start, last, binding, released, reserved,
                                sibling_bounds, proof.route, work_left, stopped, max_depth, &depth, nullptr, tail_visits, prefix_states);
                            if (diagnose)
                                PNR_LOG1("ROUT", "PREEMPTION_SIBLING_END prefix={} success={} states={} "
                                         "elapsed_us={}",
                                         size, found, routeSearchCounts()[replacement_engine] - states_before,
                                         std::chrono::duration_cast<std::chrono::microseconds>(
                                             scalepnr::ElapsedClock::now() - begin).count());
                            if (!found)
                                continue;
                            proof.route.erase(proof.route.begin(), proof.route.begin() + size - 1);
                            proof.route.front() = routeFork(start.tile, start.type, start.node);
                            proof.first = start;
                            proof.replacement_start = 1;
                            proof.uses_sibling_prefix = true;
                            return true;
                        }
                    }
                    return false;
                };
                // Prove a replacement from a surviving sibling and resume exact prefixes at their next depth.
                // Called at both depths and when retrying with seven Tiles of overshoot.
                const auto try_wider_corridor = [&]
                {
                    if (stopped())
                        return false;
                    const bool returns_to_cut_landing = first.type == CB_NODE_DST &&
                        first.tile == last.tile && victims.size() == 1 && has_original_sink &&
                        std::ranges::any_of(cuts, [&](const auto &cut)
                        {
                            return cut.tile == last.tile && cut.type == CB_NODE_JOINT;
                        });
                    // The retained route already reached this Crossbar. Try its surviving sibling
                    // before widening the work spent searching earlier parts of the cut route.
                    const bool try_wider_sibling_first = returns_to_cut_landing && sibling_wider_anchor_seen;
                    if (try_wider_sibling_first && try_sibling_origins(full_replacement_depth, held_route_overshoot_tiles))
                        return true;
                    if (first.type == CB_NODE_DST && retained_wider_anchor_seen)
                    {
                        size_t minimum_return_prefix = std::numeric_limits<size_t>::max();
                        if (returns_to_cut_landing)
                        {
                            const auto prefix = std::span(original).first(keep);
                            const auto departure = std::ranges::find_if(prefix, [&](const Wire &wire)
                            {
                                return wire.from == last.tile && wire.to != last.tile;
                            });
                            if (departure != prefix.end())
                                minimum_return_prefix = static_cast<size_t>(departure - prefix.begin()) + 1;
                        }
                        retained_bounds = RouteOvershoot{.tiles = held_route_overshoot_tiles};
                        if (try_retained_origins(full_replacement_depth, minimum_return_prefix))
                            return true;
                    }
                    return !try_wider_sibling_first && sibling_wider_anchor_seen && !stopped() &&
                        try_sibling_origins(full_replacement_depth, held_route_overshoot_tiles);
                };
                // Retry wider JUMPs from eligible retained or sibling prefixes, including a proved return to Landing.
                // Called after the ordinary replacement paths in replacePreemptionVictims().
                const auto try_origins = [&](size_t max_depth)
                {
                    // Share the last bounded STEP across the starts seen on the previous pass.
                    // A truncated start remains eligible for the full pass with the work left.
                    prefix_states = max_depth == short_replacement_depth && tried_prefixes > 1
                        ? std::max<size_t>(1, work_left / tried_prefixes) : 32768;
                    tried_prefixes = 0;
                    if (try_retained_origins(max_depth))
                        return true;
                    for (const auto &earlier : proved)
                        if (try_shared_replacement(earlier, max_depth))
                            return true;
                    return try_sibling_origins(max_depth);
                };
                // Try short routes across all branch points before deepening an individual search.
                // Called by the replacement proof for each input.
                // Each branch has different retained leases and completed search depths.
                if (!try_origins(quick_replacement_depth) &&
                    !try_origins(short_replacement_depth / 2) &&
                    !try_origins(short_replacement_depth) &&
                    !try_origins(full_replacement_depth) && !try_wider_corridor())
                {
                    if (diagnose)
                        PNR_LOG1("ROUT", "PREEMPTION_VICTIM_REJECT route='{}'"
                            " from=({},{})/{}:{} to=({},{})/{}:{} prefixes={} work_left={}",
                            binding.route_name, first.tile.x, first.tile.y, static_cast<int>(first.type),
                            first.node, last.tile.x, last.tile.y, static_cast<int>(last.type),
                            last.node, tried_prefixes, work_left);
                    return false;
                }
            }
            if (proof.route.size() > proof.replacement_start)
                proof.route[proof.replacement_start].owns_from = proof.replacement_start == 0 ||
                    proof.route[proof.replacement_start - 1].type != Wire::WIRE_FORK;
            if (rejoin)
            {
                proof.retained_tail_size = original.size() - tail;
                proof.route.insert(proof.route.end(), original.begin() + tail, original.end());
                if (!combinatorialRouteVisitsValid(proof.route))
                    return false;
            }
            else
            {
                proof.route.push_back(pin);
                proof.route.back().shared = false;
            }
            addRouteNodes(reserved, proof.route);
            proved.push_back(std::move(proof));
            return true;
        };
        // Reconnect a dependent fork or prove a complete Landing while the original tree stays leased.
        // Called by replacePreemptionVictims() for each complete route and each relocated input pin.
        if (has_original_sink)
        {
            if (!prove_destination(original.back()))
                return false;
            continue;
        }

        // A placement move can leave only the connected prefix of an input route.
        // Resolve its endpoint from the new placement before releasing any transit.
        if (!binding.to || !binding.to->tile.peer)
            return false;
        bool connected = false;
        for (Tile *tile : route_detail::routeTileCandidates(*binding.to, binding.to_port, false))
        {
            if (stopped())
                return false;
            if (!tile || !tile->cb_type)
                continue;
            const auto pins = route_detail::routeTileInputNodes(*tile, *binding.to, binding.to_port);
            connected = pins.for_each_set_bit([&](int local)
            {
                if (stopped())
                    return true;
                if (tile->isPinNodeLeased(local))
                    return false;
                Wire pin;
                pin.from = pin.to = tile->coord;
                pin.local = local;
                route_detail::fillTilePinEndpoint(pin, *binding.to, binding.to_port, TILE_PIN_INPUT);
                return prove_destination(pin);
            });
            if (connected)
                break;
        }
        if (!connected || interrupted())
            return false;
    }
    if (interrupted())
        return false;
    if (!preservesBranchPoints(proved, cuts))
        return false;
    if (publish_replacements)
        publishVictimRoutes(proved);
    return true;
}
// Reconnect the first dependent fork or the input pin, preserving unaffected branches until all proofs succeed.
// Called by preemptTakeoff(), preemptLandingTerminal(), replacePreemptedRoutes() and provePreemptionReplacements().

enum class PreemptedEndpoint { none, driver, sink };

static PreemptedEndpoint preemptedEndpoint(RouteDesign &router, const NetRouteRef &owner,
                                           std::span<const RouteCutNode> cuts)
{
    if (!router.canCutRoutes() || !owner.net || owner.net->distributed_source ||
        !owner.net->routeCanBePreempted() || owner.binding_index >= owner.net->routes.size())
        return PreemptedEndpoint::none;
    auto &binding = owner.net->routes[owner.binding_index];
    const auto *route = routeBindingStorage(binding);
    if (!route || !routeIsComplete(*route) || !binding.from || !binding.to ||
        preemptionOwnerIsProtected(&router, *owner.net, binding))
        return PreemptedEndpoint::none;
    for (const auto &cut : cuts)
    {
        const auto *tile = Device::current().getTile(cut.tile.x, cut.tile.y);
        if (!tile || !routeUsesNode(*route, *tile, cut.type, cut.node, false, true))
            continue;
        const bool output = cut.type != CB_NODE_DST && bindingFromTile(binding, *tile);
        if (!output && (cut.type == CB_NODE_SRC || !bindingToTile(binding, *tile)))
            continue;
        auto *cell = output ? route_detail::movingSourcePlacementOwner(binding.from)
                            : movingPlacementTarget(binding.to);
        if (!cell || !cell->tile.peer || router.moving_input_cells.contains(cell) ||
            movingInstIsFinished(router.move_finished_insts, cell))
            return PreemptedEndpoint::none;
        for (auto *parent = router.active_route_request; parent; parent = parent->previous)
            if (cell == movingPlacementTarget(parent->request.to) ||
                cell == route_detail::movingSourcePlacementOwner(parent->request.from))
                return PreemptedEndpoint::none;
        if (!MovingRollback::requestChildMove())
            return PreemptedEndpoint::none;
        return output ? PreemptedEndpoint::driver : PreemptedEndpoint::sink;
    }
    return PreemptedEndpoint::none;
}
// Identify the displaced input or output while protecting every enclosing placement.
// Called by preemptTakeoff(), preemptLandingTerminal(), movePreemptedEndpoints() and canExtendPreemptingTakeoff().
// A paired JUMP spans two Tiles and nested requests can hold different cells.

static bool movePreemptedEndpoints(RouteDesign &router, const std::vector<NetRouteRef> &victims,
    const std::vector<RouteCutNode> &cuts, std::span<const Wire> requester, bool preview = false)
{
    if (victims.empty() || requester.empty() || !routeSearchHasStackRoom() ||
        router.routeStageSearchCancelled())
        return false;
    struct Displaced
    {
        RouteDesign::RouteTask task;
        PreemptedEndpoint endpoint;
    };
    std::vector<Displaced> displaced;
    for (const auto &owner : victims)
    {
        const auto endpoint = preemptedEndpoint(router, owner, cuts);
        if (endpoint == PreemptedEndpoint::none)
            return false;
        auto &binding = owner.net->routes[owner.binding_index];
        displaced.push_back({{.from = binding.from, .to = binding.to, .net = owner.net,
            .from_port = binding.from_port, .to_port = binding.to_port, .net_name = binding.route_name,
            .fanout = hasRetainedFanoutPrefix(routeBindingStorage(binding))}, endpoint});
    }

    MovingRollback attempt(&router.active_route_request->cuts);
    bool keep = false;
    const on_return rollback([&]
    {
        if (!keep)
        {
            attempt.restore();
            router.fanout_branch_indexes.clear();
        }
    });
    // Discard previews and any partial move, including successful earlier child calls.
    // Called on every exit from movePreemptedEndpoints().
    MovingRollback::trying(requester);
    for (const auto &owner : victims)
        if (!unrouteNetBranch(*owner.net, owner.binding_index))
            return false;
    for (const auto &cut : cuts)
    {
        auto *tile = Device::current().getTile(cut.tile.x, cut.tile.y);
        if (!tile || RouteEndpoints::terminalMask(*tile, cut.type).testBit(cut.node))
            return false;
    }

    // Keep the whole requester visible to nested searches until the caller installs it.
    RouteMasksByTile reserved;
    addRouteNodes(reserved, requester);
    const auto reserve = [&](bool acquire)
    {
        for (auto &[coord, masks] : reserved)
        {
            auto &tile = *Device::current().getTile(coord.x, coord.y);
            for (auto type : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
            {
                auto &busy = RouteEndpoints::terminalMask(tile, type);
                if (acquire)
                {
                    masks[type] &= ~busy;
                    busy |= masks[type];
                }
                else
                    busy &= ~masks[type];
            }
        }
    };
    // Change only previously free bits, leaving the other leases of each Tile intact.
    // Called before and after the child searches in movePreemptedEndpoints().
    // Each touched Tile has separate typed occupancy masks.
    reserve(true);
    auto *parent_work = route_detail::RouteReplacementBudget::exchangeWork(nullptr);
    const on_return release([&]
    {
        route_detail::RouteReplacementBudget::exchangeWork(parent_work);
        reserve(false);
    });
    // Resume the parent proof without refunding its earlier work and release the requester's nodes.
    // Called when movePreemptedEndpoints() returns, including previews and failed placements.
    router.fanout_branch_indexes.clear();
    const bool profile = routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", router.active_route_request->request.net_name);
    for (auto &[task, endpoint] : displaced)
    {
        RouteDesign::MovingConnectionFailure failure;
        if (router.routeTaskIsComplete(task))
            continue;
        const auto *cell = endpoint == PreemptedEndpoint::sink ? movingPlacementTarget(task.to)
            : route_detail::movingSourcePlacementOwner(task.from);
        const auto original = cell->coord;
        const bool connected = endpoint == PreemptedEndpoint::sink
            ? router.moveSinkAndReconnect(task, nullptr, &task, nullptr, false, nullptr, &failure)
            : router.routeWithDriverMoving(task, nullptr, nullptr, nullptr, nullptr, nullptr, &failure);
        if (profile)
            std::cout << std::format("PREEMPTION_MOVE requester=\"{}\" owner=\"{}\" endpoint={} "
                "old=({},{}) new=({},{}) preview={} connected={}\n",
                router.active_route_request->request.net_name, task.net_name,
                endpoint == PreemptedEndpoint::sink ? "sink" : "driver",
                original.x, original.y, cell->coord.x, cell->coord.y, preview, connected);
        if (!connected || router.routeStageSearchCancelled())
            return false;
    }
    for (auto &[task, endpoint] : displaced)
    {
        router.canonicalizeRouteTaskSource(task);
        if (!router.routeTaskIsComplete(task))
            return false;
    }
    keep = !preview;
    return true;
}
// Reconnect displaced endpoints recursively after ordinary replacement has failed.
// Called by replacePreemptedRoutes(), preemptTakeoff(), preemptLandingTerminal() and provePreemptionReplacements().

} // namespace

bool MovedSourceTrunks::planReconnections(RouteDesign &router, const std::vector<rtl::Net *> &nets,
    const std::unordered_set<rtl::Inst *> &moving, bool backward,
    const std::string &only_port)
{
    using namespace route_detail;
    // Index aliases of each moved output once. A local load has no downstream JUMP to retain.
    std::vector<rtl::Net *> sources;
    std::unordered_set<rtl::Net *> seen;
    for (auto *net : nets)
    {
        if (!net || net->distributed_source || !net->routeCanBePreempted())
            continue;
        for (const auto &binding : net->routes)
        {
            if (!moving.contains(binding.from) || binding.from_port.empty())
                continue;
            if (seen.insert(net).second)
                sources.push_back(net);
            const auto at = router.source_route_nets.find(sourceRouteKey(binding.from, binding.from_port));
            if (at != router.source_route_nets.end())
                for (auto *other : at->second)
                    if (other && seen.insert(other).second)
                        sources.push_back(other);
            break;
        }
    }

    const auto route_of = [](const Branch &branch) -> const std::vector<Wire> &
    {
        return *routeBindingStorage(branch.ref.net->routes[branch.ref.binding_index]);
    };
    // Resolve a live binding without caching a pointer into a cell's wire vectors.
    // Called by planReconnections() while indexing and validating the tree.
    using Node = std::tuple<int, int, int, int>;
    const auto key = [](const Wire &fork)
    {
        return Node{fork.to.x, fork.to.y, fork.to_node_type, fork.to_node};
    };
    // Include the node kind because a DST and JOINT can have the same number.
    // Called by planReconnections() for each owned step and branch reference.
    std::map<Node, std::pair<size_t, size_t>> owners;
    std::vector<Branch> paths;
    for (auto *net : sources)
    {
        if (net->distributed_source || !net->routeCanBePreempted())
            continue;
        for (size_t i = 0; i < net->routes.size(); ++i)
        {
            auto &binding = net->routes[i];
            if (!moving.contains(binding.from) || moving.contains(binding.to) || !binding.to ||
                (!only_port.empty() && binding.from_port != only_port))
                continue;
            const auto *route = routeBindingStorage(binding);
            if (!route || !isRouteComplete(*route))
                continue;
            // Old captures store the path to the fork in front of every branch.
            size_t start = route->front().type == Wire::WIRE_FORK ? 1 : 0;
            if (!start)
            {
                while (start + 1 < route->size() && (*route)[start].shared)
                    ++start;
                if (start > 1 && (*route)[start - 1].type == Wire::WIRE_CROSSBAR &&
                    (*route)[start - 1].jump < 0 && (*route)[start - 1].joint < 0)
                    --start;
                if (start == 1 && route->front().type == Wire::WIRE_TILE_PIN)
                    start = 0;
            }
            // Some captures omit the shared flag on a second copy of the
            // same driver path. Only collapse a continuous prefix. A later
            // intersection cannot establish where this branch departed.
            bool prefix = route->front().type != Wire::WIRE_FORK;
            for (size_t j = start; j + 1 < route->size(); ++j)
            {
                const auto &step = (*route)[j];
                if (step.type == Wire::WIRE_TILE_PIN || step.shared ||
                    (step.type == Wire::WIRE_CROSSBAR && step.jump < 0 && step.joint < 0))
                    continue;
                auto [at, inserted] = owners.try_emplace(key(forkAfter(step)), paths.size(), j + 1);
                if (!prefix)
                    continue;
                if (inserted || at->second.first == paths.size())
                {
                    prefix = false;
                    continue;
                }
                const auto &owner = paths[at->second.first];
                const auto &parent = owner.ref.net->routes[owner.ref.binding_index];
                prefix = rtl::sameRouteSource(binding.from, binding.from_port, parent.from, parent.from_port) &&
                         samePhysicalFragment(step, route_of(owner)[at->second.second - 1]);
                if (prefix)
                    start = j + 1;
            }
            paths.push_back({{net, i}, start});
        }
    }

    std::vector<std::vector<size_t>> children(paths.size());
    for (size_t i = 0; i < paths.size(); ++i)
    {
        auto &branch = paths[i];
        if (!branch.keep_from)
            continue;
        auto at = owners.find(key(forkAfter(route_of(branch)[branch.keep_from - 1])));
        if (at == owners.end() || at->second.first == i)
            continue;
        branch.parent_end = at->second.second;
        children[at->second.first].push_back(i);
    }
    for (size_t i = 0; i < paths.size(); ++i)
    {
        if (paths[i].keep_from || children[i].empty())
            continue;
        const auto &route = route_of(paths[i]);
        size_t end = route.size();
        for (size_t child : children[i])
            end = std::min(end, paths[child].parent_end);
        while (end && routeAnchorDst(route[end - 1]) < 0)
            --end;
        if (!end)
            continue;
        auto &tree = trunks.emplace_back();
        tree.branches.push_back({paths[i].ref, end});
        const auto append_children = [&](auto &&self, size_t path, size_t parent) -> void
        {
            for (size_t child : children[path])
            {
                const size_t index = tree.branches.size();
                paths[child].parent = parent;
                tree.branches.push_back(paths[child]);
                self(self, child, index);
            }
        };
        // Record each private suffix once, with the location of its departure in its parent.
        // Called recursively from each independent driver exit in planReconnections().
        // Tree edges carry a route index and an ordered offset.
        append_children(append_children, i, 0);
    }
    RouteMasksByTile reserved;
    struct Start
    {
        const Trunk *tree;
        const Branch *branch;
        size_t end;
        ReplacementEndpoint anchor;
    };
    std::map<const Trunk *, Start> joins;
    std::ranges::stable_sort(trunks, std::greater<>{}, [](const Trunk &trunk) { return trunk.branches.size(); });
    // Each tree owns at least one binding. Keep pointers to already proved trunks stable
    // if a blocked fork must be split into its outgoing branches.
    trunks.reserve(paths.size());
    const auto advance_anchor = [&](size_t index)
    {
        auto &branches = trunks[index].branches;
        auto &head = branches.front();
        const auto &owner = route_of(head);
        size_t next = head.keep_from;
        while (next < owner.size() && routeAnchorDst(owner[next]) < 0)
            ++next;
        if (next < owner.size() && std::ranges::none_of(branches, [&](const Branch &branch)
            { return branch.parent_end && !branch.parent && branch.parent_end <= next; }))
        {
            // This private JUMP feeds no earlier fork. Replace only its
            // approach and keep the remaining branch at the next DST.
            head.keep_from = next + 1;
            return true;
        }
        // Several passthrough bindings can share a JUMP into the same input.
        // Once that last arrival fails there is no downstream fork to preserve.
        // Leave these aliases for the enclosing move to reconnect together.
        if (branches.size() > 1 && next == owner.size())
        {
            const auto &input = head.ref.net->routes[head.ref.binding_index];
            const auto same_input = [&](const Branch &branch)
            {
                const auto &binding = branch.ref.net->routes[branch.ref.binding_index];
                return binding.to == input.to && binding.to_port == input.to_port;
            };
            // Identify bindings ending at the same physical input.
            // Called by advance_anchor() after exhausting the owner's last JUMP.
            if (std::ranges::all_of(branches, same_input))
            {
                trunks.erase(trunks.begin() + index);
                return true;
            }
        }
        if (branches.size() == 1)
        {
            // The last DST of a private branch is unreachable. Let the enclosing
            // move route that input through a different Landing, but never drop
            // the last remaining tree of the output.
            const auto &binding = head.ref.net->routes[head.ref.binding_index];
            const auto same_output = [&](const Trunk &other)
            {
                if (&other == &trunks[index])
                    return false;
                const auto &ref = other.branches.front().ref;
                const auto &root = ref.net->routes[ref.binding_index];
                return samePhysicalSource(binding.from, binding.from_port, root.from, root.from_port);
            };
            // Identify a surviving tree belonging to this output, including its aliases.
            // Called by advance_anchor() after exhausting a private branch.
            if (std::ranges::none_of(trunks, same_output))
                return false;
            trunks.erase(trunks.begin() + index);
            return true;
        }
        std::vector<Trunk> parts;
        std::vector<std::pair<size_t, size_t>> location(branches.size());
        size_t released = 0;
        for (size_t i = 0; i < branches.size(); ++i)
        {
            const auto &branch = branches[i];
            if (!i || (!branch.parent && branch.parent_end == branches.front().keep_from))
            {
                // Keep the next JUMP and everything it feeds. Either the owner
                // or a private follower can end at the blocked fork itself.
                const auto &path = route_of(branch);
                size_t end = branch.keep_from;
                while (end < path.size() && routeAnchorDst(path[end]) < 0)
                    ++end;
                if (end == path.size())
                {
                    if (++released > 1)
                        return false;
                    location[i] = {paths.size(), 0};
                    continue;
                }
                location[i] = {parts.size(), 0};
                parts.emplace_back().branches.push_back({branch.ref, end + 1});
                continue;
            }
            auto [tree, parent] = location[branch.parent];
            if (tree >= parts.size())
                return false;
            auto &part = parts[tree].branches;
            if (branch.parent_end < part[parent].keep_from)
                return false;
            location[i] = {tree, part.size()};
            part.push_back(branch);
            part.back().parent = parent;
        }
        if (parts.empty() || parts.size() + released < 2)
            return false;
        trunks[index] = std::move(parts.front());
        for (size_t i = 1; i < parts.size(); ++i)
            trunks.push_back(std::move(parts[i]));
        // Give the largest surviving tree the first chance to reach the driver.
        // Its JUMPs then become starts for the smaller branches, including leaves.
        std::stable_sort(trunks.begin() + index, trunks.end(), [](const Trunk &a, const Trunk &b)
        {
            return a.branches.size() > b.branches.size();
        });
        return true;
    };
    // Preserve downstream JUMPs and let Moving reconnect one leaf ending at an unreachable fork.
    // Called by planReconnections() before committing any route or changing any existing lease.
    // Each binding has a distinct parent offset and a different first retained JUMP.
    std::unordered_map<std::string, size_t> output_work;
    for (size_t index_in_plan = 0; index_in_plan < trunks.size();)
    {
        auto &trunk = trunks[index_in_plan];
        auto &first = trunk.branches.front();
        auto &binding = first.ref.net->routes[first.ref.binding_index];
        auto *source = binding.from;
        const auto &port = binding.from_port;
        if (!source || !source->tile.peer)
            return false;
        const auto &original = route_of(first);
        const Wire &fork = original[first.keep_from - 1];
        const ReplacementEndpoint last{fork.to, CB_NODE_DST, routeAnchorDst(fork)};
        const bool debug_trunk = routeDebugEnabled("SCALEPNR_TRACE_MOVED_OUTPUT") &&
            routeDebugMatches("SCALEPNR_TRACE_MOVED_OUTPUT", source->makeName(route_detail::FULL_NAME_LIMIT));
        const bool trace_steps = debug_trunk && routeDebugMatches(
            "SCALEPNR_DEBUG_ROUTE_NET", binding.route_name);
        if (debug_trunk)
            std::cerr << std::format("MOVING_OUTPUT source={}/{} site=({},{})/{} branches={} "
                "old_fragments={} anchor=({},{})/DST_{} via=({},{})/SRC_{}\n",
                source->makeName(route_detail::FULL_NAME_LIMIT), port, source->coord.x, source->coord.y, source->pos,
                trunk.branches.size(), first.keep_from, last.tile.x, last.tile.y, last.node,
                fork.from.x, fork.from.y, fork.type == Wire::WIRE_CROSSBAR ? fork.jump : fork.from_node);
        RouteMasksByTile released;
        ReplacementTileVisits visits;
        addRouteNodes(released, std::span(original).first(first.keep_from));
        const auto count_tail = [&](auto &&self, const Trunk &tree, const Branch &branch, size_t end,
                                    const Tile *&previous, ReplacementTileVisits &counts) -> bool
        {
            if (branch.parent_end && !self(self, tree, tree.branches[branch.parent], branch.parent_end, previous, counts))
                return false;
            return countReplacementTileVisits(std::span(route_of(branch)).subspan(
                branch.keep_from, end - branch.keep_from), previous, counts);
        };
        // Count the shared path to a fork by following references, without materializing a path per sink.
        // Called recursively for every retained branch before proving its replacement trunk.
        for (const auto &branch : trunk.branches)
        {
            auto &sibling = branch.ref.net->routes[branch.ref.binding_index];
            if (!samePhysicalSource(binding.from, binding.from_port, sibling.from, sibling.from_port))
                return false;
            const auto route = std::span(route_of(branch));
            ReplacementTileVisits tail;
            const Tile *previous = Device::current().getTile(last.tile.x, last.tile.y);
            if (!count_tail(count_tail, trunk, branch, route.size(), previous, tail))
                return false;
            for (const auto &[tile, count] : tail)
                visits[tile] = std::max(visits[tile], count);
        }

        // Advancing a JUMP or splitting a fork changes the destination,
        // but all those branches still belong to the same moved output.
        auto &work = output_work.try_emplace(sourceRouteKey(source, port), 4 * moving_trace_budget).first->second;
        if (!work)
            return false;
        const size_t work_before = work;
        const auto stop = [&] { return router.routeStageSearchCancelled(); };
        // Keep the whole search inside the enclosing move's time limit.
        // Called by proveReplacementSuffix() and by planReconnections() between output candidates.
        std::vector<FixedDriverTakeoff> takeoffs;
        for (auto *tile : routeTileCandidates(*source, port, true, &last.tile))
        {
            auto pins = routeTileEndpointNodes(*tile, *source, port, true);
            const auto candidates = pins;
            candidates.for_each_set_bit([&](int local)
            {
                if (sourceLocalOwnedByDifferentEndpoint(*tile, local, *source, port, first.ref.net))
                    pins.clearBit(local);
                return false;
            });
            if (pins != NodeMask{})
                takeoffs.push_back({tile, pins});
        }
        auto *target = Device::current().getTile(last.tile.x, last.tile.y);
        if (!target || takeoffs.empty())
            return false;
        // A second trunk can branch from any connected JUMP of the same output.
        std::vector<Start> starts;
        RouteAnchorOffsets arrivals;
        for (const auto &tree : trunks)
        {
            if (&tree == &trunk)
                break;
            const auto &owner = tree.branches.front().ref;
            const auto &root = owner.net->routes[owner.binding_index];
            if (!samePhysicalSource(source, port, root.from, root.from_port))
                continue;
            const auto collect = [&](const std::vector<Wire> &route, const Branch *branch, size_t begin)
            {
                for (size_t i = begin; i < route.size(); ++i)
                {
                    const int dst = routeAnchorDst(route[i]);
                    const auto coord = route[i].to;
                    if (dst >= 0 && arrivals.emplace(std::pair{Device::current().getTile(coord.x, coord.y), dst},
                                                     starts.size()).second)
                        starts.push_back({&tree, branch, i + 1, {coord, CB_NODE_DST, dst}});
                }
            };
            // Index connected anchor nodes and the route vectors that prove them.
            // Called for the common prefix and each untouched suffix of an earlier trunk.
            // Each branch may introduce new JUMPs on different Tiles.
            collect(tree.prefix, nullptr, 0);
            for (const auto &branch : tree.branches)
                collect(route_of(branch), &branch, branch.keep_from);
        }
        bool tree_search_incomplete = false;
        bool fork_search_incomplete = false;
        if (!starts.empty() || backward)
        {
            // Start at the existing fork DST. No sink LOCAL or second Landing is needed.
            BackwardTakeoffStateView projection;
            for (const auto &[coord, nodes] : released)
            {
                auto *tile = Device::current().getTile(coord.x, coord.y);
                if (!tile)
                    return false;
                auto &state = projection.try_emplace(tile, tile->cb).first->second;
                for (auto kind : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
                    RouteEndpoints::terminalMask(state, kind) &= ~nodes[kind];
            }
            for (const auto &[coord, nodes] : reserved)
            {
                auto *tile = Device::current().getTile(coord.x, coord.y);
                auto &state = projection.try_emplace(tile, tile->cb).first->second;
                for (auto kind : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
                    RouteEndpoints::terminalMask(state, kind) |= nodes[kind];
            }
            auto &device = Device::current();
            auto index = router.backwardResolveIndex(last.tile, std::max(device.size_width, device.size_height));
            const BackwardTerminalIngress ingress{target, last.node, -1, {{target, CB_NODE_DST, last.node}}, {}};
            // Transit reads live masks. Expose the projected leases only during this recursive search.
            for (auto &[tile, state] : projection)
                std::swap(tile->cb, state);
            const auto restore = on_return([&]
            {
                for (auto &[tile, state] : projection)
                    std::swap(tile->cb, state);
            });
            // Restore every changed Tile even if a routing timer interrupts the search.
            // Called when the reverse search leaves the projection scope.
            // Projected masks are stored separately for each Tile.
            NodeMask retained_dst;
            retained_dst.setBit(last.node);
            const auto can_reach_tree = [&]
            {
                RouteStartNodes origins;
                origins.reserve(arrivals.size());
                for (const auto &[arrival, offset] : arrivals)
                    origins.emplace_back(arrival.first, arrival.second, CB_NODE_DST);
                const size_t allowance = std::min(work / 4, full_search_states_per_hop);
                size_t left = allowance;
                const bool possible = fastSearchCanReachStart(index, *target, CB_NODE_DST,
                    retained_dst, origins, left, stop);
                work -= allowance - left;
                if (debug_trunk)
                    std::cerr << std::format("MOVING_OUTPUT_TREE possible={} states={}\n",
                                             possible, allowance - left);
                return possible;
            };
            // Reject a disconnected fork before tracing all paths back to an earlier tree.
            // Called by planReconnections() for the second and later trunks on one output.
            // Each potential start has a distinct Tile and DST, so one Crossbar mask cannot represent them.
            if (!starts.empty() && can_reach_tree() && work && !stop())
            {
                const auto nearest = std::ranges::min_element(starts, {}, [&](const Start &start)
                {
                    return routeDistance(start.anchor.tile, last.tile);
                });
                // Aim the reverse search at the nearest connected DST, accepting any eligible branch.
                // Called when proving the second and subsequent trunks of one output.
                RouteEndpoints endpoints;
                const BackwardTakeoffCancel cancel = stop;
                endpoints.search_cancel = &cancel;
                TraceRouteBackward trace;
                trace.docking = &endpoints;
                trace.retained_anchors = &arrivals;
                trace.engine = RouteSearchEngine::moving_trunk;
                // A single tree join must leave work for the output LOCALs.
                trace.max_expansions = std::min(moving_trace_budget, (work + 1) / 2);
                trace.moving_work_left = &work;
                auto result = trace.run(*target, {}, nearest->anchor.tile, index, nullptr, &ingress, {}, nullptr);
                if (result.success && result.completed_from_anchor)
                {
                    const auto &start = starts.at(result.anchor_id);
                    joins.emplace(&trunk, start);
                    auto &path = trunk.prefix;
                    path.push_back(routeFork(start.anchor.tile, CB_NODE_DST, start.anchor.node));
                    path.insert(path.end(), result.fragments.begin(), result.fragments.end());
                }
                else if (result.expansion_limit_reached)
                    tree_search_incomplete = true;
            }
            if (backward && work && trunk.prefix.empty())
            {
                // A retained DST may have no free predecessor even when the driver's
                // Tile offers many exits. Check every mapped output in one reverse pass.
                RouteStartNodes origins;
                for (const auto &[tile, pins] : takeoffs)
                    pins.for_each_set_bit([&](int local)
                    {
                        origins.emplace_back(tile, local, CB_NODE_LOCAL);
                        return false;
                    });
                const size_t allowance = std::min(work, fixed_trace_budget) / 4;
                size_t left = allowance;
                const bool possible = fastSearchCanReachStart(index, *target, CB_NODE_DST,
                    retained_dst, origins, left, stop);
                work -= allowance - left;
                if (debug_trunk)
                    std::cerr << std::format("MOVING_OUTPUT_BACKWARD possible={} states={}\n",
                                             possible, allowance - left);
                if (possible)
                {
                    const bool nearby_fork = std::ranges::any_of(takeoffs, [&](const auto &driver)
                    {
                        return withinSearchWindow(driver.tile->coord, target->coord, ROUTE_DIRECTION_SWITCH_DISTANCE);
                    });
                    // Check whether the reverse trace would immediately switch back to this Takeoff.
                    // Called by planReconnections() for each mapped driver Tile.
                    const size_t forward_share = nearby_fork
                        ? std::min(work / 4, full_search_states_per_hop) : work / 4;
                    size_t forward_work = forward_share;
                    const BackwardTakeoffCancel cancel = stop;
                    for (const auto &[tile, pins] : takeoffs)
                    {
                        if (!forward_work || stop())
                            break;
                        const size_t hops = 10 * fastSearchStep(tile->coord, target->coord);
                        if (searchFreeTakeoffAnchor(*tile, pins, *target, last.node, trunk.prefix,
                                                    forward_work, &cancel, {}, &index, {}, hops, {},
                                                    &fork_search_incomplete, true))
                            break;
                    }
                    work -= forward_share - forward_work;
                    if (debug_trunk)
                        std::cerr << std::format("MOVING_OUTPUT_FORWARD fragments={} states={}\n",
                                                trunk.prefix.size(), forward_share - forward_work);
                    // A state or depth cutoff leaves the fork open for the reverse search.
                    if (trunk.prefix.empty() && (!forward_work || fork_search_incomplete) && work && !stop())
                    {
                        // At a nearby fork Backward immediately repeats the same capped Forward
                        // join. Its failure cannot prove that splitting the tree is safe.
                        if (nearby_fork)
                            return false;
                        auto result = traceBackwardToTakeoff(*target, {}, source->coord, index,
                            {}, stop, nullptr, trace_steps ? &std::cerr : nullptr,
                            std::min(work, moving_trace_budget), {}, RouteSearchEngine::moving_trunk, {}, takeoffs, {},
                            &ingress, {}, nullptr, {}, &work, source->coord);
                        if (result.success)
                            trunk.prefix = std::move(result.fragments);
                    }
                }
            }
        }
        if (!backward && trunk.prefix.empty() && work)
        {
            for (const auto &[tile, pins] : takeoffs)
            {
                const bool found = pins.for_each_set_bit([&](int local)
                {
                    const ReplacementEndpoint start{tile->coord, CB_NODE_LOCAL, local};
                    return proveReplacementSuffix(start, last, binding, released, reserved, {},
                        trunk.prefix, work, stop, std::numeric_limits<size_t>::max(), nullptr, nullptr, visits);
                });
                if (found || !work || stop())
                    break;
            }
        }
        if (debug_trunk)
            std::cerr << std::format("MOVING_OUTPUT_RESULT fragments={} states={} remaining={}\n",
                                     trunk.prefix.size(), work_before - work, work);
        // Either direction can exhaust the paths to this fork. A reverse state
        // limit alone says nothing about a completed forward search.
        if (trunk.prefix.empty() && work && !tree_search_incomplete && !fork_search_incomplete && !stop() &&
            !InputRepairBudget::stopped() && advance_anchor(index_in_plan))
            continue;
        if (trunk.prefix.empty() || stop())
            return false;
        if (trunk.prefix.back().to != last.tile || routeAnchorDst(trunk.prefix.back()) != last.node)
        {
            if (debug_trunk)
                std::cerr << std::format("MOVING_OUTPUT_REJECT wrong_anchor=({},{})/DST_{}\n",
                    trunk.prefix.back().to.x, trunk.prefix.back().to.y, routeAnchorDst(trunk.prefix.back()));
            return false;
        }
        if (trunk.prefix.front().type != Wire::WIRE_FORK)
            prependSourceEndpoint(trunk.prefix, *source, port);
        const Tile *previous = nullptr;
        ReplacementTileVisits head;
        const auto count_head = [&](auto &&self, const Trunk &tree, size_t end) -> bool
        {
            if (auto it = joins.find(&tree); it != joins.end())
            {
                const auto &start = it->second;
                const auto prefix = start.branch ? start.tree->prefix.size() : start.end;
                if (!self(self, *start.tree, prefix))
                    return false;
                if (start.branch && !count_tail(count_tail, *start.tree, *start.branch, start.end, previous, head))
                    return false;
            }
            return countReplacementTileVisits(std::span(tree.prefix).first(end), previous, head);
        };
        // Count the upstream visits of a newly attached trunk, including earlier trunk joins.
        // Called recursively for the path to the selected departure before committing a driver move.
        if (!count_head(count_head, trunk, trunk.prefix.size()))
        {
            if (debug_trunk)
                std::cerr << "MOVING_OUTPUT_REJECT too_many_prefix_visits\n";
            return false;
        }
        for (const auto &[tile, count] : visits)
            if (count + head[tile] > RouteTileVisit::limit)
            {
                if (debug_trunk)
                    std::cerr << std::format("MOVING_OUTPUT_REJECT tile=({},{}) prefix_visits={} "
                                             "retained_visits={} limit={}\n",
                        tile->coord.x, tile->coord.y, head[tile], count, int(RouteTileVisit::limit));
                return false;
            }
        addRouteNodes(reserved, trunk.prefix);
        for (const auto &branch : trunk.branches)
            retained.emplace(branch.ref.net, branch.ref.binding_index);
        ++index_in_plan;
    }
    return true;
}
// Reconnect output forks through earlier branches or a bounded Takeoff, preserving proven suffixes.
// Called by sinkMoving(), driverMoving(), unrouteSourceTree(), checkMovedFork() and checkSplitForkOrder().

void MovedSourceTrunks::install()
{
    std::map<rtl::Net *, std::vector<std::vector<Wire>>> removed;
    for (auto &trunk : trunks)
    {
        for (const auto &branch : trunk.branches)
        {
            auto &net = *branch.ref.net;
            pnr::MovingRollback::changing(&net);
            auto &route = *routeBindingStorage(net.routes[branch.ref.binding_index]);
            if (branch.parent_end && route.front().type == Wire::WIRE_FORK)
                continue;
            removed[&net].emplace_back(route.begin(), route.begin() + branch.keep_from);
            const auto &old = removed[&net].back();
            if (branch.parent_end)
            {
                // Convert a legacy binding only when the new driver placement is committed.
                const Wire fork = forkAfter(old.back());
                route.erase(route.begin(), route.begin() + branch.keep_from - 1);
                route.front() = fork;
                if (route[1].type == Wire::WIRE_ROUTE_EDGE)
                    route[1].owns_from = false;
                if (route[1].type == Wire::WIRE_CROSSBAR && fork.to_node_type == CB_NODE_DST)
                {
                    route[1].shared = false;
                    route[1].owns_dst = false;
                    route[1].pos = ROUTE_POS_FORK;
                }
                continue;
            }
            route.erase(route.begin(), route.begin() + branch.keep_from);
            route.insert(route.begin(), trunk.prefix.begin(), trunk.prefix.end());
            auto &arrival = route[trunk.prefix.size() - 1];
            auto &exit = route[trunk.prefix.size()];
            if (arrival.type == Wire::WIRE_CROSSBAR)
                arrival.owns_anchor = true;
            if (exit.type == Wire::WIRE_CROSSBAR)
                exit.owns_dst = false;
            else if (exit.type == Wire::WIRE_ROUTE_EDGE)
                exit.owns_from = false;
        }
        RouteMasksByTile leases;
        addRouteNodes(leases, trunk.prefix);
        for (const auto &[coord, nodes] : leases)
        {
            auto &tile = *Device::current().getTile(coord.x, coord.y);
            for (auto kind : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
                leasedLocalRouteNodes(tile, kind) |= nodes[kind];
        }
    }
    std::vector<const std::vector<Wire> *> old;
    for (const auto &[net, paths] : removed)
    {
        refreshNetRouteTiles(*net, paths);
        for (const auto &path : paths)
            old.push_back(&path);
    }
    clearRouteLeases(old, true);
}
// Replace the trunk once on its owner and leave existing branch vectors untouched.
// Called by sinkMoving(), driverMoving(), unrouteSourceTree().
// Each branch has a separate route vector and the old trunk may cross several Tiles.

bool canExtendPreemptingTakeoff(RouteDesign &router,
    const std::vector<fpga::RouteCutNode> &cuts, std::span<const fpga::Wire> prefix)
{
    const auto victims = fpga::findNetRouteCutVictims(cuts);
    if (victims.size() != 1 || router.routeStageSearchCancelled())
        return false;
    if (replacePreemptionVictims(victims, cuts, prefix,
        [&] { return router.routeStageSearchCancelled(); }, false, false))
        return true;
    // This prefix may end before it reaches any placement. A movable owner
    // keeps the exit eligible. Only a complete candidate can request a move.
    return !router.routeStageSearchCancelled() && !route_detail::RouteReplacementBudget::exhausted() &&
           preemptedEndpoint(router, victims.front(), cuts) != PreemptedEndpoint::none;
}
// Check a single owner's replacement or eligibility for a later move without relocating it.
// Called by check_continuation() in RouteDesign::sinkMoving().

bool provePreemptionReplacements(RouteDesign &router,
    const std::vector<fpga::RouteCutNode> &cuts, std::span<const Wire> requester,
    bool diagnose)
{
    if (route_detail::RouteReplacementBudget::exhausted())
        return false;
    const auto victims = fpga::findNetRouteCutVictims(cuts);
    return !victims.empty() && (replacePreemptionVictims(victims, cuts, requester,
        [&] { return router.routeStageSearchCancelled(); }, diagnose, false) ||
        movePreemptedEndpoints(router, victims, cuts, requester, true));
}
// Check the existing replacement search without changing the owners or route leases.
// Called by RouteDesign::sinkMoving() and routing regressions 5.6, 8.48 and 7.88.

bool RouteDesign::replacePreemptedRoutes(const RouteTask &task,
    const std::vector<fpga::RouteCutNode> &cuts, std::span<const Wire> requester)
{
    if (cuts.empty())
        return true;
    if (route_detail::RouteReplacementBudget::exhausted())
        return false;
    const auto victims = fpga::findNetRouteCutVictims(cuts);
    const bool trace_requester = routeDebugMatches("SCALEPNR_DEBUG_ROUTE_NET", task.net_name);
    const bool diagnose = watchdog_diagnostics.watchdog_detected || trace_requester;
    if (diagnose)
    {
        std::string nodes;
        for (const auto &cut : cuts)
            nodes += std::format(" ({},{})/{}:{}", cut.tile.x, cut.tile.y,
                                 static_cast<int>(cut.type), cut.node);
        PNR_LOG1("ROUT", "PREEMPTION_REPLACEMENT_BEGIN route='{}' victims={} attempt={} revision={} "
                         "fragments={} cuts={}",
                 task.net_name, victims.size(), active_failure_attempt, fpga::routeMutationRevision(),
                 requester.size(), nodes);
    }

    if (trace_requester)
    {
        RouteMasksByTile claims;
        addRouteNodes(claims, requester);
        std::string nodes;
        for (const auto &[coord, masks] : claims)
            for (auto type : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
                masks[type].for_each_set_bit([&](int node)
                {
                    nodes += std::format(" ({},{})/{}:{}", coord.x, coord.y,
                                         static_cast<int>(type), node);
                    return false;
                });
        // Emit each physical node that the requesting route would reserve.
        // Called by for_each_set_bit() for the selected replacement diagnostic.
        PNR_LOG1("ROUT", "PREEMPTION_REQUESTER_NODES route='{}' attempt={} nodes={}",
                 task.net_name, active_failure_attempt, nodes);
    }
    const bool shared_moving_proof = moving_trunks_stage && victims.size() > 1;
    using Budget = route_detail::RouteReplacementBudget;
    // A placed input set has already reserved its free nodes and has no
    // requester path. Its simultaneous proof shares one placement budget
    // even if only one affected route remains.
    const bool input_proof = moving_trunks_stage && requester.empty();
    const Budget replacement_budget(
        shared_moving_proof ? route_detail::moving_trace_budget : 2 * route_detail::full_search_states_per_hop,
        victims.size() == 1 && !input_proof ? Budget::Limit::cap : Budget::Limit::inherit);
    if (victims.empty() || !replacePreemptionVictims(victims, cuts, requester,
            [&] { return routeStageSearchCancelled(); }, diagnose, /*publish_replacements=*/true,
            /*preserve_transit_tail=*/moving_trunks_stage))
    {
        if (!movePreemptedEndpoints(*this, victims, cuts, requester))
            return false;
        route_stats.preempt_attempts += victims.size();
        route_stats.preempt_success += victims.size();
        fanout_branch_indexes.clear();
        route_changed = true;
        return true;
    }
    for (const auto &victim : victims)
    {
        const auto &binding = victim.net->routes[victim.binding_index];
        rememberPreemptionBlocker(preempted_route_blockers, binding.route_name, task.net_name);
    }
    route_stats.preempt_attempts += victims.size();
    route_stats.preempt_success += victims.size();
    fanout_branch_indexes.clear();
    route_changed = true;
    return true;
}
// Prove replacements for a cut and report the requester's reserved nodes when selected.
// Called by commitHeldRouteReplacement(), driverMoving(), MovingInputLandings::allocate() and replacement regressions.

// Verify every directed Crossbar arc and the resolved physical jump of a compact Takeoff.
// Called by RouteDesign::preemptTakeoff() and continuedTakeoffRoot().
// A compact fragment can carry zero, one or two ordered JOINTs between its input and SRC.
static bool takeoffArcsExist(const Wire &takeoff, fpga::CBNodeNameType from_type)
{
    const auto has_arc = [&](fpga::CBNodeNameType from_type, int from,
                             Coord to, fpga::CBNodeNameType to_type, int node)
    {
        Wire arc;
        arc.from = takeoff.from;
        arc.to = to;
        arc.from_node_type = from_type;
        arc.from_node = from;
        arc.to_node_type = to_type;
        arc.to_node = node;
        return numericRouteEdgeExists(arc);
    };

    int from_node = takeoff.local;
    for (int joint : {takeoff.joint2, takeoff.joint})
    {
        if (joint < 0)
            continue;
        if (!has_arc(from_type, from_node, takeoff.from, fpga::CB_NODE_JOINT, joint))
            return false;
        from_type = fpga::CB_NODE_JOINT;
        from_node = joint;
    }

    return has_arc(from_type, from_node, takeoff.from, fpga::CB_NODE_SRC, takeoff.jump) &&
           has_arc(fpga::CB_NODE_SRC, takeoff.jump, takeoff.to, fpga::CB_NODE_DST, takeoff.dst);
}

// Recover the leased branch DST before any free same-Crossbar wire continuations.
// Called by RouteDesign::preemptTakeoff().
// Each continuation has its own SRC, resolved anchor and directed arcs to validate.
static int continuedTakeoffRoot(const Wire &takeoff, const Tile &tile, std::span<const Wire> requester)
{
    if (requester.empty() || requester.front().pos != ROUTE_POS_FORK || takeoff.from == takeoff.to)
        return -1;
    int dst = requester.front().local;
    for (const auto &wire : requester)
    {
        if (wire.type != Wire::WIRE_CROSSBAR || wire.from != tile.coord || wire.local != dst)
            return -1;
        if (&wire == &takeoff)
            return requester.front().local;
        if (wire.to != tile.coord || wire.dst < 0 || wire.jump < 0 ||
            tile.cb.src_busy.nodes.testBit(wire.jump) || tile.cb.dst_busy.nodes.testBit(wire.dst) ||
            tile.cb.joint_busy.nodes.testBit(wire.joint) || tile.cb.joint_busy.nodes.testBit(wire.joint2) ||
            !takeoffArcsExist(wire, fpga::CB_NODE_DST))
            return -1;
        dst = wire.dst;
    }
    return -1;
}

bool RouteDesign::preemptTakeoff(
    RouteDesign *router, const Wire &takeoff, const RouteTask &task,
    bool allow_complete_victim, std::vector<fpga::RouteCutNode> *released_nodes,
    bool preview_moving_placement, bool preview_traced_anchor,
    std::span<const Wire> requester,
    std::span<rtl::Inst *const> detached_source_cluster,
    std::vector<fpga::RouteCutNode> *planned_cuts)
{
    if (!router || !task.net || !task.from ||
        !router->route_preemption_enabled ||
        router->routeStageSearchCancelled() ||
        takeoff.type != Wire::WIRE_CROSSBAR || takeoff.jump < 0 ||
        takeoff.dst < 0 ||
        (takeoff.pos != ROUTE_POS_SOURCE && takeoff.pos != ROUTE_POS_FORK &&
         takeoff.pos != ROUTE_POS_TRANSIT))
        return false;

    auto &device = fpga::Device::current();
    auto *departure = device.getTile(takeoff.from.x, takeoff.from.y);
    auto *anchor = device.getTile(takeoff.to.x, takeoff.to.y);
    if (!departure || !departure->cb_type || !anchor)
        return false;

    const bool branch_takeoff = takeoff.pos != ROUTE_POS_SOURCE;
    const int root = takeoff.pos == ROUTE_POS_TRANSIT
        ? continuedTakeoffRoot(takeoff, *departure, requester) : takeoff.local;
    if (root < 0)
        return false;
    if (branch_takeoff)
    {
        const auto owners = fpga::findNetOwnersByNode(
            *departure, fpga::CB_NODE_DST, root);
        if (!task.fanout || !std::ranges::any_of(owners, [&](const auto &owner)
            {
                if (!owner.net || owner.binding_index >= owner.net->routes.size())
                    return false;
                auto &binding = owner.net->routes[owner.binding_index];
                const auto *route = fpga::routeBindingStorage(binding);
                if (!route || !rtl::sameRouteSource(binding.from, binding.from_port,
                                                    task.from, task.from_port))
                    return false;
                return fpga::routeUsesNode(*route, *departure,
                                           fpga::CB_NODE_DST, root, false, true);
            }))
            return false;
    }

    else
    {
        if (!(released_nodes && preview_moving_placement) &&
            !route_detail::routeTileEndpointNodes(
                *departure, *task.from, task.from_port, true).testBit(takeoff.local))
            return false;
        if (route_detail::sourceLocalOwnedByDifferentEndpoint(
                *departure, takeoff.local, *task.from, task.from_port, task.net))
            return false;
    }

    if (!takeoffArcsExist(takeoff, branch_takeoff ? fpga::CB_NODE_DST : fpga::CB_NODE_LOCAL))
        return false;

    std::vector<fpga::RouteCutNode> cuts;
    auto add = [&](Tile &tile, fpga::CBNodeNameType type, int node)
    {
        if (node >= 0 && fpga::congestionNodeMask(tile.cb, type).testBit(node))
            cuts.push_back({tile.coord, type, node});
    };

    add(*departure, fpga::CB_NODE_SRC, takeoff.jump);
    add(*departure, fpga::CB_NODE_JOINT, takeoff.joint);
    add(*departure, fpga::CB_NODE_JOINT, takeoff.joint2);
    // The physical first jump includes its anchor, unless it returns to
    // the same branch DST, which belongs to the requesting tree.
    if (!(released_nodes && preview_traced_anchor) &&
        (departure != anchor || !branch_takeoff || takeoff.local != takeoff.dst))
        add(*anchor, fpga::CB_NODE_DST, takeoff.dst);
    const auto &current_route_name = task.net_name;
    const auto &current_source_port = task.from_port;
    auto *current_net = task.net;
    auto *current_source = task.from;
    auto *stats = &router->route_stats;
    const bool validate_only = released_nodes != nullptr;
    auto *tile = departure;
    const bool debug_takeoff =
        routeDebugMatches("SCALEPNR_DEBUG_ROUTE_NET", current_route_name);
    auto reject_takeoff = [&](const char *reason)
    {
        if (debug_takeoff)
        {
            PNR_LOG1(
                "ROUT",
                "routeDesign takeoff reject: current='{}', reason={}, "
                "tile=({},{}), dst={}, src={}, joint={}, joint2={}, "
                "anchor=({},{}):{}",
                current_route_name, reason, takeoff.from.x, takeoff.from.y,
                takeoff.local, takeoff.jump, takeoff.joint, takeoff.joint2,
                takeoff.to.x, takeoff.to.y,
                takeoff.dst);
        }

        return false;
    };

    if (cuts.empty())
    {
        return reject_takeoff("no_busy_cut");
    }

    if (router->moving_trunks_stage && allow_complete_victim && router->canCutRoutes() &&
        router->preemptLocalConstBranch(*departure, cuts,
            requester.empty() ? std::span{&takeoff, 1} : requester, released_nodes, planned_cuts))
        return true;

    if (route_detail::RouteReplacementBudget::exhausted())
        return reject_takeoff("replacement_exhausted");

    std::vector<TakeoffVictim> victims;
    bool cuts_output = false;
    for (const fpga::RouteCutNode &cut : cuts)
    {
        Tile *tile = fpga::Device::current().getTile(cut.tile.x, cut.tile.y);
        if (!tile)
            return reject_takeoff("missing_cut_tile");
        std::vector<fpga::NetRouteRef> all =
            fpga::findNetRouteCutVictims({cut});
        const auto physical_owners =
            fpga::findNetOwnersByNode(*tile, cut.type, cut.node);
        std::vector<fpga::NetRouteRef> transit =
            fpga::findNetRoutesByNode(*tile, cut.type, cut.node, true);
        if (all.empty())
        {
            return reject_takeoff("busy_bit_without_owner");
        }

        for (const fpga::NetRouteRef &ref : all)
        {
            bool is_transit =
                std::any_of(transit.begin(), transit.end(),
                            [&](const fpga::NetRouteRef &entry)
                            {
                                return entry.net == ref.net &&
                                       entry.binding_index == ref.binding_index;
                            });
            const bool owns_node =
                std::any_of(physical_owners.begin(), physical_owners.end(),
                            [&](const auto &owner)
                            { return samePreemptionVictim(owner, ref); });
            const bool output = allow_complete_victim && owns_node &&
                ref.net && ref.binding_index < ref.net->routes.size() &&
                bindingFromTile(ref.net->routes[ref.binding_index], *departure) &&
                preemptedEndpoint(*router, ref, cuts) == PreemptedEndpoint::driver;
            cuts_output |= output;
            if ((!is_transit && owns_node && !output) || !ref.net ||
                ref.binding_index >= ref.net->routes.size() ||
                !ref.net->routeCanBePreempted())
            {
                if (debug_takeoff)
                {
                    PNR_LOG1("ROUT",
                             "routeDesign takeoff rejected owner: "
                             "cut=({},{}):{}:{}, "
                             "net='{}', binding={}, physical={}, transit={}, "
                             "preemptible={}",
                             cut.tile.x, cut.tile.y, static_cast<int>(cut.type),
                             cut.node,
                             ref.net ? ref.net->makeName(1000000) : "<null>",
                             ref.binding_index, owns_node, is_transit,
                             ref.net && ref.net->routeCanBePreempted());
                    if (ref.net && ref.binding_index < ref.net->routes.size())
                    {
                        auto &owner = ref.net->routes[ref.binding_index];
                        PNR_LOG1("ROUT",
                                 "routeDesign takeoff rejected owner "
                                 "endpoints: driver='{}', sink='{}'",
                                 owner.from
                                     ? owner.from->makeName(FULL_NAME_LIMIT)
                                     : "<null>",
                                 owner.to ? owner.to->makeName(FULL_NAME_LIMIT)
                                          : "<null>");
                        if (auto *route = fpga::routeBindingStorage(owner))
                        {
                            for (size_t i = 0; i < route->size(); ++i)
                            {
                                const auto &w = (*route)[i];
                                PNR_LOG1(
                                    "ROUT",
                                    "routeDesign takeoff rejected owner "
                                    "fragment: index={}, "
                                    "type={}, pos={}, from=({},{}), "
                                    "to=({},{}), local={}, src={}, dst={}, "
                                    "joint={}, joint2={}, shared={}, "
                                    "owns_dst={}, owns_anchor={}",
                                    i, static_cast<int>(w.type), w.pos,
                                    w.from.x, w.from.y, w.to.x, w.to.y, w.local,
                                    w.jump, w.dst, w.joint, w.joint2, w.shared,
                                    w.owns_dst, w.owns_anchor);
                            }

                        }

                    }

                }

                return reject_takeoff(!is_transit ? "endpoint_owner"
                                                 : "owner_not_preemptible");
            }

            rtl::NetRouteBinding &binding = ref.net->routes[ref.binding_index];
            // The moved input can still own transit through its new Tile
            // while its old Landing has already been detached.
            const bool detached_input = binding.to == task.from ||
                std::ranges::find(detached_source_cluster, binding.to) !=
                    detached_source_cluster.end();
            const bool protects_sink = bindingToTile(binding, *tile) &&
                (!detached_input || bindingGroundsInTile(binding, *tile));
            if (!binding.from || !binding.to || binding.route_name.empty() ||
                (bindingFromTile(binding, *tile) && !output) ||
                protects_sink ||
                (ref.net == current_net &&
                 binding.route_name == current_route_name) ||
                pnr::preemptionOwnerIsCurrentTree(
                    ref.net == current_net,
                    sourceRouteKey(current_source, current_source_port),
                    sourceRouteKey(binding.from, binding.from_port)) ||
                preemptionOwnerIsProtected(router, *ref.net, binding))
            {
                return reject_takeoff("same_source_or_incomplete_owner");
            }

            bool finished_endpoint =
                router->moving_stage &&
                (movingInstIsFinished(router->move_finished_insts,
                                      binding.from) ||
                 movingInstIsFinished(router->move_finished_insts, binding.to));
            if (!pnr::canPreemptDuringFocusedMove(
                    router->moving_stage,
                    router->moving_focus_inst != nullptr ||
                        router->active_route_request != nullptr || branch_takeoff,
                    router->moving_trunks_stage) ||
                !pnr::canPreemptMovingRoute(router->moving_stage,
                                            finished_endpoint))
            {
                return reject_takeoff("preemption_policy");
            }

            bool duplicate =
                std::any_of(victims.begin(), victims.end(),
                            [&](const TakeoffVictim &old)
                            { return samePreemptionVictim(old, ref); });
            if (!duplicate)
            {
                victims.push_back({ref.net, ref.binding_index});
            }

        }

    }

    if (victims.empty())
    {
        return reject_takeoff("no_victim");
    }

    size_t complete_victims = 0;
    for (const TakeoffVictim &victim : victims)
    {
        rtl::NetRouteBinding &binding =
            victim.net->routes[victim.binding_index];
        if (!fpga::canPreemptNetRouteFromNodes(*victim.net,
                                               victim.binding_index, cuts) &&
            !(cuts_output && preemptedEndpoint(*router, victim, cuts) == PreemptedEndpoint::driver))
        {
            return reject_takeoff("protected_takeoff");
        }

        const std::vector<Wire> *route = fpga::routeBindingStorage(binding);
        complete_victims += route && routeIsComplete(*route) ? 1 : 0;
    }

    if (complete_victims != 0 && !allow_complete_victim)
    {
        return reject_takeoff("complete_victim_deferred");
    }

    const auto released = fpga::previewNetRouteCuts(victims, cuts, !cuts_output);
    if (!std::ranges::all_of(cuts, [&](const auto &cut)
        {
            return std::ranges::any_of(released, [&](const auto &node)
                { return node.tile == cut.tile && node.type == cut.type &&
                         node.node == cut.node; });
        }))
        return reject_takeoff("contested_node_still_owned");
    if (released_nodes)
        *released_nodes = released;

    if (debug_takeoff)
        PNR_LOG1("ROUT",
                 "routeDesign takeoff cut: current='{}', "
                 "tile=({},{}), victims={}, complete={}, scope={}, preview={}",
                 current_route_name, tile->coord.x, tile->coord.y,
                 victims.size(), complete_victims,
                 victims.size() == 1 ? "private_path" : "shared_dependencies",
                 validate_only);
    if (validate_only)
    {
        if (planned_cuts)
            planned_cuts->insert(planned_cuts->end(), cuts.begin(), cuts.end());
        return true;
    }

    if (!router->canCutRoutes())
        return reject_takeoff("no_blocking_repair");

    if (stats)
    {
        stats->preempt_attempts += victims.size();
    }

    std::vector<std::pair<size_t, bool>> before;
    for (const auto &victim : victims)
    {
        const auto *route =
            fpga::routeBindingStorage(victim.net->routes[victim.binding_index]);
        before.emplace_back(route->size(), routeIsComplete(*route));
    }

    const auto requester_route = requester.empty() ? std::span<const Wire>{&takeoff, 1} : requester;
    if (!replacePreemptionVictims(victims, cuts, requester_route,
            [&] { return router->routeStageSearchCancelled(); }, debug_takeoff))
    {
        if (!movePreemptedEndpoints(*router, victims, cuts, requester))
            return reject_takeoff("replacement_route_unproved");
        router->fanout_branch_indexes.clear();
        router->route_changed = true;
        if (stats)
            stats->preempt_success += victims.size();
        return true;
    }
    router->fanout_branch_indexes.clear();
    size_t victim_index = 0;
    for (const TakeoffVictim &victim : victims)
    {
        rtl::NetRouteBinding binding = victim.net->routes[victim.binding_index];
        const auto [route_size_before, route_complete_before] =
            before[victim_index++];
        std::vector<Wire> *remaining =
            fpga::routeBindingStorage(victim.net->routes[victim.binding_index]);
        // Record actual mutations, never speculative cut checks. Stable binding
        // IDs distinguish repeated victims from distinct branches of one
        // signal.
        router->rememberFailureDecision(std::format(
            "CUT kind={} current=\"{}\" victim=\"{}\" route_id={} binding={} "
            "tile=({},{}) dst={} src={} joint={} joint2={} anchor=({},{}):{} "
            "fragments={}->{} was_complete={}",
            branch_takeoff ? "branch_takeoff" : "takeoff", current_route_name,
            binding.route_name, victim.net->routeId(victim.binding_index),
            victim.binding_index, takeoff.from.x, takeoff.from.y, takeoff.local,
            takeoff.jump, takeoff.joint, takeoff.joint2, takeoff.to.x,
            takeoff.to.y, takeoff.dst, route_size_before,
            remaining ? remaining->size() : 0, route_complete_before));
        if (debug_takeoff)
        {
            PNR_LOG1(
                "ROUT",
                "routeDesign takeoff cut binding: current='{}', victim='{}', "
                "binding={}, fragments={}->{}, was_complete={}",
                current_route_name, binding.route_name, victim.binding_index,
                route_size_before, remaining ? remaining->size() : 0,
                route_complete_before);
        }

        if (!current_route_name.empty())
        {
            pnr::rememberPreemptionBlocker(router->preempted_route_blockers,
                                           binding.route_name,
                                           current_route_name);
        }

        if (stats)
        {
            ++stats->preempt_success;
            const size_t route_size_after = remaining ? remaining->size() : 0;
            stats->preempt_removed_fragments +=
                route_size_before > route_size_after
                    ? route_size_before - route_size_after
                    : 0;
            if (route_complete_before)
            {
                ++stats->preempt_complete_victims;
                ++stats->preempt_takeoff_complete_victims;
            }

            else
            {
                ++stats->preempt_partial_victims;
                ++stats->preempt_takeoff_partial_victims;
            }

        }

        if (routeDebugMatches("SCALEPNR_DEBUG_INVALIDATION_NET",
                              binding.route_name))
        {
            PNR_LOG1(
                "ROUT",
                "routeDesign invalidation trace: takeoff cut watched "
                "route='{}', blocker='{}', tile=({},{}), cuts={}, size {}->{}, "
                "complete_before={}",
                binding.route_name, current_route_name, takeoff.from.x,
                takeoff.from.y, cuts.size(), route_size_before,
                remaining ? remaining->size() : 0, route_complete_before);
        }

    }

    for (const fpga::RouteCutNode &cut : cuts)
    {
        Tile *tile = fpga::Device::current().getTile(cut.tile.x, cut.tile.y);
        PNR_ASSERT(
            !fpga::congestionNodeMask(tile->cb, cut.type).testBit(cut.node),
            "takeoff preemption retained contested node {}", cut.node);
    }

    return true;
}

// Check an occupied Takeoff and keep its Const or transit owner connected before accepting it.
// Called by traceFixedConnection(), traceMovingConnectionImpl(), routeFanoutConnection(), sinkMoving(), driverMoving() and Takeoff regressions.

// Return the occupied DST and JOINTs of one exact Landing path.
// Called by RouteDesign::preemptLandingTerminal(), with calls in basic_landing_detour.cpp, fanout_gap_replay.cpp and source_fallback_precedence.cpp.
std::vector<fpga::RouteCutNode>
landingTerminalCuts(Tile &tile, const LandingTerminalPath &entry)
{
    std::vector<fpga::RouteCutNode> cuts;
    const auto add = [&](fpga::CBNodeNameType type, int node)
    {
        if (node >= 0 && fpga::congestionNodeMask(tile.cb, type).testBit(node))
            cuts.push_back({tile.coord, type, node});
    };

    add(fpga::CB_NODE_DST, entry.dst);
    add(fpga::CB_NODE_JOINT, entry.joint);
    add(fpga::CB_NODE_JOINT, entry.joint2);
    for (const auto &edge : entry.edges)
        if (edge.from_node_type != fpga::CB_NODE_DST)
            add(static_cast<fpga::CBNodeNameType>(edge.from_node_type), edge.from_node);
    return cuts;
}
// Collect every occupied node between the incoming JUMP and the free input pin.
// Called by preemptLandingTerminal(), trunkLandingCuts() and traceMovingConnectionImpl().
// Each cut must retain its node type and number for the individual owner lookup.

// Prove a replacement for one Const load from its original root in this CB.
// Called by RouteDesign::preemptLocalConstBranch() and replacePreemptionVictims().
static std::vector<Wire> proveConstCanUseOtherWay(
    Tile &tile, const fpga::NetRouteRef &victim, std::span<const Wire> requester)
{
    // A Const branch is replaceable, but its physical endpoints are not.
    // Different LOCAL roots may supply the same logical constant. Searching
    // from the entire polarity mask could therefore find a valid constant
    // path while silently moving this branch to another physical root.
    // Use that mask only to validate the existing root, then search from
    // that root alone to the original Tile input. Reject a requester that
    // needs the root itself: changing the intervening path cannot free it.
    //
    // The existing branch is still bound while we search. Its own reusable
    // nodes need not block the replacement, but ownership of the same
    // logical constant is not permission to reuse another branch's leases.
    // The requester and packed-input JOINT reservations also constrain
    // the replacement, independently of the constant's polarity.
    //
    // Keep this proof local to the victim. The multi-victim caller must
    // additionally check conflicts with previously reserved replacements.
    // A successful search supplies a candidate, not a committed reroute.
    //
    // The final audit in routeDesign() cannot substitute for this check.
    // It looks up every originally prepared Const task, so it can detect
    // a missing binding or an incomplete route. It does not compare the
    // current physical root with the branch's root before preemption.
    auto &net = *victim.net;
    auto &binding = net.routes[victim.binding_index];
    const auto *route = fpga::routeBindingStorage(binding);
    if (!route || route->size() < 2 || !routeIsComplete(*route) || !binding.to ||
        route->front().from_node_type != fpga::CB_NODE_LOCAL ||
        route->back().type != Wire::WIRE_TILE_PIN ||
        route->back().endpoint().pin_dir != fpga::TILE_PIN_INPUT ||
        std::any_of(route->begin(), std::prev(route->end()), [&](const Wire &edge)
        {
            return edge.type != Wire::WIRE_ROUTE_EDGE ||
                   edge.from != tile.coord || edge.to != tile.coord;
        }) || route->back().from != tile.coord)
        return {};

    const int root = route->front().from_node;
    const int pin = route->back().local;
    const auto &roots = net.distributed_one ? tile.cb_type->constant_one_nodes
                                           : tile.cb_type->constant_zero_nodes;
    if (!roots.testBit(root) ||
        routeUsesNode(requester, tile, fpga::CB_NODE_LOCAL, root, false, false))
        return {};

    const NodeMask reserved = packedInputJointReservations(tile, binding.to,
                                                          binding.to_port);
    NodeMask pins;
    pins.setBit(pin);
    const auto nodes = localSearch(tile, fpga::CB_NODE_LOCAL, NodeMask{0, 1} << root, pins,
        [&](const LocalEndpointNode &node)
        {
            if ((node.type == fpga::CB_NODE_JOINT && reserved.testBit(node.value)) ||
                routeUsesNode(requester, tile, node.type, node.value, false, false))
                return false;
            if (!leasedLocalRouteNodes(tile, node.type).testBit(node.value) &&
                !(node.type == fpga::CB_NODE_LOCAL && tile.isPinNodeLeased(node.value)))
                return true;
            if (!routeUsesNode(*route, tile, node.type, node.value, false, true))
                return false;
            const auto users = fpga::findNetRoutesByNode(tile, node.type, node.value);
            return users.size() == 1 && users.front().net == &net &&
                   users.front().binding_index == victim.binding_index;
        });
    if (nodes.size() < 2)
        return {};

    std::vector<Wire> replacement;
    replacement.reserve(nodes.size());
    for (size_t i = 1; i < nodes.size(); ++i)
    {
        Wire edge;
        edge.type = Wire::WIRE_ROUTE_EDGE;
        edge.from = edge.to = tile.coord;
        edge.from_node_type = nodes[i - 1].type;
        edge.from_node = nodes[i - 1].value;
        edge.to_node_type = nodes[i].type;
        edge.to_node = nodes[i].value;
        replacement.push_back(std::move(edge));
    }

    replacement.push_back(route->back());
    replacement.back().shared = false;
    return replacement;
}

// Release a privately owned local Const branch for a proven endpoint path.
// Called by RouteDesign::preemptLandingTerminal() and RouteDesign::preemptTakeoff().
// Every contested JOINT must belong to the requested local path.
bool RouteDesign::preemptLocalConstBranch(
    Tile &tile, const std::vector<fpga::RouteCutNode> &cuts,
    std::span<const Wire> requester, std::vector<fpga::RouteCutNode> *preview_releases,
    std::vector<fpga::RouteCutNode> *planned_cuts)
{
    // Local Const rerouting can provide only JOINTs on the requester's Tile.
    // Takeoff and Landing often also require a SRC or DST lease.
    if (cuts.empty() || !std::ranges::all_of(cuts, [&](const auto &cut)
        {
            return cut.tile == tile.coord && cut.type == fpga::CB_NODE_JOINT &&
                   routeUsesNode(requester, tile, cut.type, cut.node, false, false);
        }))
        return false;
    const auto victims = fpga::findNetRouteCutVictims(cuts);
    if (victims.size() != 1 || !victims.front().net->distributed_source)
        return false;
    const auto &victim = victims.front();
    const auto *route = fpga::routeBindingStorage(victim.net->routes[victim.binding_index]);
    if (!route || !std::ranges::all_of(cuts, [&](const auto &cut)
        {
            return routeUsesNode(*route, tile, cut.type, cut.node, false, true);
        }))
        return false;

    auto replacement = proveConstCanUseOtherWay(tile, victim, requester);
    if (replacement.empty())
        return false;
    if (preview_releases)
    {
        *preview_releases = cuts;
        if (planned_cuts)
            planned_cuts->insert(planned_cuts->end(), cuts.begin(), cuts.end());
        return true;
    }

    std::vector<ProvedVictimRoute> proved{{victim, {}, {}, 0, std::move(replacement)}};
    publishVictimRoutes(proved);
    ++route_stats.preempt_attempts;
    ++route_stats.preempt_success;
    route_changed = true;
    return true;
}

static bool validLandingEdges(const Tile &tile, int pin, const LandingTerminalPath &path,
                              const NodeMask &reserved)
{
    int type = fpga::CB_NODE_DST;
    int node = path.dst;
    for (const auto &edge : path.edges)
    {
        if (edge.type != Wire::WIRE_ROUTE_EDGE || edge.from != tile.coord || edge.to != tile.coord ||
            edge.from_node_type != type || edge.from_node != node || !numericRouteEdgeExists(edge))
            return false;
        if (type == fpga::CB_NODE_JOINT && reserved.testBit(node))
            return false;
        if (type == fpga::CB_NODE_LOCAL &&
            (node == pin || tile.isPinNodeLeased(node) || tile.input_local_reservations.contains(node)))
            return false;
        type = edge.to_node_type;
        node = edge.to_node;
        if (type != fpga::CB_NODE_JOINT && type != fpga::CB_NODE_LOCAL)
            return false;
    }
    return type == fpga::CB_NODE_LOCAL && node == pin;
}
// Recheck the exact Landing edges and current reservations before cutting an owner.
// Called by RouteDesign::preemptLandingTerminal() for a typed Landing.
// Ordered arcs must be contiguous and valid even when two paths use the same node masks.

LandingTerminalPath RouteDesign::preemptLandingTerminal(
    Tile &tile, int local, NodeMask incoming_dsts, NodeMask unavailable_joints,
    const RouteTask &task, const LandingTerminalPath &required_path,
    std::vector<fpga::RouteCutNode> *preview_releases,
    bool allow_complete_victim, std::span<const Wire> requester,
    const fpga::RouteCutNode *incoming_cut, std::vector<fpga::RouteCutNode> *planned_cuts)
{
    if (!route_preemption_enabled || routeStageSearchCancelled() ||
        (!preview_releases && !canCutRoutes()) ||
        !task.net || !tile.cb_type || local < 0 || local >= CB_MAX_NODES ||
        required_path.dst < 0 || required_path.dst >= CB_MAX_NODES ||
        !incoming_dsts.testBit(required_path.dst))
    {
        return {};
    }

    if (tile.isPinNodeLeased(local) || tile.cb.local_busy.nodes.testBit(local))
        return {};

    const bool debug_landing = routeDebugMatches("SCALEPNR_DEBUG_ROUTE_NET", task.net_name);
    const bool shared_arrival = !incoming_cut && !requester.empty() &&
        requester.front().type == Wire::WIRE_CROSSBAR && requester.front().jump < 0 &&
        requester.front().from == tile.coord && requester.front().to == tile.coord &&
        requester.front().local == required_path.dst &&
        requester.front().pos == ROUTE_POS_FORK && !requester.front().owns_dst &&
        tile.cb.dst_busy.nodes.testBit(required_path.dst) &&
        fpga::allNetOwnersMatch(tile, fpga::CB_NODE_DST, required_path.dst,
            [&](const fpga::NetRouteRef &owner)
            {
                const auto &binding = owner.net->routes[owner.binding_index];
                return rtl::sameRouteSource(task.from, task.from_port,
                                            binding.from, binding.from_port);
            });

    // The caller proved this approach. A different free DST may belong to a
    // disconnected corridor and must not suppress this terminal.
    NodeMask reached_dst;
    reached_dst.setBit(required_path.dst);
    const auto prove_path = [&](const LandingTerminalPath &path)
        {
            if (!sameLandingTerminalPath(path, required_path) ||
                (path.joint >= 0 && unavailable_joints.testBit(path.joint)) ||
                (path.joint2 >= 0 && unavailable_joints.testBit(path.joint2)))
            {
                return false;
            }

            auto cuts = landingTerminalCuts(tile, path);
            if (shared_arrival)
                std::erase_if(cuts, [](const auto &cut) { return cut.type == fpga::CB_NODE_DST; });
            std::vector<fpga::NetRouteRef> anchor_owners;
            std::vector<fpga::NetRouteRef> incoming_owners;
            if (incoming_cut)
            {
                const fpga::RouteCutNode anchor{tile.coord, fpga::CB_NODE_DST, path.dst};
                Wire jump;
                jump.from = incoming_cut->tile;
                jump.to = tile.coord;
                jump.from_node_type = fpga::CB_NODE_SRC;
                jump.to_node_type = fpga::CB_NODE_DST;
                jump.from_node = incoming_cut->node;
                jump.to_node = path.dst;
                if (incoming_cut->type != fpga::CB_NODE_SRC ||
                    !tile.cb.dst_busy.nodes.testBit(path.dst) || !numericRouteEdgeExists(jump))
                    return false;
                anchor_owners = fpga::findNetRouteCutVictims({anchor});
                incoming_owners = fpga::findNetRouteCutVictims({*incoming_cut});
                if (incoming_owners.empty() || !std::ranges::all_of(incoming_owners, [&](const auto &user)
                    {
                        return std::ranges::any_of(anchor_owners, [&](const auto &owner)
                        { return samePreemptionVictim(owner, user); });
                    }))
                    return false;
                cuts.push_back(*incoming_cut);
            }
            if (!incoming_cut && !requester.empty() && allow_complete_victim && active_route_request &&
                preemptLocalConstBranch(tile, cuts, requester, preview_releases, planned_cuts))
                return true;
            if (route_detail::RouteReplacementBudget::exhausted())
                return false;

            // A free or retained arrival can contend solely for internal JOINTs.
            const bool may_replace_landing_here = allow_complete_victim &&
                (shared_arrival || !tile.cb.dst_busy.nodes.testBit(path.dst));
            std::vector<fpga::NetRouteRef> victims;
            bool replaces_landing_here = false;
            for (const fpga::RouteCutNode &cut : cuts)
            {
                // The paired JUMP already resolved both of its node owners.
                std::vector<fpga::NetRouteRef> owners;
                if (incoming_cut && cut.type == fpga::CB_NODE_DST)
                    owners = std::move(anchor_owners);
                else if (incoming_cut && cut.type == fpga::CB_NODE_SRC)
                    owners = std::move(incoming_owners);
                else
                    owners = fpga::findNetRouteCutVictims({cut});
                if (owners.empty())
                {
                    return false;
                }

                for (const fpga::NetRouteRef &owner : owners)
                {
                    if (std::ranges::any_of(victims, [&](const auto &victim)
                        { return samePreemptionVictim(victim, owner); }))
                        continue;
                    if (!owner.net || owner.net->distributed_source ||
                        !owner.net->routeCanBePreempted() ||
                        owner.binding_index >= owner.net->routes.size())
                    {
                        return false;
                    }

                    auto &binding =
                        owner.net->routes[owner.binding_index];
                    const auto *route = fpga::routeBindingStorage(binding);
                    const bool grounds_here = bindingGroundsInTile(binding, tile);
                    if ((!allow_complete_victim && route && routeIsComplete(*route)) ||
                        !binding.from || !binding.to ||
                        binding.route_name.empty() ||
                        preemptionOwnerIsCurrentTree(
                            owner.net == task.net,
                            sourceRouteKey(task.from, task.from_port),
                            sourceRouteKey(binding.from, binding.from_port)) ||
                        preemptionOwnerIsProtected(this, *owner.net, binding) ||
                        (grounds_here && !may_replace_landing_here &&
                         (!allow_complete_victim || preemptedEndpoint(*this, owner, cuts) != PreemptedEndpoint::sink)) ||
                        !canPreemptDuringFocusedMove(
                            moving_stage, moving_focus_inst != nullptr,
                            moving_trunks_stage) ||
                        !canPreemptMovingRoute(
                            moving_stage,
                            movingInstIsFinished(move_finished_insts,
                                                 binding.from) ||
                                movingInstIsFinished(move_finished_insts,
                                                     binding.to)) ||
                        (!fpga::canPreemptNetRouteFromNodes(*owner.net, owner.binding_index, cuts) &&
                         !(allow_complete_victim && grounds_here &&
                           preemptedEndpoint(*this, owner, cuts) == PreemptedEndpoint::sink)))
                    {
                        return false;
                    }

                    replaces_landing_here |= grounds_here;
                    victims.push_back(owner);
                }

            }

            if (victims.empty())
            {
                return false;
            }

            // A cut in the owner's final Crossbar replaces its terminal suffix through the input pin.
            const auto released = fpga::previewNetRouteCuts(victims, cuts, !replaces_landing_here);
            if (!std::ranges::all_of(cuts, [&](const auto &cut)
                {
                    return std::ranges::any_of(released, [&](const auto &node)
                        { return node.tile == cut.tile && node.type == cut.type &&
                                 node.node == cut.node; });
                }))
                return false;
            if (preview_releases)
            {
                if (requester.empty() && !incoming_cut && replaces_landing_here && victims.size() == 1 &&
                    !replacementMayEnterSink(tile, victims.front(), cuts, released) &&
                    preemptedEndpoint(*this, victims.front(), cuts) != PreemptedEndpoint::sink)
                    return false;
                *preview_releases = released;
                if (planned_cuts)
                    planned_cuts->insert(planned_cuts->end(), cuts.begin(), cuts.end());
                return true;
            }

            std::vector<std::pair<size_t, bool>> previous;
            for (const auto &victim : victims)
            {
                const auto *route =
                    fpga::routeBindingStorage(victim.net->routes[victim.binding_index]);
                previous.emplace_back(route->size(), routeIsComplete(*route));
            }

            Wire landing;
            landing.from = landing.to = tile.coord;
            landing.pos = ROUTE_POS_TRANSIT;
            landing.local = path.dst;
            landing.joint = path.joint;
            landing.joint2 = path.joint2;
            Wire endpoint;
            endpoint.type = Wire::WIRE_TILE_PIN;
            endpoint.from = endpoint.to = tile.coord;
            endpoint.local = local;
            const std::array terminal{landing, endpoint};
            const auto requester_route = requester.empty() ? std::span<const Wire>{terminal} : requester;
            if (debug_landing)
                PNR_LOG1("ROUT", "PREEMPTION_LANDING_BEGIN route='{}' tile=({},{}) "
                         "dst={} local={} victims={} cuts={}", task.net_name, tile.coord.x,
                         tile.coord.y, path.dst, local, victims.size(), cuts.size());
            const bool cuts_transit_joint = !replaces_landing_here && !requester.empty() &&
                cuts.size() == 1 && cuts.front().type == CB_NODE_JOINT;
            const bool preserve_transit_tail =
                (moving_trunks_stage && (incoming_cut || (cuts_transit_joint && victims.size() > 1))) ||
                (cuts_transit_joint && victims.size() == 1 &&
                 route_progress_stage == route_detail::MOVING_DESTINATIONS_STAGE_INDEX &&
                 moving_input_cells.contains(movingPlacementTarget(task.to)));
            if (!replacePreemptionVictims(victims, cuts, requester_route,
                    [&] { return routeStageSearchCancelled(); }, debug_landing,
                    /*publish_replacements=*/true, preserve_transit_tail))
            {
                if (!movePreemptedEndpoints(*this, victims, cuts, requester))
                    return false;
                route_stats.preempt_attempts += victims.size();
                route_stats.preempt_success += victims.size();
                fanout_branch_indexes.clear();
                route_changed = true;
                return true;
            }
            fanout_branch_indexes.clear();
            size_t victim_index = 0;
            for (const fpga::NetRouteRef &victim : victims)
            {
                const auto binding = victim.net->routes[victim.binding_index];
                const auto [old_size, complete] = previous[victim_index++];
                auto *after =
                    fpga::routeBindingStorage(victim.net->routes[victim.binding_index]);
                rememberPreemptionBlocker(preempted_route_blockers,
                                          binding.route_name, task.net_name);
                const size_t new_size = after ? after->size() : 0;
                if (old_size > new_size)
                    route_stats.preempt_removed_fragments += old_size - new_size;
                if (complete)
                {
                    ++route_stats.preempt_complete_victims;
                    ++route_stats.preempt_landing_complete_victims;
                }

                else
                {
                    ++route_stats.preempt_partial_victims;
                    ++route_stats.preempt_landing_partial_victims;
                }

            }

            for (const fpga::RouteCutNode &cut : cuts)
            {
                const auto *cut_tile = fpga::Device::current().getTile(cut.tile.x, cut.tile.y);
                PNR_ASSERT(
                    cut_tile && !fpga::congestionNodeMask(cut_tile->cb, cut.type)
                         .testBit(cut.node),
                    "landing retained contested node ({},{}) type={} node={}",
                    tile.coord.x, tile.coord.y, static_cast<int>(cut.type),
                    cut.node);
            }

            route_stats.preempt_attempts += victims.size();
            route_stats.preempt_success += victims.size();
            route_changed = true;
            PNR_LOG1("ROUT",
                     "routeDesign landing released: net='{}', tile=({},{}), "
                     "dst={}, joint={}, joint2={}, local={}, victims={}",
                     task.net_name, tile.coord.x, tile.coord.y, path.dst,
                     path.joint, path.joint2, local, victims.size());
            if (incoming_cut)
                PNR_LOG1("ROUT", "routeDesign landing ingress released: net='{}', "
                    "tile=({},{}) src={} anchor=({},{}) dst={}", task.net_name,
                    incoming_cut->tile.x, incoming_cut->tile.y, incoming_cut->node,
                    tile.coord.x, tile.coord.y, path.dst);
            return true;
        };
    // Apply the same owner checks and replacement proof to either wire representation.
    // Called by preemptLandingTerminal() directly and through landingPreemptionPath().
    if (!required_path.edges.empty())
    {
        if (requester.empty() || !validLandingEdges(tile, local, required_path, unavailable_joints))
            return {};
        return prove_path(required_path) ? required_path : LandingTerminalPath{};
    }
    return landingPreemptionPath(*tile.cb_type, tile.cb, local, reached_dst, unavailable_joints, prove_path);
}
// Validate each occupied Landing owner once and prove its complete replacement before preemption.
// Called by driverMoving(), traceFixedConnection(), traceMovingConnectionImpl(), visitTrunkLanding() and Landing regressions.

} // namespace pnr
#endif
