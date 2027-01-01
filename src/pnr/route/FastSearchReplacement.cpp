#include "RouteEndpoints.h"
#include "Device.h"
#include "RouteHelpers.h"
#include "TraceRouteCommon.h"
#include "RouteSearchBudget.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "Tile.h"
#include "Wire.h"
#include "on_return.h"
#include "FastSearchTree.h"
#include "FastSearchReplacement.h"
#include "ForwardRouteProjection.h"
#include "TraceRouteBackward.h"
#include "TraceRouteForward.h"
#include "RouteSearchStack.h"

#include <absl/container/flat_hash_set.h>

namespace pnr
{
using namespace fpga;

constexpr size_t quick_replacement_depth = 2;
constexpr size_t short_replacement_depth = 12;

// Trace under projected leases, checking remote connectivity only for a possible JUMP.
// Called by visitAllFastReplacementPaths().
static bool visitAllReplacementPaths(ReplacementEndpoint first, ReplacementEndpoint last,
    const rtl::NetRouteBinding &binding, const RouteMasksByTile &released,
    const RouteMasksByTile &claimed, const RouteOvershoot &overshoot, std::vector<Wire> &path,
    RouteSearchBudget &budget, absl::FunctionRef<bool()> cancelled, size_t max_depth,
    ReplacementProofWork *diagnostic_work, ReplacementTileVisits retained_visits,
    std::span<const std::span<const Wire>> shared_detours)
{
    if (cancelled())
        return false;
    // The current cut may affect multiple sinks with exactly the same original prefix.
    // Expose their common detour to this root, checking each shared edge below.
    RouteMasksByTile projected;
    if (!shared_detours.empty())
    {
        projected = claimed;
        for (const auto detour : shared_detours)
            for (const auto &edge : detour)
                projected[edge.to][edge.to_node_type].clearBit(edge.to_node);
    }
    const auto &reserved = shared_detours.empty() ? claimed : projected;
    const size_t prefix = path.size();
    TraceRouteForward forward;
    // Permit only identical directed edges of detours already proved for the very same cut.
    // Called at each Landing and JUMP before continuing the forward search.
    // Each fragment has its own parent, so node masks alone cannot establish identity.
    const auto shares_prefix = [&](size_t begin)
    {
        if (shared_detours.empty())
            return true;
        for (size_t i = begin; i < forward.fragments.size(); ++i)
        {
            const auto &edge = forward.fragments[i];
            const auto entry = claimed.find(edge.to);
            if (entry == claimed.end() || !entry->second[edge.to_node_type].testBit(edge.to_node))
                continue;
            if (std::ranges::none_of(shared_detours, [&](auto detour)
                {
                    return detour.size() > i - prefix && samePhysicalFragment(edge, detour[i - prefix]);
                }))
                return false;
        }
        return true;
    };
    RouteSearchBudget::NodeProbeTimer timer;
    // Keep one timer and counter across every STEP, Crossbar and physical continuation.
    // Called by the projected reverse check, visitAllLocalEndpoints() and stop_transit().
    const auto stopped = [&]
    {
        return !budget.states_left || timer.expired(&budget) || cancelled();
    };
    auto &device = fpga::Device::current();
    auto *first_tile = device.getTile(first.tile.x, first.tile.y);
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
    if (!finish || !finish->cb_type || last.node < 0 || last.node >= CB_MAX_NODES ||
        (last.type != CB_NODE_DST && last.type != CB_NODE_LOCAL))
        return false;
    const auto terminal_reservations = last.type == CB_NODE_LOCAL
        ? fpga::packedInputJointReservations(*finish, binding.to, binding.to_port) : NodeMask{};
    const bool has_tail_visits = !retained_visits.empty();
    const Tile *last_retained_tile = nullptr;
    if (!countReplacementTileVisits(path, last_retained_tile, retained_visits))
        return false;
    // The first recursive frame counts the prefix's last entrance when the route continues there.
    if (last_retained_tile && last_retained_tile->coord == first.tile)
        --retained_visits[last_retained_tile];

    // Read the occupancy that would remain after admitting the complete requester and its replacements.
    // Called for each departure, arrival, and terminal node during visitAllReplacementPaths().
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

    std::map<const Tile *, CBState> projected_states;
    // Keep recursive leases and retained entrances separate from the live route.
    // Called by visitAllFastForward(), finish_local() and accept_join() within this root.
    const auto state_for = [&](Tile &tile) -> CBState &
    {
        auto [entry, fresh] = projected_states.try_emplace(&tile);
        auto &state = entry->second;
        if (fresh)
        {
            state.type = tile.cb_type;
            state.src_busy.nodes = occupied(tile, CB_NODE_SRC);
            state.dst_busy.nodes = occupied(tile, CB_NODE_DST);
            state.joint_busy.nodes = occupied(tile, CB_NODE_JOINT);
            state.local_busy.nodes = occupied(tile, CB_NODE_LOCAL);
            state.last_route_net = RouteTileVisit::active_net;
            if (const auto count = retained_visits.find(&tile); count != retained_visits.end())
                state.route_visits = count->second;
        }
        return state;
    };

    // Check a single typed node under the requester and victim leases.
    // Called by find_arrivals(), check_incoming() and can_follow_jump().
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

    bool disconnected = false;
    // Stop the trace on a proved disconnection or an expired deadline.
    // Called by the reverse checks and the shared Forward trace.
    const auto stop_transit = [&]
    {
        if (diagnostic_work)
            ++diagnostic_work->transit_checks;
        return disconnected || stopped();
    };

    // This projection is fixed for one suffix. Active path leases can remove
    // options from it, so the recursive trace still checks the chosen route.
    NodeMask final_arrivals;
    absl::flat_hash_set<const Tile *> final_departures;
    size_t landing_depth = 0;
    bool arrivals_known = false;
    // The first free DST in depth order gives a lower bound for every off-Tile prefix.
    // Called by visitAllReplacementPaths(), can_follow_jump() and can_finish().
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
        // Test the projected leases before searching for a replacement Landing.
        // Called by visitAllLocalEndpoints() for each predecessor of the destination pin.
        const auto available = [&](const LocalSearchNode &node)
        {
            if (stop_transit())
                return false;
            if (node.type == CB_NODE_DST)
                return !node_occupied(*finish, CB_NODE_DST, node.node);
            return (node.type == CB_NODE_LOCAL && !locals.testBit(node.node)) ||
                   (node.type == CB_NODE_JOINT && !joints.testBit(node.node));
        };
        visitAllLocalEndpoints(*finish, last.node, LocalSearchDirection::input, {CB_NODE_DST, -1},
            available, [&](const LocalNodePath &path)
            {
                if (final_arrivals == NodeMask{})
                    landing_depth = path.size - 2;
                final_arrivals.setBit(path.node.node);
                return SearchStep::stop;
            }, {});
    };
    if (first.tile != last.tile && last.type == CB_NODE_LOCAL)
    {
        find_arrivals();
        if (final_arrivals == NodeMask{})
            return false;
        if (minimum_hops + landing_depth > max_depth)
            return false;
    }

    const bool inverse_available = use_jump_span && device.routingTileNeighbors(*finish).has_value();
    BackwardResolveIndex index;
    index.device = &device;
    bool departures_known = false;
    // Collect the possible final SRC Tiles once under the proposed leases.
    // Called by visitAllReplacementPaths() before a deep trace and by can_finish() near the target.
    // Each arrival can have several predecessors on different Tiles with independent leases.
    const auto find_departures = [&]
    {
        if (departures_known)
            return;
        departures_known = true;
        find_arrivals();
        visitAllDestinationsByAngle(*finish->cb_type, nullptr, first.tile - last.tile, final_arrivals, [&](int dst)
        {
            return TraceRouteBackward{}.visitAllFastBackward(TraceRouteBackward::IncomingJumps{index, *finish, dst,
                first.tile - last.tile, [&](const BackwardResolveSource &source, CrossbarTransit)
                {
                    if (!node_occupied(*source.tile, CB_NODE_SRC, source.src))
                        final_departures.insert(source.tile);
                    return false;
                }, stop_transit});
        }, stop_transit);
    };
    if (inverse_available && first.tile != last.tile && max_depth > quick_replacement_depth)
    {
        find_departures();
        if (final_departures.empty())
            return false;
    }

    using ReverseNode = std::tuple<const Tile *, CBNodeNameType, int>;
    absl::flat_hash_map<ReverseNode, size_t> remaining_hops;
    size_t covered_hops = 0;
    constexpr size_t bound_states = 256;
    // Prove disconnection or compute short JUMP bounds, always under the active forward root.
    // Called by can_follow_jump() at the first available arrival and on expensive STEP passes.
    const auto check_incoming = [&](bool measure_depth)
    {
        // An incomplete reverse check can only defer to the forward search.
        constexpr size_t component_limit = 64;
        constexpr size_t bound_radius = 4;
        const auto before = budget.states_left;
        remaining_hops.clear();
        // A shorter approach to a previously reached node improves its lower bound.
        // Called by visitAllBackwardComponentNodes() for the projected incoming component.
        const auto enter = [&](Tile &tile, CBNodeNameType kind, int value, LandingLinks, size_t hops)
        {
            const ReplacementEndpoint point{tile.coord, kind, value};
            if (stop_transit() || !routeSearchHasStackRoom() || (!measure_depth && point == first) ||
                before - budget.states_left >= bound_states)
                return SearchStep::done;
            if (value < 0 || value >= CB_MAX_NODES ||
                (point != first && point != last && node_occupied(tile, kind, value)))
                return SearchStep::stop;
            auto [pos, fresh] = remaining_hops.try_emplace(ReverseNode{&tile, kind, value}, hops);
            if (!fresh && (!measure_depth || pos->second <= hops))
                return SearchStep::stop;
            pos->second = hops;
            if (!measure_depth && remaining_hops.size() >= component_limit)
                return SearchStep::done;
            if (measure_depth && kind == CB_NODE_SRC)
            {
                if (!budget.consumeState())
                    return SearchStep::done;
                countRouteSearchExpansion(RouteSearchEngine::preemption_replacement);
            }
            return SearchStep::expand;
        };
        // Only JUMPs can connect two Tiles in a replacement between retained fragments.
        // Called by visitAllBackwardComponentNodes() before crossing a Tile boundary.
        const auto follow = [](const LocalSearchNode &from, Coord, CBNodeNameType before, LandingLinks &)
        {
            return from.type == CB_NODE_DST && before == CB_NODE_SRC ? SearchStep::expand : SearchStep::stop;
        };
        const bool interrupted = visitAllBackwardComponentNodes(index, {finish, last.type, last.node},
            LandingLinks::jumps, enter, follow, 0, measure_depth ? bound_radius : SIZE_MAX);
        if (diagnostic_work)
            diagnostic_work->reverse_nodes += remaining_hops.size();
        if (measure_depth && !interrupted && !stopped())
            covered_hops = bound_radius;
        return interrupted;
    };
    bool check_component = inverse_available && first.tile != last.tile && max_depth >= short_replacement_depth;
    bool measured = false;
    // Check whether one or two JUMPs can reach a usable arrival under the projected leases.
    // Called by can_follow_jump() only with complete reverse topology.
    // Each arrival has distinct incoming offsets and each departure has its own SRC lease.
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

    // Check incoming connectivity once an arrival is available, then apply the STEP bounds.
    // Called by visitAllFastForward() before entering a JUMP or building a bridge.
    const auto can_follow_jump = [&](Tile &destination, int dst, size_t available_depth,
                                     bool &cutoff, size_t failed_count)
    {
        const ReplacementEndpoint arrived{destination.coord, CB_NODE_DST, dst};
        if (arrived != last && node_occupied(destination, CB_NODE_DST, dst))
            return false;
        // A retained start with no available JUMP needs no remote component walk.
        if (check_component)
        {
            check_component = false;
            disconnected = !check_incoming(false);
            if (diagnostic_work)
                diagnostic_work->disconnected_target = disconnected;
            if (disconnected)
                return false;
        }
        const size_t min_remaining_jumps = distances.minDistance(arrived.tile);
        if (min_remaining_jumps >= available_depth || landing_depth >= available_depth - min_remaining_jumps)
        {
            cutoff |= min_remaining_jumps != std::numeric_limits<size_t>::max();
            return false;
        }
        const auto jump_depth = available_depth - landing_depth;
        // Small replacement searches also need the four-JUMP bound. Spend at
        // most a quarter of the remaining states measuring it, once per root.
        if (!measured && inverse_available && failed_count >= 256 &&
            budget.states_left >= 4 * bound_states)
        {
            measured = true;
            check_incoming(true);
        }
        if (covered_hops && jump_depth <= covered_hops + 1)
        {
            const auto bound = remaining_hops.find({&destination, CB_NODE_DST, arrived.node});
            if (bound == remaining_hops.end() || bound->second >= jump_depth)
            {
                cutoff = true;
                return false;
            }
        }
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
        return true;
    };

    // Reach the exact input through the common backward LOCAL search under projected occupancy.
    // Called by visitAllFastForward() only on the destination Tile for a LOCAL target.
    const auto finish_local = [&](const LocalSearchNode &at, LocalSearchDepth depth)
    {
        const auto &state = state_for(*finish);
        const auto blocked_joints = state.joint_busy.nodes | terminal_reservations;
        // Allow the reached node and the sink's own packed input reservation.
        // Called by visitAllLocalEndpoints() when checking a projected Landing.
        const auto available = [&](const LocalSearchNode &node)
        {
            if (diagnostic_work)
                ++diagnostic_work->landing_arcs;
            if (stopped())
                return false;
            return (node.type == at.type && node.node == at.node) ||
                   (node.type == CB_NODE_LOCAL && !state.local_busy.nodes.testBit(node.node)) ||
                   (node.type == CB_NODE_JOINT && !blocked_joints.testBit(node.node));
        };
        // Accept only a complete Landing consistent with every previously proved detour.
        // Called by visitAllLocalEndpoints() for each matching path to the reached arrival.
        const auto landing = [&](const LocalNodePath &arc)
        {
            const auto size = forward.fragments.size();
            RouteEndpoints::appendLocalEndpointEdges(arc, LocalSearchDirection::input, forward.fragments);
            if (shares_prefix(size) && combinatorialRouteVisitsValid(forward.fragments))
                return SearchStep::done;
            forward.fragments.resize(size);
            return SearchStep::stop;
        };
        return visitAllLocalEndpoints(*finish, last.node, LocalSearchDirection::input,
                                   {at.type, at.node}, available, landing, depth);
    };

    // A retained DST joins the tail without adding a second entrance for the same Tile.
    // Called by visitAllFastForward() at the exact DST.
    const TakeoffPathAccept accept_join = [&](std::span<const Wire> route)
    {
        if (has_tail_visits && state_for(*finish).route_visits >= RouteTileVisit::limit &&
            (route.empty() || route.back().from != last.tile))
            return false;
        return combinatorialRouteVisitsValid(forward.fragments);
    };

    RouteEndpoints endpoint;
    Tile *targets[] = {finish};
    endpoint.terminal_tiles = targets;
    const ForwardRouteProjection projection{budget, distances,
        std::max(quick_replacement_depth, minimum_hops + landing_depth),
        state_for, can_follow_jump, shares_prefix, finish_local, stop_transit, diagnostic_work};
    forward.projection = &projection;
    forward.docking = &endpoint;
    forward.engine = RouteSearchEngine::preemption_replacement;
    forward.max_expansions = budget.states_left;
    forward.max_hops = max_depth;
    forward.overshoot = overshoot;
    if (last.type == CB_NODE_DST)
    {
        forward.join_tile = finish;
        forward.join_dst = last.node;
        forward.accept_join = &accept_join;
    }

    bool accepted = false;
    forward.fragments.swap(path);
    // Recover the caller's retained prefix if the search fails or unwinds on timeout.
    // Called on exit from visitAllReplacementPaths().
    const on_return restore_prefix([&]
    {
        if (!accepted)
            forward.fragments.resize(prefix);
        forward.fragments.swap(path);
    });
    accepted = forward.visitForward(first_tile, first.type, first.node, last.tile, prefix);
    return accepted;
}

// Start a replacement search with a fresh deadline and charge the caller for the states used.
// Called by replacePreemptionVictims(), proveTransitReturn(), MovedSourceTrunks::planReconnections() and checkReplacementDeadline().
bool visitAllFastReplacementPaths(ReplacementEndpoint first, ReplacementEndpoint last,
    const rtl::NetRouteBinding &binding, const RouteMasksByTile &released,
    const RouteMasksByTile &reserved, const RouteOvershoot &overshoot, std::vector<Wire> &path,
    size_t &work_left, absl::FunctionRef<bool()> cancelled, size_t max_depth,
    ReplacementProofWork *diagnostic_work, ReplacementTileVisits retained_visits,
    std::span<const std::span<const Wire>> shared_detours)
{
    const auto allowance = std::min(work_left, RouteSearchBudget::default_state_limit);
    RouteSearchBudget budget("fastSearchReplacement", allowance);
    RouteSearchBudget::enterSearch(&budget);
    // Charge every exit and identify the displaced connection even during timeout unwinding.
    // Called when visitAllFastReplacementPaths() leaves scope.
    const on_return charge([&]
    {
        const auto used = allowance - budget.states_left;
        work_left -= used;
        if (RouteSearchBudget::timedOut(&budget))
            std::fprintf(stderr, "REPLACEMENT_TIMEOUT owner='%s' start=(%d,%d)/%d:%d target=(%d,%d)/%d:%d "
                         "states=%zu limit=%zu\n", binding.route_name.c_str(),
                         first.tile.x, first.tile.y, int(first.type), first.node,
                         last.tile.x, last.tile.y, int(last.type), last.node, used, allowance);
    });
    const bool joined = allowance && visitAllReplacementPaths(first, last, binding, released, reserved,
        overshoot, path, budget, cancelled, max_depth, diagnostic_work, std::move(retained_visits), shared_detours);
    return !RouteSearchBudget::expired(&budget) && joined;
}

} // namespace pnr
