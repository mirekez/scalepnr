#include "RouteFanouts.h"
#include "RouteDesign.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "RouteEndpoints.h"
#include "LocalSearch.h"
#include "FastSearch.h"
#include "RouteDiagnostic.h"
#include "RoutePreemption.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "RouteSource.h"
#include "Tech.h"
#include "TraceRouteForward.h"
#include "Wire.h"

#include <absl/container/flat_hash_set.h>
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <unordered_map>

using namespace pnr;
using namespace pnr::route_detail;
using technology::Tech;

namespace pnr::route_detail
{

// Collect complete route bindings leaving this physical source port.
// Called by completeFanoutSeedBindings().
// Bindings across different nets can refer to the same physical driver port.
std::vector<SourceRouteBinding> completeSourceBindings(rtl::Inst &inst,
                                                       const std::string &port)
{
    std::vector<SourceRouteBinding> result;
    rtl::Module *module = parentModule(inst);
    if (!module)
    {
        return result;
    }

    // Fanout routes branch from the physical source pin tree, even when RTL
    // split it into several Net objects.
    for (auto &net_ref : module->nets)
    {
        rtl::Net &net = net_ref;
        for (rtl::NetRouteBinding &binding : net.routes)
        {
            if (!samePhysicalSource(binding.from, binding.from_port, &inst,
                                    port) ||
                !bindingHasRoutedSourceExit(binding))
            {
                continue;
            }

            result.push_back(SourceRouteBinding{&net, &binding});
        }

    }

    return result;
}

// Collect usable Fanout seeds, including the trunk feeding a generated passthrough.
// Called by completeIndexedFanoutSeedBindings(), fanoutBranchStarts(), hasCompleteFanoutSeedBinding() and hasOtherCompleteSourceBinding().
std::vector<SourceRouteBinding>
completeFanoutSeedBindings(rtl::Inst &inst, const std::string &port,
                           rtl::Inst **seed_inst = nullptr,
                           std::string *seed_port = nullptr)
{
    // Fanout mode may branch from the routed trunk feeding a generated source
    // passthrough.
    std::vector<SourceRouteBinding> bindings =
        completeSourceBindings(inst, port);
    if (!bindings.empty())
    {
        if (seed_inst)
        {
            *seed_inst = bindings.front().binding->from;
        }

        if (seed_port)
        {
            *seed_port = bindings.front().binding->from_port;
        }

        return bindings;
    }

    rtl::Inst *upstream_inst = nullptr;
    std::string upstream_port;
    if (!passthroughInputSourceEndpoint(inst, upstream_inst, upstream_port) ||
        !upstream_inst)
    {
        return bindings;
    }

    bindings = completeSourceBindings(*upstream_inst, upstream_port);
    if (!bindings.empty())
    {
        if (seed_inst)
        {
            *seed_inst = upstream_inst;
        }

        if (seed_port)
        {
            *seed_port = upstream_port;
        }

        return bindings;
    }

    rtl::Module *module = parentModule(inst);
    if (!module)
    {
        return bindings;
    }

    for (auto &net_ref : module->nets)
    {
        rtl::Net &net = net_ref;
        for (rtl::NetRouteBinding &binding : net.routes)
        {
            if (!binding.from || binding.from == &inst ||
                binding.from_port != port ||
                !bindingHasRoutedSourceExit(binding))
            {
                continue;
            }

            rtl::Inst *sibling_upstream = nullptr;
            std::string sibling_port;
            if (!passthroughInputSourceEndpoint(*binding.from, sibling_upstream,
                                                sibling_port) ||
                sibling_upstream != upstream_inst ||
                sibling_port != upstream_port)
            {
                continue;
            }

            bindings.push_back(SourceRouteBinding{&net, &binding});
        }

    }

    if (!bindings.empty())
    {
        if (seed_inst)
        {
            *seed_inst = bindings.front().binding
                             ? bindings.front().binding->from
                             : nullptr;
        }

        if (seed_port)
        {
            *seed_port = bindings.front().binding
                             ? bindings.front().binding->from_port
                             : std::string{};
        }

    }

    return bindings;
}

// Check whether a sibling binding can supply a complete Fanout seed.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// A seed is usable only after comparing its binding identity with the excluded route.
bool hasOtherCompleteSourceBinding(rtl::Inst &inst, const std::string &port,
                                   const rtl::NetRouteBinding *current)
{
    // A route cannot serve as its own fanout seed while Moving detaches its
    // sink.
    for (const SourceRouteBinding &source :
         completeFanoutSeedBindings(inst, port))
    {
        if (source.binding && source.binding != current)
        {
            return true;
        }

    }

    return false;
}

// Test whether this source has any complete binding from which to branch.
// Called by RouteDesign::sourceTreeHasCompleteExit().
bool hasCompleteFanoutSeedBinding(rtl::Inst &inst, const std::string &port)
{
    return !completeFanoutSeedBindings(inst, port).empty();
}

// Find complete Fanout seeds through the router's physical source index.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeFanoutConnection() and traceMovingConnection().
std::vector<SourceRouteBinding> completeIndexedFanoutSeedBindings(
    RouteDesign &router, rtl::Inst &inst, const std::string &port,
    rtl::Inst **seed_inst, std::string *seed_port,
    size_t max_results)
{
    std::vector<SourceRouteBinding> result;
    auto indexed = router.source_route_nets.find(sourceRouteKey(&inst, port));
    if (indexed != router.source_route_nets.end())
    {
        for (rtl::Net *net : indexed->second)
        {
            if (!net)
            {
                continue;
            }

            for (rtl::NetRouteBinding &binding : net->routes)
            {
                if (samePhysicalSource(binding.from, binding.from_port, &inst,
                                       port) &&
                    bindingHasRoutedSourceExit(binding))
                {
                    result.push_back(SourceRouteBinding{net, &binding});
                    if (max_results != 0 && result.size() >= max_results)
                    {
                        break;
                    }

                }

            }

            if (max_results != 0 && result.size() >= max_results)
            {
                break;
            }

        }

    }

    if (!result.empty())
    {
        if (seed_inst)
        {
            *seed_inst = result.front().binding->from;
        }

        if (seed_port)
        {
            *seed_port = result.front().binding->from_port;
        }

        return result;
    }

    if (indexed != router.source_route_nets.end())
    {
        return result;
    }

    // Legacy bindings without an index entry still receive the exhaustive
    // lookup.
    return completeFanoutSeedBindings(inst, port, seed_inst, seed_port);
}

// Count the free exits that can fork from this Tile's connected DST.
// Called by RouteDesign::routeFanoutConnection() and fanoutBranchStarts().
// Exits from the same DST can have different bridge and SRC lease states.
int countAvailableForkExits(Tile &tile, int dst_node, bool exact_count = true)
{
    if (!tile.cb_type || !tile.cb.dst_busy.nodes.testBit(dst_node))
        return 0;

    const auto count_sources = [&](const NodeMask &sources)
    {
        int count = 0;
        sources.for_each_set_bit([&](int src)
        {
            if (tile.cb_type->dst_by_src.get(src).empty())
                return false;
            ++count;
            return !exact_count && pnr::fanoutBranchIsPreferred(count);
        });
        return count;
    };
    // Count each physically resolved free SRC once.
    // Called for direct exits and, when there are none, for internal transit.
    // Each SRC needs its own physical-link check before it contributes to the count.
    const int direct = count_sources(tile.cb_type->dst_src.get(dst_node).nodes &
                                     ~tile.cb.src_busy.nodes);
    return direct ? direct : count_sources(pnr::freeTransitSources(tile, dst_node));
}

struct FanoutBranchStart
{
    Tile *tile = nullptr;
    int dst_node = -1;
    std::string dst_wire;
};

// Select candidate branch points on the already connected source tree.
// No in-tree callers.
std::vector<FanoutBranchStart> fanoutBranchStarts(rtl::Inst &inst,
                                                  const std::string &port)
{
    // Reuse concrete destination nodes from an existing source tree for fanout
    // trial routing.
    std::vector<FanoutBranchStart> branches;
    std::vector<FanoutBranchStart> fallbacks;
    for (const SourceRouteBinding &source_binding :
         completeFanoutSeedBindings(inst, port))
    {
        if (!source_binding.binding || !source_binding.binding->owner ||
            source_binding.binding->route_index >=
                source_binding.binding->owner->wires.size())
        {
            continue;
        }

        const std::vector<Wire> &route =
            source_binding.binding->owner
                ->wires[source_binding.binding->route_index];
        for (const Wire &fragment : route)
        {
            if (fragment.type != Wire::WIRE_CROSSBAR || fragment.jump < 0)
            {
                continue;
            }

            Tile *from_tile = fpga::Device::current().getTile(fragment.from.x,
                                                              fragment.from.y);
            if (!from_tile || !from_tile->cb_type)
            {
                continue;
            }

            fpga::TileJumpTarget target;
            if (fragment.dst >= 0)
            {
                target.tile = fpga::Device::current().getTile(fragment.to.x,
                                                              fragment.to.y);
                target.dst_node = fragment.dst;
                target.dst_wire = fragment.dst_wire_name;
            }

            else
            {
                int route_jump = fragment.route_jump >= 0 ? fragment.route_jump
                                                          : fragment.jump;
                target =
                    fpga::Device::current().resolveJump(*from_tile, route_jump);
            }

            if (!target.tile || !target.tile->cb_type || target.dst_node < 0)
            {
                continue;
            }

            FanoutBranchStart candidate{target.tile, target.dst_node,
                                        target.dst_wire};
            int free_exits = countAvailableForkExits(
                *target.tile, target.dst_node);
            if (!pnr::fanoutBranchIsUsableFallback(free_exits))
            {
                continue;
            }

            bool duplicate =
                std::any_of(branches.begin(), branches.end(),
                            [&](const FanoutBranchStart &branch)
                            {
                                return branch.tile == target.tile &&
                                       branch.dst_node == target.dst_node &&
                                       branch.dst_wire == target.dst_wire;
                            });
            if (pnr::fanoutBranchIsPreferred(free_exits) && !duplicate)
            {
                branches.push_back(candidate);
            }

            bool duplicate_fallback =
                std::any_of(fallbacks.begin(), fallbacks.end(),
                            [&](const FanoutBranchStart &branch)
                            {
                                return branch.tile == target.tile &&
                                       branch.dst_node == target.dst_node &&
                                       branch.dst_wire == target.dst_wire;
                            });
            if (!duplicate_fallback)
            {
                fallbacks.push_back(std::move(candidate));
            }

        }

    }

    if (branches.empty())
    {
        branches = std::move(fallbacks);
    }

    return branches;
}

// Release the previous Fanout branch so another branch point can be tried.
// Called by RouteDesign::routeFanoutConnection().
bool rotateFanoutBranch(RouteDesign::RouteTask &task,
                        std::vector<Wire> *existing_route)
{
    if (!task.fanout || !existing_route || existing_route->empty())
    {
        return false;
    }

    // Remove both the private suffix and its shared-prefix replica. The shared
    // fragments do not own leases, but retaining them causes duplicate
    // rotation.
    bool removed = false;
    if (task.net && task.to)
    {
        size_t owner_route_index = findRouteIndex(*task.to, existing_route);
        size_t binding_index =
            owner_route_index != std::numeric_limits<size_t>::max()
                ? findNetRouteBindingIndex(*task.net, *task.to,
                                           owner_route_index)
                : std::numeric_limits<size_t>::max();
        removed = binding_index != std::numeric_limits<size_t>::max() &&
                  fpga::discardNetBranch(*task.net, binding_index);
    }

    if (removed)
    {
        task.search.clear();
        pnr::consumeFanoutBranch(task.attempt, task.fanout_branch_offset,
                                 task.fanout_branch_attempt);
    }

    return removed;
}

constexpr unsigned fanout_branch_retry_limit = 4;

static bool freeFanoutGroundingDisconnected(RouteDesign &router, Tile &sink,
                                             const NodeMask &pins, const RouteStartNodes &starts,
                                             size_t &work_left)
{
    auto &fabric = Device::current();
    auto index = router.backwardResolveIndex(sink.coord, std::max(fabric.size_width, fabric.size_height));
    RouteEndpoints::prepareBackwardTrace(index);
    const auto &topology = index.shared_cache ? index.shared_cache->trace : index.trace;
    if (!topology.complete_local_topology)
        return false;

    using Node = std::tuple<Tile *, int, CBNodeNameType>;
    const absl::flat_hash_set<Node> origins(starts.begin(), starts.end());
    RoutePlacementBounds corridor{sink.coord, sink.coord};
    bool retained_return = false;
    for (const auto &[tile, node, type] : starts)
    {
        const auto at = tile->coord;
        corridor.minimum.x = std::min(corridor.minimum.x, at.x);
        corridor.minimum.y = std::min(corridor.minimum.y, at.y);
        corridor.maximum.x = std::max(corridor.maximum.x, at.x);
        corridor.maximum.y = std::max(corridor.maximum.y, at.y);
        retained_return |= tile == &sink && type == CB_NODE_DST;
    }
    const int overshoot = retained_return ? held_route_overshoot_tiles : route_overshoot_tiles;
    corridor.minimum = corridor.minimum - Coord{overshoot, overshoot};
    corridor.maximum = corridor.maximum + Coord{overshoot, overshoot};
    absl::flat_hash_set<Node> visited;
    const size_t limit = std::min(work_left, full_search_states_per_hop);
    RouteSearchBudget budget{"fanoutFreeGroundingComponent"};
    const auto reaches_start = [&](const auto &self, Tile &tile, int node, CBNodeNameType type) -> bool
    {
        if (!tile.cb_type || node < 0 || node >= CB_MAX_NODES)
            return false;
        const Node key{&tile, node, type};
        if (origins.contains(key))
            return true;
        if (fpga::congestionNodeMask(tile.cb, type).testBit(node) ||
            (type == CB_NODE_LOCAL && tile.isPinNodeLeased(node)) || visited.contains(key))
            return false;
        if (visited.size() >= limit || router.routeStageSearchCancelled() ||
            !routeSearchHasStackRoom() || !RouteSearchBudget::enterSearch(&budget))
            return true;

        visited.insert(key);
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        if (CrossbarTraversal::predecessors(*tile.cb_type, type, node,
            [&](CBNodeNameType predecessor, int input) { return self(self, tile, input, predecessor); }))
            return true;
        bool reached = false;
        visitBackwardPhysicalSources(index, tile.coord, type, node,
            [&](Coord at, CBNodeNameType predecessor, int input)
            {
                if (reached)
                    return;
                // A dedicated LOCAL can move the start of a backward return to another Crossbar.
                if (retained_return && predecessor == CB_NODE_LOCAL && at != tile.coord)
                {
                    reached = true;
                    return;
                }
                if (!corridor.contains(at) || jumpOvershootsTarget(at, tile.coord, sink.coord, overshoot))
                    return;
                if (auto *before = fabric.getTile(at.x, at.y))
                    reached = self(self, *before, input, predecessor);
            });
        return reached;
    };
    // Walk free predecessors in the widest corridor available to the fixed branch searches.
    // Called for each mapped sink LOCAL and recursively for each predecessor.

    const bool connected_or_unknown = pins.for_each_set_bit(
        [&](int pin) { return reaches_start(reaches_start, sink, pin, CB_NODE_LOCAL); });
    work_left -= visited.size();
    return !connected_or_unknown && !router.routeStageSearchCancelled() && !RouteSearchBudget::expired(&budget);
}
// Prove that the current Fanout starts cannot reach a free sink input within their routing bounds.
// Called by RouteDesign::routeFanoutConnection() before sharing work across branches.

} // namespace pnr::route_detail

// Keep one trunk task per physical driver and defer its siblings to Fanouts.
// Used in routing_puzzle.cpp.
void RouteDesign::scheduleOneSeedPerSource(
    std::vector<RouteTask> &tasks, std::vector<RouteTask> &generic_tasks,
    std::vector<RouteTask> &fanout_tasks)
{
    // Preserve one physical source-port trunk and defer every sibling to the
    // branch-building stage, including distributed constant-source routes.
    scheduleOneSeedPerSourcePort(
        tasks, generic_tasks, fanout_tasks, [](const RouteTask &task)
        { return sourceRouteKey(task.from, task.from_port); },
        [](std::vector<RouteTask> &queue, const RouteTask &task)
        { appendUniqueRouteTask(queue, task); });
}

// Route one Fanout and complete repairs for any displaced bindings.
// Called by RouteDesign::routeNetTaskImpl(), with calls in 2.2_trace_forward.cpp, 6.1_close_nearby_gap.cpp,
// 7.0_moving_destination_find_branch.cpp, 8.2_moving_source_fix_inputs.cpp, arena_test.cpp,
// fanout_docking_owner.cpp, fanout_numeric_seed.cpp and moving_test.cpp.
bool RouteDesign::routeFanoutTask(RouteTask &task, int depth, MovingForwardProbe probe)
{
    ActiveRouteRequest repair(*this, task, moving_stage || moving_trunks_stage);
    return repair.finish(routeFanoutConnection(task, depth, probe));
}

// Trace a Fanout from a source-connected branch to its placed sink.
// Called by RouteDesign::routeFanoutTask().
bool RouteDesign::routeFanoutConnection(RouteTask &task, int depth, MovingForwardProbe probe)
{
    TaskCongestionDiagnostic diagnostic(*this, task, "routeFanoutTask");
    PNR_ASSERT(task.from && task.to,
               "routeFanoutTask got null endpoint for net '{}'", task.net_name);
    if (!task.net)
    {
        return routeNetTask(task, depth, probe);
    }

    ++route_stats.task_attempts;
    static int fanout_debug_task_lines = 0;
    if (std::getenv("SCALEPNR_DEBUG_FANOUT_TASKS") &&
        fanout_debug_task_lines < 200)
    {
        ++fanout_debug_task_lines;
        PNR_LOG1(
            "ROUT",
            "routeFanoutTask debug task[{}]: net='{}', from='{}' type='{}' "
            "port='{}' tile=({},{})/{}, to='{}' type='{}' port='{}' "
            "tile=({},{})/{}, attempt={}, routes={}",
            fanout_debug_task_lines, task.net_name,
            task.from ? task.from->makeName(FULL_NAME_LIMIT) : std::string{},
            task.from && task.from->cell_ref.peer ? task.from->cell_ref->type
                                                  : std::string{},
            task.from_port,
            task.from && task.from->tile.peer ? task.from->tile->coord.x : -1,
            task.from && task.from->tile.peer ? task.from->tile->coord.y : -1,
            task.from ? task.from->pos : -1,
            task.to ? task.to->makeName(FULL_NAME_LIMIT) : std::string{},
            task.to && task.to->cell_ref.peer ? task.to->cell_ref->type
                                              : std::string{},
            task.to_port,
            task.to && task.to->tile.peer ? task.to->tile->coord.x : -1,
            task.to && task.to->tile.peer ? task.to->tile->coord.y : -1,
            task.to ? task.to->pos : -1, task.attempt,
            task.net ? task.net->routes.size() : 0);
    }

    PNR_LOG3_(
        "ROUT", depth,
        "routeFanoutTask, net: '{}', from: '{}' port '{}', to: '{}' port '{}'",
        task.net_name, task.from->makeName(), task.from_port,
        task.to->makeName(), task.to_port);
    const bool debug_fanout_route =
        routeDebugMatches("SCALEPNR_DEBUG_FANOUT_NET", task.net_name) ||
        (std::getenv("SCALEPNR_DEBUG_FANOUT_TASKS") &&
         fanout_debug_task_lines <= 8);
    const bool profile_fanout = routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name);
    // Coarse Moving progress must not turn every repair into a per-state
    // ownership dump. Explicit net/task tracing retains the detailed arena log.
    const bool debug_fanout_net =
        debug_fanout_route ||
        (moving_stage && envFlagEnabled("SCALEPNR_ROUTE_MOVE_DETAIL"));

    rtl::NetRouteBinding *existing_binding =
        findNetRouteBinding(*task.net, *task.from, *task.to, task.from_port,
                            task.to_port, task.net_name);
    std::vector<Wire> *existing_route =
        existing_binding ? fpga::routeBindingStorage(*existing_binding) : nullptr;
    if (existing_route && routeIsComplete(*existing_route))
    {
        task.search.clear();
        if (task.net)
        {
            size_t route_index = findRouteIndex(*task.to, existing_route);
            if (route_index != std::numeric_limits<size_t>::max())
            {
                size_t binding_index = fpga::attachNetRoute(
                    *task.net, *task.to, route_index, task.from, task.to,
                    task.from_port, task.to_port, task.net_name);
                fpga::registerNetRouteTiles(*task.net, *existing_route,
                                            binding_index);
            }

        }

        ++route_stats.already_complete;
        return true;
    }

    // Moving traces a replacement suffix without consuming its retained tree.
    // The legacy Fanout backstep below may pop a sole takeoff on failure; that
    // is not a legal way to reject a recursive Moving connection attempt.
    if (moving_stage || moving_trunks_stage || !moving_input_cells.empty())
        return traceMovingConnection(*this, task, true, probe);
    if (route_recursion_budget <= 0)
    {
        return false;
    }

    bool route_complete = false;
    if (!existing_route || existing_route->empty())
        task.search.clear();
    // A shared-only route without a suspended search is a stale replica. With
    // live search levels it is the branch root reached by popping the last
    // private child, and must try its remaining alternatives before rotation.
    if (task.fanout && existing_route && !existing_route->empty() &&
        !routeIsComplete(*existing_route) &&
        routeStartsWithSharedPrefix(existing_route) &&
        routeUnsharedCrossbarFragments(existing_route) == 0 &&
        task.search.levels.empty())
    {
        size_t owner_route_index = findRouteIndex(*task.to, existing_route);
        size_t binding_index =
            task.net && owner_route_index != std::numeric_limits<size_t>::max()
                ? findNetRouteBindingIndex(*task.net, *task.to,
                                           owner_route_index)
                : std::numeric_limits<size_t>::max();
        bool discarded = task.net &&
                         binding_index != std::numeric_limits<size_t>::max() &&
                         fpga::discardNetBranch(*task.net, binding_index);
        if (!discarded)
            return false;
        route_changed = true;
        pnr::cleanFanoutSharedPrefix(task.fanout_branch_attempt);
        if (debug_fanout_net)
        {
            PNR_LOG1(
                "ROUT",
                "routeFanoutTask debug cleaned shared-only fanout prefix "
                "without rotating again: net='{}', next_offset={}",
                task.net_name, task.fanout_branch_offset);
        }

        // Cleanup is not search exhaustion. A complete-route caller cannot
        // yield here: it must try the surviving tree before reporting a routing
        // failure.
        if (!complete_routes_only)
        {
            --route_recursion_budget;
            return false;
        }

        existing_binding =
            findNetRouteBinding(*task.net, *task.from, *task.to, task.from_port,
                                task.to_port, task.net_name);
        existing_route =
            existing_binding ? fpga::routeBindingStorage(*existing_binding) : nullptr;
    }

    // A task can inherit the Fanout role when a sibling finishes. Keep an
    // owned trunk prefix even if extending it fails. Rotation and backsteps
    // below are for a branch that borrows its prefix from the source tree.
    const bool protect_trunk = inFanoutRoutingStage() && existing_route &&
                               !routeStartsWithSharedPrefix(existing_route);

    // Incremental calls yield after a private hop is removed. Completion-only
    // callers must resume the parent here, not report that yield as failure.
    while (existing_route && !existing_route->empty())
    {
        if (routeStageSearchCancelled())
            return false;
        ++route_stats.continuation_attempts;
        if (!protect_trunk && task.fanout_branch_attempt >= fanout_branch_retry_limit)
        {
            bool discarded = rotateFanoutBranch(task, existing_route);
            task.fanout_branch_attempt = 0;
            route_changed = true;
            ++route_stats.failed;
            ++route_stats.cont_failed_empty;
            if (debug_fanout_net)
            {
                PNR_LOG1(
                    "ROUT",
                    "routeFanoutTask debug discarded retry-limited branch: "
                    "net='{}', discarded={}, limit={}, next_offset={}",
                    task.net_name, discarded, fanout_branch_retry_limit,
                    task.fanout_branch_offset);
            }

            if (complete_routes_only && discarded)
                break;
            --route_recursion_budget;
            return false;
        }

        size_t before_size = existing_route->size();
        route_iteration_budget = iteration_limit;
        // Fanout continuations retain the same grounding-preemption policy as
        // their initial branch attempt; only unfocused Moving reroutes defer
        // it.
        bool allow_preempt =
            route_preemption_enabled && fanout_preemption_enabled &&
            pnr::movingRouteMayPreempt(moving_stage,
                                       moving_focus_inst != nullptr,
                                       moving_trunks_stage);
        bool root_blocked = false;
        if (route_detail::extendPartialRoute(
                *existing_route, *task.to, task.to_port, iteration_limit,
                route_complete, &route_stats, this, task.net, task.from,
                task.from_port, task.net_name, &root_blocked,
                allow_preempt && task.fanout, &task.search))
        {
            size_t route_index = findRouteIndex(*task.to, existing_route);
            if (route_index != std::numeric_limits<size_t>::max())
            {
                size_t binding_index = fpga::attachNetRoute(
                    *task.net, *task.to, route_index, task.from, task.to,
                    task.from_port, task.to_port, task.net_name);
                fpga::registerNetRouteTiles(*task.net, *existing_route,
                                            binding_index);
            }

            route_changed = true;
            route_progress = route_progress || route_complete ||
                             existing_route->size() > before_size;
            if (route_complete)
            {
                ++route_stats.completed;
                ++route_stats.cont_completed;
                task.fanout_branch_attempt = 0;
            }

            else if (existing_route->size() > before_size)
            {
                ++route_stats.partial_advanced;
                ++route_stats.cont_advanced;
                task.fanout_branch_attempt = 0;
            }

            else
            {
                ++route_stats.cont_no_advance;
                ++task.fanout_branch_attempt;
                if (!protect_trunk && task.fanout_branch_attempt >= fanout_branch_retry_limit)
                {
                    bool discarded = rotateFanoutBranch(task, existing_route);
                    route_changed = true;
                    if (debug_fanout_net)
                    {
                        PNR_LOG1("ROUT",
                                 "routeFanoutTask debug rotated no-advance "
                                 "retry-limited "
                                 "branch: net='{}', discarded={}, limit={}, "
                                 "next_offset={}",
                                 task.net_name, discarded,
                                 fanout_branch_retry_limit,
                                 task.fanout_branch_offset);
                    }

                }

            }

            --route_recursion_budget;
            return route_complete;
        }

        ++route_stats.failed;
        ++route_stats.cont_failed_empty;
        if (protect_trunk)
            break;
        if (task.fanout)
        {
            pnr::BlockedFanoutAction blocked_action = pnr::blockedFanoutAction(
                root_blocked, routeUnsharedCrossbarFragments(existing_route));
            if (blocked_action == pnr::BlockedFanoutAction::backstep &&
                task.net && task.to)
            {
                ++route_stats.backstep_attempts;
                size_t route_index = findRouteIndex(*task.to, existing_route);
                size_t binding_index =
                    route_index != std::numeric_limits<size_t>::max()
                        ? findNetRouteBindingIndex(*task.net, *task.to,
                                                   route_index)
                        : std::numeric_limits<size_t>::max();
                if (binding_index != std::numeric_limits<size_t>::max() &&
                    fpga::unrouteLastRouteStep(*task.net, binding_index))
                {
                    ++route_stats.backstep_success;
                    ++route_stats.backstep_fragments;
                    task.fanout_branch_attempt = 0;
                    route_changed = true;
                    if (debug_fanout_net)
                    {
                        PNR_LOG1("ROUT",
                                 "routeFanoutTask debug removed blocked "
                                 "private hop: "
                                 "net='{}', remaining={}, source_attempt={}, "
                                 "offset={}",
                                 task.net_name, existing_route->size(),
                                 task.attempt, task.fanout_branch_offset);
                    }

                    // Moving's synchronous task must be able to unwind its
                    // whole old private path. A proven blocked frontier has no
                    // new child to try; popping it is DFS cleanup, not another
                    // forward routing attempt.
                    if (complete_routes_only)
                        continue;
                    if (!moving_stage)
                        --route_recursion_budget;
                    return false;
                }

            }

            if (blocked_action == pnr::BlockedFanoutAction::rotate)
            {
                bool discarded = rotateFanoutBranch(task, existing_route);
                route_changed = route_changed || discarded;
                if (debug_fanout_net)
                {
                    PNR_LOG1(
                        "ROUT",
                        "routeFanoutTask debug rotated blocked one-hop branch: "
                        "net='{}', discarded={}, source_attempt={}, offset={}",
                        task.net_name, discarded, task.attempt,
                        task.fanout_branch_offset);
                }

                if (complete_routes_only && discarded)
                    break;
                --route_recursion_budget;
                return false;
            }

            ++task.fanout_branch_attempt;
            if (!protect_trunk && task.fanout_branch_attempt >= fanout_branch_retry_limit)
            {
                bool discarded = rotateFanoutBranch(task, existing_route);
                route_changed = true;
                if (debug_fanout_net)
                {
                    PNR_LOG1("ROUT",
                             "routeFanoutTask debug rotated failed "
                             "retry-limited branch: "
                             "net='{}', discarded={}, limit={}, next_offset={}",
                             task.net_name, discarded,
                             fanout_branch_retry_limit,
                             task.fanout_branch_offset);
                }

            }

        }

        --route_recursion_budget;
        return false;
    }

    // Branch retirement can invalidate its binding; reacquire before indexing
    // surviving siblings. No shared owner or source takeoff was removed.
    existing_binding =
        findNetRouteBinding(*task.net, *task.from, *task.to, task.from_port,
                            task.to_port, task.net_name);

    struct BranchPoint
    {
        Tile *tile = nullptr;
        int local = -1;
        std::string dst_wire;
        bool start_from_dst = true;
        int distance_to_sink = 0;
        rtl::Inst *prefix_owner = nullptr;
        size_t prefix_route_index = std::numeric_limits<size_t>::max();
        size_t prefix_size = 0;
        int free_exits = -1;
    };

    route_iteration_budget = iteration_limit;

    std::vector<BranchPoint> branches;
    std::vector<BranchPoint> fallback_branches;
    std::vector<BranchPoint> occupied_branches;
    std::vector<BranchPoint> source_branches;
    std::unordered_map<Tile *, NodeMask> source_starts;
    std::vector<Tile *> to_route_tiles =
        routeTileCandidates(*task.to, task.to_port, false);
    const auto distance_to_sink = [&](const Tile &tile)
    {
        if (to_route_tiles.empty())
            return routeDistance(tile.coord, task.to->tile->coord);
        int distance = std::numeric_limits<int>::max();
        for (const Tile *sink_tile : to_route_tiles)
            distance = std::min(distance, routeDistance(tile.coord, sink_tile->coord));
        return distance;
    };
    // Measure a branch's Manhattan distance to its closest mapped sink Crossbar.
    // Called by index_branches_from_binding() and the distance bucket builder in routeFanoutConnection().
    // Each mapped Crossbar has distinct coordinates, so find the minimum of their distances.
    rtl::Inst *seed_inst = nullptr;
    std::string seed_port;
    // Index every completed branch of this source tree. Limiting this lookup to
    // the trunk starves fanouts once its finite set of fork points is
    // exhausted.
    std::vector<SourceRouteBinding> source_bindings =
        completeIndexedFanoutSeedBindings(*this, *task.from, task.from_port,
                                          &seed_inst, &seed_port);
    size_t skipped_self_bindings = 0;
    if (source_bindings.empty())
    {
        PNR_LOG1(
            "ROUT",
            "routeFanoutTask missing seed: promote seed candidate net='{}' "
            "from='{}'/'{}'",
            task.net_name, task.from->makeName(FULL_NAME_LIMIT),
            task.from_port);
        task.fanout = false;
        // Relocation may invalidate the last seed. A synchronous caller still
        // owes an actual Generic attempt; role normalization is not a failure.
        if (complete_routes_only)
            return routeNetTask(task, depth, probe);
        ++route_stats.failed;
        --route_recursion_budget;
        return false;
    }

    if (seed_inst != task.from || seed_port != task.from_port)
    {
        PNR_LOG2(
            "ROUT",
            "routeFanoutTask seed redirected: net='{}', "
            "task_source='{}'/'{}', seed_source='{}'/'{}'",
            task.net_name, task.from->makeName(FULL_NAME_LIMIT), task.from_port,
            seed_inst ? seed_inst->makeName(FULL_NAME_LIMIT) : std::string{},
            seed_port);
    }

    const std::string branch_index_key =
        sourceRouteKey(seed_inst ? seed_inst : task.from,
                       seed_inst ? seed_port : task.from_port);
    FanoutBranchIndex &branch_index = fanout_branch_indexes[branch_index_key];
    auto index_branches_from_binding =
        [&](SourceRouteBinding source_binding, bool count_skip)
    {
        if (!source_binding.binding)
        {
            return;
        }

        rtl::NetRouteBinding &binding = *source_binding.binding;
        bool same_sink_binding =
            existing_binding && &binding == existing_binding;
        if (same_sink_binding || !binding.owner ||
            binding.route_index >= binding.owner->wires.size())
        {
            if (count_skip)
            {
                ++skipped_self_bindings;
            }

            return;
        }

        std::vector<Wire> &base = binding.owner->wires[binding.route_index];
        // Start at the actual, already connected driver output as well as at
        // downstream arrivals. A short trunk can have no expandable DST even
        // though this same output can drive another free takeoff. Keep just the
        // source endpoint prefix, not the old trunk's inter-Tile hops.
        for (size_t i = 0; i < base.size(); ++i)
        {
            const Wire &fragment = base[i];
            // A complete LOCAL->LOCAL trunk has jump==-1, but its driver output
            // remains a valid Takeoff start for a later remote fanout.
            const bool numeric_source =
                fragment.type == Wire::WIRE_ROUTE_EDGE && i == 1 &&
                base.front().type == Wire::WIRE_TILE_PIN &&
                fragment.from_node_type == fpga::CB_NODE_LOCAL &&
                fragment.from_node == base.front().local;
            const int source_local =
                numeric_source ? fragment.from_node : fragment.local;
            if (source_local < 0)
                continue;
            if (!numeric_source &&
                (fragment.type != Wire::WIRE_CROSSBAR ||
                 fragment.pos != ROUTE_POS_SOURCE || fragment.local < 0))
                continue;
            Tile *tile = fpga::Device::current().getTile(fragment.from.x,
                                                         fragment.from.y);
            if (tile && tile->cb_type &&
                !source_starts[tile].testBit(source_local) &&
                !sourceLocalOwnedByDifferentEndpoint(
                    *tile, source_local, *task.from, task.from_port, task.net))
            {
                source_starts[tile].setBit(source_local);
                if (RouteCongestionTrace::current)
                    RouteCongestionTrace::current->blocked(
                        *tile, "fanout_source_snapshot",
                        {{fpga::CB_NODE_LOCAL, source_local}});
                source_branches.push_back(BranchPoint{
                    tile,
                    source_local,
                    {},
                    false,
                    distance_to_sink(*tile),
                    binding.owner,
                    binding.route_index,
                    i});
            }

            break;
        }

        auto &indexed_owner_routes = branch_index.indexed_routes[binding.owner];
        if (!indexed_owner_routes.insert(binding.route_index).second)
        {
            return;
        }

        for (const Wire &fragment : base)
        {
            if (fragment.type != Wire::WIRE_CROSSBAR || fragment.shared)
                continue;
            if (fragment.pos == ROUTE_POS_FORK)
            {
                Tile *tile = fpga::Device::current().getTile(fragment.from.x,
                                                             fragment.from.y);
                if (tile)
                    ++branch_index.forks_by_tile[tile];
            }

            break;
        }

        PNR_ASSERT(
            routeHasFabricFragments(&base),
            "Fanout routing source binding '{}' for task '{}' has no routed "
            "fabric connection",
            binding.route_name, task.net_name);
        for (size_t fragment_index = 0; fragment_index < base.size();
             ++fragment_index)
        {
            const Wire &fragment = base[fragment_index];
            if (fragment.type == Wire::WIRE_TILE_PIN &&
                sameCoord(fragment.from, fragment.to))
            {
                Tile *endpoint_tile = fpga::Device::current().getTile(
                    fragment.from.x, fragment.from.y);
                if (endpoint_tile)
                {
                    branch_index.endpoints_by_tile[endpoint_tile].push_back(
                        FanoutEndpointIndexEntry{binding.owner,
                                                 binding.route_index,
                                                 fragment_index});
                }

            }

            const bool numeric_arrival =
                fragment.type == Wire::WIRE_ROUTE_EDGE &&
                fragment.to_node_type == fpga::CB_NODE_DST &&
                fragment.to_node >= 0;
            if (!numeric_arrival &&
                (fragment.type != Wire::WIRE_CROSSBAR || fragment.jump < 0))
            {
                continue;
            }

            Tile *from_tile = fpga::Device::current().getTile(fragment.from.x,
                                                              fragment.from.y);
            if (!from_tile || !from_tile->cb_type)
            {
                continue;
            }

            fpga::TileJumpTarget target;
            if (numeric_arrival)
            {
                target.tile = fpga::Device::current().getTile(fragment.to.x,
                                                              fragment.to.y);
                target.dst_node = fragment.to_node;
            }

            else if (fragment.dst >= 0)
            {
                target.tile = fpga::Device::current().getTile(fragment.to.x,
                                                              fragment.to.y);
                target.dst_node = fragment.dst;
                target.jump_node = fragment.route_jump >= 0
                                       ? fragment.route_jump
                                       : fragment.jump;
                target.dst_wire = fragment.dst_wire_name;
            }

            else
            {
                int route_jump = fragment.route_jump >= 0 ? fragment.route_jump
                                                          : fragment.jump;
                target =
                    fpga::Device::current().resolveJump(*from_tile, route_jump);
            }

            if (!target.tile || !target.tile->cb_type || target.dst_node < 0)
            {
                continue;
            }

            // Shared prefixes are replicated in every completed sink binding.
            // Index each physical branch once across this routing pass.
            if (!branch_index.indexed_nodes[target.tile]
                     .insert(target.dst_node)
                     .second)
            {
                continue;
            }

            size_t indexed_branch = branch_index.branches.size();
            branch_index.branches.push_back(FanoutBranchIndexEntry{
                binding.owner, binding.route_index, fragment_index + 1,
                target.tile, target.dst_node, target.dst_wire,
                binding.route_name});
            branch_index.branches_by_tile[target.tile].push_back(
                indexed_branch);
        }

    };

    for (size_t binding_index = 0; binding_index < source_bindings.size();
         ++binding_index)
    {
        index_branches_from_binding(source_bindings[binding_index],
                                    binding_index == 0);
    }

    constexpr size_t max_fanout_branch_attempts_per_task = 64;
    // Normal Fanouts bounds its placed search before the Moving fallback.
    // Synchronous reconnection can still exhaust the complete branch tree.
    const bool limited_branch_attempt = !complete_routes_only ||
        (route_progress_stage == FANOUT_STAGE_INDEX && fanout_stage && !moving_stage);
    size_t desired_candidates = branch_index.branches.size();
    if (limited_branch_attempt)
    {
        const size_t retry_skip =
            std::min(task.fanout_branch_offset, desired_candidates);
        desired_candidates =
            std::min(desired_candidates,
                     max_fanout_branch_attempts_per_task + retry_skip);
    }

    auto collect_indexed_branch = [&](size_t indexed_branch_number, int distance)
    {
        if (indexed_branch_number >= branch_index.branches.size())
        {
            return;
        }

        const FanoutBranchIndexEntry &indexed_branch =
            branch_index.branches[indexed_branch_number];
        if (!indexed_branch.owner ||
            indexed_branch.route_index >= indexed_branch.owner->wires.size())
        {
            return;
        }

        std::vector<Wire> &base =
            indexed_branch.owner->wires[indexed_branch.route_index];
        if (indexed_branch.prefix_size == 0 ||
            indexed_branch.prefix_size > base.size() || !indexed_branch.tile ||
            !indexed_branch.tile->cb_type || indexed_branch.dst < 0)
        {
            return;
        }

        Tile *target_tile = indexed_branch.tile;
        int target_dst = indexed_branch.dst;
        const std::string &target_wire = indexed_branch.dst_wire;
        int free_exits = countAvailableForkExits(
            *target_tile, target_dst,
            debug_fanout_net || RouteCongestionTrace::current);
        const bool at_destination =
            std::find(to_route_tiles.begin(), to_route_tiles.end(),
                      target_tile) != to_route_tiles.end();
        if (debug_fanout_net)
        {
            PNR_LOG1("ROUT",
                     "routeFanoutTask debug branch candidate: binding='{}', "
                     "tile=({},{}) dst={} '{}', free_exits={}, preferred={}, "
                     "usable={}, at_destination={}",
                     indexed_branch.route_name, target_tile->coord.x,
                     target_tile->coord.y, target_dst, target_wire, free_exits,
                     pnr::fanoutBranchIsPreferred(free_exits),
                     pnr::fanoutBranchIsUsableFallback(free_exits),
                     at_destination);
        }

        const bool check_takeoff =
            route_preemption_enabled && fanout_preemption_enabled &&
            movingRouteMayPreempt(moving_stage, moving_focus_inst != nullptr,
                                   moving_trunks_stage) &&
            pnr::RouteEndpoints::srcNodes(*target_tile->cb_type, fpga::CB_NODE_DST,
                                  target_dst);
        // A saturated live branch may have a proven first jump into free
        // Grounding. Keep it behind branch points with an available exit.
        if (!at_destination && !check_takeoff &&
            !pnr::fanoutBranchIsUsableFallback(free_exits))
        {
            if (RouteCongestionTrace::current)
                RouteCongestionTrace::current->blocked(
                    *target_tile, "fanout_fork_saturated",
                    {{fpga::CB_NODE_DST, target_dst}});
            return;
        }

        BranchPoint candidate{
            target_tile,
            target_dst,
            target_wire,
            true,
            distance,
            indexed_branch.owner,
            indexed_branch.route_index,
            indexed_branch.prefix_size,
            free_exits};
        if (at_destination || pnr::fanoutBranchIsPreferred(free_exits))
        {
            branches.push_back(std::move(candidate));
        }

        else if (free_exits > 0)
        {
            fallback_branches.push_back(std::move(candidate));
        }

        else if (occupied_branches.size() < desired_candidates)
        {
            occupied_branches.push_back(std::move(candidate));
        }

    };
    // Append a usable indexed DST to the preferred or fallback list for its distance and fork count.
    // Called by the branch collection loop in routeFanoutConnection().

    std::vector<std::vector<size_t>> branches_by_distance;
    for (size_t branch_number = 0; branch_number < branch_index.branches.size(); ++branch_number)
    {
        const Tile *tile = branch_index.branches[branch_number].tile;
        if (!tile)
            continue;
        const size_t distance = distance_to_sink(*tile);
        if (branches_by_distance.size() <= distance)
            branches_by_distance.resize(distance + 1);
        branches_by_distance[distance].push_back(branch_number);
    }

    // Rank by distance before applying the attempt cap. Within each distance,
    // spread the forks and retain stable tree order for equally usable DSTs.
    std::vector<std::vector<size_t>> branches_by_use;
    for (size_t distance = 0;
         distance < branches_by_distance.size() && branches.size() < desired_candidates;
         ++distance)
    {
        const auto &distance_bucket = branches_by_distance[distance];
        if (distance_bucket.empty())
            continue;
        for (size_t branch_number : distance_bucket)
        {
            const auto used = branch_index.forks_by_tile.find(branch_index.branches[branch_number].tile);
            const size_t count = used == branch_index.forks_by_tile.end() ? 0 : used->second;
            if (branches_by_use.size() <= count)
                branches_by_use.resize(count + 1);
            branches_by_use[count].push_back(branch_number);
        }

        for (auto &use_bucket : branches_by_use)
        {
            for (size_t branch_number : use_bucket)
            {
                collect_indexed_branch(branch_number, static_cast<int>(distance));
                if (branches.size() >= desired_candidates)
                    break;
            }

            branches.insert(branches.end(),
                            std::make_move_iterator(fallback_branches.begin()),
                            std::make_move_iterator(fallback_branches.end()));
            fallback_branches.clear();
            use_bucket.clear();
            if (branches.size() >= desired_candidates)
                break;
        }
    }

    if (!branches.empty())
    {
        size_t rotate_index = task.fanout_branch_offset % branches.size();
        std::rotate(branches.begin(),
                    branches.begin() +
                        static_cast<std::ptrdiff_t>(rotate_index),
                    branches.end());
    }

    branches.insert(branches.end(),
                    std::make_move_iterator(occupied_branches.begin()),
                    std::make_move_iterator(occupied_branches.end()));

    // A second Takeoff is a last resort, not the first choice for each suffix.
    // Keep it outside retry rotation so retries cannot restore source-first
    // behavior. Short trunks with no usable downstream fork still work.
    branches.insert(branches.end(),
                    std::make_move_iterator(source_branches.begin()),
                    std::make_move_iterator(source_branches.end()));
    if (debug_fanout_net)
    {
        PNR_LOG1(
            "ROUT",
            "routeFanoutTask debug: net='{}', from='{}' port='{}', to='{}' "
            "port='{}', complete_source_bindings={}, skipped_self={}, "
            "branches={}, task_net_routes={}",
            task.net_name,
            task.from ? task.from->makeName(FULL_NAME_LIMIT) : std::string{},
            task.from_port,
            task.to ? task.to->makeName(FULL_NAME_LIMIT) : std::string{},
            task.to_port, source_bindings.size(), skipped_self_bindings,
            branches.size(), task.net ? task.net->routes.size() : 0);
        size_t branch_index = 0;
        for (const BranchPoint &branch : branches)
        {
            if (branch_index >= 16)
            {
                break;
            }

            PNR_LOG1(
                "ROUT",
                "routeFanoutTask debug branch[{}]: tile='{}' coord=({},{}) "
                "local={} '{}' dst_wire='{}' distance_to_sink={} shared_prefix={}",
                branch_index,
                branch.tile ? branch.tile->makeName() : std::string{},
                branch.tile ? branch.tile->coord.x : -1,
                branch.tile ? branch.tile->coord.y : -1, branch.local,
                branch.tile
                    ? nodeDebugName(*branch.tile,
                                    branch.start_from_dst ? fpga::CB_NODE_DST
                                                          : fpga::CB_NODE_LOCAL,
                                    branch.local)
                    : std::string{},
                branch.dst_wire, branch.distance_to_sink, branch.prefix_size);
            ++branch_index;
        }

        size_t binding_index = 0;
        for (const SourceRouteBinding &source_binding : source_bindings)
        {
            if (binding_index >= 4 || !source_binding.binding ||
                !source_binding.binding->owner ||
                source_binding.binding->route_index >=
                    source_binding.binding->owner->wires.size())
            {
                break;
            }

            const std::vector<Wire> &base =
                source_binding.binding->owner
                    ->wires[source_binding.binding->route_index];
            PNR_LOG1(
                "ROUT",
                "routeFanoutTask debug source_binding[{}]: net='{}' owner='{}' "
                "route_name='{}' fragments={} complete={} xbars={}",
                binding_index,
                source_binding.net
                    ? source_binding.net->makeName(FULL_NAME_LIMIT)
                    : std::string{},
                source_binding.binding->owner->makeName(FULL_NAME_LIMIT),
                source_binding.binding->route_name, base.size(),
                routeIsComplete(base), routeCrossbarFragments(&base));
            for (size_t fragment_index = 0;
                 fragment_index < std::min<size_t>(base.size(), 12);
                 ++fragment_index)
            {
                const Wire &fragment = base[fragment_index];
                PNR_LOG1(
                    "ROUT",
                    "routeFanoutTask debug source_binding[{}].fragment[{}]: "
                    "type={} from=({},{}) to=({},{}) local={} jump={} "
                    "route_jump={} dst={} joint={} pos={} from_wire='{}' "
                    "src='{}' "
                    "dst_wire='{}' resource=({},{}) cell='{}' port='{}'",
                    binding_index, fragment_index,
                    fragment.type == Wire::WIRE_TILE_PIN ? "tile_pin"
                                                         : "crossbar",
                    fragment.from.x, fragment.from.y, fragment.to.x,
                    fragment.to.y, fragment.local, fragment.jump,
                    fragment.route_jump, fragment.dst, fragment.joint,
                    fragment.pos, fragment.from_wire_name,
                    fragment.src_wire_name, fragment.dst_wire_name,
                    fragment.endpoint().resource.x, fragment.endpoint().resource.y,
                    fragment.endpoint().cell_type, fragment.endpoint().port);
            }

            ++binding_index;
        }

    }

    if (std::getenv("SCALEPNR_DEBUG_FANOUT") && branches.empty())
    {
        PNR_LOG1(
            "ROUT",
            "routeFanoutTask debug: no branch points for net='{}', from='{}' "
            "port='{}', to='{}' port='{}', complete_source_bindings={}, "
            "skipped_self={}, task_net_routes={}",
            task.net_name,
            task.from ? task.from->makeName(FULL_NAME_LIMIT) : std::string{},
            task.from_port,
            task.to ? task.to->makeName(FULL_NAME_LIMIT) : std::string{},
            task.to_port, source_bindings.size(), skipped_self_bindings,
            task.net ? task.net->routes.size() : 0);
    }

    if (!to_route_tiles.empty())
    {
        size_t branch_rotation = branches.empty()
                                     ? task.fanout_branch_offset
                                     : task.fanout_branch_offset /
                                           std::max<size_t>(1, branches.size());
        std::rotate(to_route_tiles.begin(),
                    to_route_tiles.begin() +
                        static_cast<std::ptrdiff_t>(branch_rotation %
                                                    to_route_tiles.size()),
                    to_route_tiles.end());
    }

    if (debug_fanout_net)
    {
        PNR_LOG1("ROUT",
                 "routeFanoutTask debug: destination route candidates={}",
                 to_route_tiles.size());
        size_t candidate_index = 0;
        for (Tile *to_route_tile : to_route_tiles)
        {
            if (candidate_index >= 16)
            {
                break;
            }

            NodeMask pin_nodes =
                to_route_tile ? routeTileInputNodes(*to_route_tile, *task.to,
                                                    task.to_port)
                              : NodeMask{};
            PNR_LOG1("ROUT",
                     "routeFanoutTask debug to[{}]: tile='{}' coord=({},{}) "
                     "pin_nodes={}",
                     candidate_index,
                     to_route_tile ? to_route_tile->makeName() : std::string{},
                     to_route_tile ? to_route_tile->coord.x : -1,
                     to_route_tile ? to_route_tile->coord.y : -1,
                     pin_nodes.str());
            ++candidate_index;
        }

    }

    if (attachSharedDestinationLocalFanout(task, branch_index, to_route_tiles))
    {
        route_changed = true;
        route_progress = true;
        route_complete = true;
        ++route_stats.completed;
        ++route_stats.new_completed;
        --route_recursion_budget;
        return true;
    }

    // Ground from a live arrival on the target Tile before tracing remote branches.
    bool same_tile_grounding = false;
    for (auto target = to_route_tiles.begin(); target != to_route_tiles.end(); ++target)
    {
        Tile *tile = *target;
        const auto at = branch_index.branches_by_tile.find(tile);
        if (at == branch_index.branches_by_tile.end())
            continue;
        const NodeMask pins = routeTileInputNodes(*tile, *task.to, task.to_port) &
            ~(tile->pin_state.leased_nodes | tile->cb.local_busy.nodes);
        if (pins == NodeMask{})
            continue;
        const NodeMask unavailable = tile->cb.joint_busy.nodes |
            fpga::packedInputJointReservations(*tile, task.to, task.to_port);
        const auto usable_arrival = std::ranges::find_if(at->second, [&](size_t index)
        {
            const auto &arrival = branch_index.branches[index];
            return pins.for_each_set_bit([&](int pin)
            {
                return localSearch(*tile->cb_type, LocalSearchDirection::input,
                    pin, arrival.dst, unavailable | tile->cb.joint_dst_deadend.nodes).has_value();
            });
        });
        if (usable_arrival == at->second.end())
            continue;

        const auto &arrival = branch_index.branches[*usable_arrival];
        const auto branch = std::ranges::find_if(branches, [&](const BranchPoint &point)
        {
            return point.start_from_dst && point.tile == tile && point.local == arrival.dst;
        });
        if (branch == branches.end())
            branches.insert(branches.begin(),
                BranchPoint{tile, arrival.dst, arrival.dst_wire, true, 0,
                            arrival.owner, arrival.route_index, arrival.prefix_size});
        else
            std::rotate(branches.begin(), branch, std::next(branch));
        std::rotate(to_route_tiles.begin(), target, std::next(target));
        same_tile_grounding = true;
        break;
    }

    // When the only sink Crossbar has no free compact Grounding entry, check
    // a saturated retained branch for an exact cuttable jump into that Crossbar.
    Tile *sink_crossbar = to_route_tiles.size() == 1 ? to_route_tiles.front() : nullptr;
    if (!same_tile_grounding && fanout_stage && complete_routes_only &&
        sink_crossbar && sink_crossbar->cb_type &&
        route_preemption_enabled && fanout_preemption_enabled && !isIOBEndpoint(*task.to))
    {
        Tile &tile = *sink_crossbar;
        const auto unavailable = tile.cb.joint_busy.nodes | tile.cb.joint_dst_deadend.nodes |
            fpga::packedInputJointReservations(tile, task.to, task.to_port);
        const NodeMask pins = routeTileInputNodes(tile, *task.to, task.to_port) &
            ~(tile.pin_state.leased_nodes | tile.cb.local_busy.nodes);
        NodeMask occupied_entries;
        const bool free_entry = pins.for_each_set_bit([&](int pin)
        {
            for (const auto &entry : localSearchEntries(*tile.cb_type, pin))
            {
                if (unavailable.testBit(entry.joint) || unavailable.testBit(entry.joint2))
                    continue;
                if (!tile.cb.dst_busy.nodes.testBit(entry.dst))
                    return true;
                occupied_entries.setBit(entry.dst);
            }
            return false;
        });

        if (!free_entry && occupied_entries != NodeMask{})
        {
            const auto exact = std::ranges::find_if(branches, [&](const BranchPoint &branch)
            {
                if (branch.free_exits != 0 || branch.tile == &tile ||
                    !withinSearchWindow(branch.tile->coord, tile.coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
                    return false;
                return visitTakeoffJumps(*this, *branch.tile, branch.local, fpga::CB_NODE_DST,
                    tile.coord, [&](const Wire &takeoff, Tile &landing)
                    {
                        if (&landing != &tile || !occupied_entries.testBit(takeoff.dst))
                            return false;
                        std::vector<fpga::RouteCutNode> released;
                        return preemptTakeoff(this, takeoff, task, true, &released);
                    });
            });
            if (exact != branches.end())
            {
                // A free typed ingress can Ground even when none of the
                // compact entries can. Keep the normal order in that case.
                auto index = backwardResolveIndex(tile.coord, fpga::ROUTE_DIAGNOSTIC_RADIUS);
                RouteEndpoints::prepareBackwardTrace(index);
                RouteEndpoints grounding;
                const std::function<bool()> cancelled = [&] { return routeStageSearchCancelled(); };
                grounding.search_cancel = &cancelled;
                BackwardTakeoffRoute proof;
                bool stopped = false;
                size_t remaining = full_search_states_per_hop * searchHopLimit(fpga::ROUTE_DIAGNOSTIC_RADIUS);
                grounding.visitBackwardTerminals(tile, pins, exact->tile->coord, index,
                    nullptr, proof, stopped, remaining, unavailable,
                    [&](const BackwardTerminalIngress &)
                    {
                        proof.success = true;
                        return true;
                    });
                if (!proof.success && !stopped && remaining && !routeStageSearchCancelled())
                {
                    if (debug_fanout_net ||
                        routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
                        PNR_LOG1("ROUT",
                                 "Fanout tries occupied Takeoff first: net='{}' "
                                 "branch=({},{}):DST{} sink=({},{})",
                                 task.net_name, exact->tile->coord.x, exact->tile->coord.y,
                                 exact->local, tile.coord.x, tile.coord.y);
                    std::rotate(branches.begin(), exact, std::next(exact));
                }
            }
        }
    }

    ++route_stats.new_attempts;

    size_t branch_target_pairs = branches.size() * to_route_tiles.size();
    const int fanout_attempt_limit = static_cast<int>(std::min<size_t>(
        branch_target_pairs,
        limited_branch_attempt ? max_fanout_branch_attempts_per_task
                               : static_cast<size_t>(std::numeric_limits<int>::max())));
    int fanout_attempts_used = 0;

    auto branch_prefix =
        [](const BranchPoint &branch) -> const std::vector<Wire> *
    {
        if (!branch.prefix_owner ||
            branch.prefix_route_index >= branch.prefix_owner->wires.size())
        {
            return nullptr;
        }

        const std::vector<Wire> &prefix_route =
            branch.prefix_owner->wires[branch.prefix_route_index];
        if ((branch.start_from_dst && branch.prefix_size == 0) ||
            branch.prefix_size > prefix_route.size() ||
            !routeIsComplete(prefix_route))
        {
            return nullptr;
        }

        return &prefix_route;
    };

    auto commit_fanout_route = [&](const BranchPoint &branch,
                                   std::vector<Wire> &wire,
                                   bool attempt_complete)
    {
        const std::vector<Wire> *prefix_route = branch_prefix(branch);
        if (!prefix_route)
        {
            return false;
        }

        if (branch.prefix_size != 0)
        {
            std::vector<Wire> full_route;
            full_route.reserve(branch.prefix_size + wire.size());
            full_route.insert(
                full_route.end(), prefix_route->begin(),
                prefix_route->begin() +
                    static_cast<std::ptrdiff_t>(branch.prefix_size));
            for (Wire &prefix_fragment : full_route)
            {
                prefix_fragment.shared = true;
            }

            full_route.insert(full_route.end(),
                              std::make_move_iterator(wire.begin()),
                              std::make_move_iterator(wire.end()));
            wire = std::move(full_route);
        }

        if (!branch.start_from_dst)
        {
            // Legacy trunks may omit their explicit source pin. Materialize it
            // for the new binding, but keep the existing driver's lease shared.
            prependSourceEndpoint(wire, *task.from, task.from_port);
            if (!wire.empty() && wire.front().type == Wire::WIRE_TILE_PIN)
                wire.front().shared = true;
        }

        rtl::NetRouteBinding *route_binding =
            findNetRouteBinding(*task.net, *task.from, *task.to, task.from_port,
                                task.to_port, task.net_name);
        std::vector<Wire> *route_slot =
            route_binding ? fpga::routeBindingStorage(*route_binding) : nullptr;
        if (route_slot)
        {
            fpga::preserveSurvivingSourcePrefix(
                *task.net, route_binding - task.net->routes.data());
            releaseRouteFragments(*route_slot);
            *route_slot = std::move(wire);
        }

        else
        {
            task.to->wires.emplace_back(std::move(wire));
            route_slot = &task.to->wires.back();
        }

        size_t route_index = findRouteIndex(*task.to, route_slot);
        PNR_ASSERT(
            route_index != std::numeric_limits<size_t>::max(),
            "Fanout route '{}' was committed outside destination route storage",
            task.net_name);
        size_t binding_index = fpga::attachNetRoute(
            *task.net, *task.to, route_index, task.from, task.to,
            task.from_port, task.to_port, task.net_name);
        fpga::registerNetRouteTiles(*task.net, *route_slot, binding_index);
        route_changed = true;
        route_progress = true;
        route_complete = attempt_complete;
        if (route_complete)
        {
            task.fanout_branch_attempt = 0;
        }

        else
        {
            task.fanout_branch_attempt = 0;
        }

        if (debug_fanout_net)
        {
            PNR_LOG1(
                "ROUT",
                "routeFanoutTask debug accepted route: net='{}', to='{}'/'{}', "
                "complete={} wire_size={} first_from=({},{}) last_to=({},{})",
                task.net_name,
                task.to ? task.to->makeName(FULL_NAME_LIMIT) : std::string{},
                task.to_port, route_complete, route_slot->size(),
                route_slot->empty() ? -1 : route_slot->front().from.x,
                route_slot->empty() ? -1 : route_slot->front().from.y,
                route_slot->empty() ? -1 : route_slot->back().to.x,
                route_slot->empty() ? -1 : route_slot->back().to.y);
        }

        if (route_complete)
        {
            ++route_stats.completed;
            ++route_stats.new_completed;
        }

        else
        {
            ++route_stats.partial_started;
            ++route_stats.new_partial;
        }

        return true;
    };

    // Share the first Grounding pass and keep work for branches that reach their limit.
    int fanout_attempt_budget = fanout_attempt_limit;
    size_t fanout_docking_budget = route_detail::full_search_states_per_hop *
        searchHopLimit(fpga::ROUTE_DIAGNOSTIC_RADIUS);
    const bool share_grounding_work = inFanoutRoutingStage() && complete_routes_only &&
                                     fanout_attempt_limit > 1;
    constexpr size_t disconnected_grounding_budget = 2 * initial_moving_placement_states;
    if (share_grounding_work &&
        static_cast<size_t>(fanout_attempt_limit) > disconnected_grounding_budget / full_search_states_per_hop &&
        !task.to->outline.fixed && !isIOBEndpoint(*task.to) && sink_crossbar && sink_crossbar->cb_type)
    {
        RouteStartNodes starts;
        starts.reserve(branches.size());
        for (const auto &branch : branches)
            starts.emplace_back(branch.tile, branch.local, branch.start_from_dst ? CB_NODE_DST : CB_NODE_LOCAL);
        const auto pins = routeTileInputNodes(*sink_crossbar, *task.to, task.to_port);
        const size_t before = fanout_docking_budget;
        const bool disconnected = freeFanoutGroundingDisconnected(*this, *sink_crossbar,
            pins, starts, fanout_docking_budget);
        const size_t component_work = before - fanout_docking_budget;
        if (disconnected)
        {
            // Leave a bounded pass for occupied endpoints before the caller can move the sink.
            fanout_docking_budget = std::min(fanout_docking_budget,
                disconnected_grounding_budget - component_work);
        }
        if (profile_fanout)
            PNR_LOG1("ROUT", "FANOUT_FREE_COMPONENT net='{}' states={} disconnected={} grounding_left={}",
                     task.net_name, component_work, disconnected, fanout_docking_budget);
    }
    size_t first_pass_work = share_grounding_work ? fanout_docking_budget / 2 : 0;
    std::vector<std::pair<size_t, size_t>> deeper_branches;
    const auto try_branch = [&](size_t branch_index, size_t target_index, bool deeper)
        -> std::optional<bool>
    {
        const auto &branch = branches[branch_index];
        auto *to_route_tile = to_route_tiles[target_index];
        const auto *retained = branch_prefix(branch);
        if (!branch.tile || !to_route_tile || !retained)
            return std::nullopt;
        if (!deeper)
            ++fanout_attempts_used;
        const bool short_pass = !deeper && share_grounding_work;
        const size_t pairs_left = static_cast<size_t>(fanout_attempt_budget) + 1;
        const size_t first_pass_share = std::max(size_t{1}, first_pass_work / pairs_left);
        const size_t branch_limit = short_pass
            ? std::min({first_pass_work, route_detail::full_search_states_per_hop, first_pass_share})
            : fanout_docking_budget;
        std::vector<Wire> wire;
        bool attempt_complete = false;
        const auto pin_nodes = routeTileInputNodes(*to_route_tile, *task.to, task.to_port);
        if (debug_fanout_net)
        {
            PNR_LOG1(
                "ROUT",
                "routeFanoutTask debug attempt: branch_tile=({},{}) "
                "branch_local={} '{}' to_tile=({},{}) pin_nodes={} "
                "iter_budget={}",
                branch.tile ? branch.tile->coord.x : -1,
                branch.tile ? branch.tile->coord.y : -1, branch.local,
                branch.tile ? nodeDebugName(*branch.tile,
                                            branch.start_from_dst
                                                ? fpga::CB_NODE_DST
                                                : fpga::CB_NODE_LOCAL,
                                            branch.local)
                            : std::string{},
                to_route_tile ? to_route_tile->coord.x : -1,
                to_route_tile ? to_route_tile->coord.y : -1,
                pin_nodes.str(), fanout_attempt_budget);
        }

        int fanout_distance =
            routeDistance(branch.tile->coord, to_route_tile->coord);
        int fanout_depth_limit =
            std::max(iteration_limit, fanout_distance + 4);
        fanout_depth_limit =
            std::max(fanout_depth_limit, fanout_distance * 2 + 8);
        fanout_depth_limit = std::min(fanout_depth_limit, 64);
        // A proven endpoint cut requires synchronous repair of its owners.
        bool allow_preempt =
            route_preemption_enabled && fanout_preemption_enabled &&
            pnr::movingRouteMayPreempt(moving_stage,
                                       moving_focus_inst != nullptr,
                                       moving_trunks_stage);
        const auto trace_started = profile_fanout ? std::chrono::steady_clock::now()
                                                  : std::chrono::steady_clock::time_point{};
        size_t branch_work = branch_limit;
        const bool traced = route_detail::traceFixedConnection(
                *branch.tile, *to_route_tile, branch.local, *task.to,
                task.to_port, wire, fanout_depth_limit,
                branch.start_from_dst, branch.dst_wire,
                &attempt_complete, &route_stats, this, task.net, true,
                task.from, task.from_port, task.net_name, pin_nodes,
                debug_fanout_route, nullptr, allow_preempt,
                allow_preempt && task.fanout, nullptr,
                std::span<const Wire>(*retained).first(
                    branch.prefix_size), &branch_work);
        const size_t spent = branch_limit - branch_work;
        fanout_docking_budget -= spent;
        if (short_pass)
            first_pass_work -= spent;
        if (profile_fanout)
            PNR_LOG1("ROUT", "FANOUT_BRANCH_TRACE net='{}' branch=({},{})/{}:{} sink=({},{}) "
                     "elapsed_us={} grounding_states={} grounding_left={} traced={} complete={}",
                     task.net_name, branch.tile->coord.x, branch.tile->coord.y,
                     branch.start_from_dst ? "DST" : "LOCAL", branch.local,
                     to_route_tile->coord.x, to_route_tile->coord.y,
                     std::chrono::duration_cast<std::chrono::microseconds>(
                         std::chrono::steady_clock::now() - trace_started).count(),
                     spent, fanout_docking_budget,
                     traced, attempt_complete);
        if (!traced)
        {
            if (short_pass && !branch_work)
                deeper_branches.emplace_back(branch_index, target_index);
            if (debug_fanout_net)
            {
                PNR_LOG1("ROUT",
                         "routeFanoutTask debug attempt failed: "
                         "branch_tile=({},{}) "
                         "branch_local={} to_tile=({},{})",
                         branch.tile ? branch.tile->coord.x : -1,
                         branch.tile ? branch.tile->coord.y : -1,
                         branch.local,
                         to_route_tile ? to_route_tile->coord.x : -1,
                         to_route_tile ? to_route_tile->coord.y : -1);
            }

            return std::nullopt;
        }

        if (wire.empty())
        {
            if (debug_fanout_net)
            {
                PNR_LOG1("ROUT", "routeFanoutTask debug attempt "
                                 "produced empty wire");
            }

            return std::nullopt;
        }

        if (!commit_fanout_route(branch, wire, attempt_complete))
        {
            releaseRouteFragments(wire);
            return std::nullopt;
        }

        --route_recursion_budget;
        return attempt_complete;
    };
    // Try one branch within its Grounding allowance and publish a completed or permitted partial route.
    // Called for each candidate pair and the deeper searches in routeFanoutConnection().

    for (size_t branch_index = 0; branch_index < branches.size() && fanout_attempt_budget > 0;
         ++branch_index)
        for (size_t target_index = 0;
             target_index < to_route_tiles.size() && fanout_attempt_budget > 0; ++target_index)
        {
            if (routeStageSearchCancelled())
                return false;
            --fanout_attempt_budget;
            if (const auto result = try_branch(branch_index, target_index, false))
                return *result;
        }

    for (const auto &[branch_index, target_index] : deeper_branches)
    {
        if (!fanout_docking_budget || routeStageSearchCancelled())
            break;
        if (const auto result = try_branch(branch_index, target_index, true))
            return *result;
    }

    if (traceMovingConnection(*this, task, true, probe))
        return true;

    if (branches.empty())
    {
        ++route_stats.new_empty;
    }

    ++route_stats.failed;
    ++route_stats.new_failed;
    ++task.attempt;
    task.fanout_branch_offset += std::max(1, fanout_attempts_used);
    --route_recursion_budget;
    return false;
}
// Route a Fanout from the connected tree, ranking ordinary starts by distance to the sink.
// Called by RouteDesign::routeFanoutTask().

// Index a net under its physical driver and port for later branch lookup.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::enqueueRouteTask(),
// RouteDesign::sinkMoving(), RouteDesign::routeDesign(), RouteDesign::routeNetTaskImpl() and
// RouteDesign::unrouteSourceTree(), with calls in Mesh.cpp, arena_test.cpp, destination_input_order.cpp,
// destination_input_preemption.cpp, destination_output_island.cpp, destination_prefix_output.cpp,
// destination_retained_shared_ce.cpp, destination_triangle.cpp, fanout_diagnostic_work.cpp,
// fanout_numeric_seed.cpp, moving_input_peer_scope.cpp, moving_local_gap_routing.cpp,
// moving_numeric_input_anchor.cpp, moving_partial_routing.cpp, moving_preemption_cycle.cpp, moving_test.cpp,
// route_region_replay.cpp, source_candidate_inputs.cpp, source_input_frontier.cpp and
// source_shared_terminal.cpp.
void RouteDesign::indexSourceRoute(rtl::Net *net, rtl::Inst *from,
                                   const std::string &from_port)
{
    if (!net || !from || from_port.empty())
    {
        return;
    }

    std::vector<rtl::Net *> &nets =
        source_route_nets[sourceRouteKey(from, from_port)];
    if (std::find(nets.begin(), nets.end(), net) == nets.end())
    {
        nets.push_back(net);
    }

}

// Check the indexed source tree for a completed exit on the requested port.
// Called by RouteDesign::moveInputSources(),
// RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::movingInputTasks(),
// RouteDesign::normalizeMovingQueue(), RouteDesign::performMovingRelocation(),
// RouteDesign::repairCutRoute(), RouteDesign::routeDesign() and
// RouteDesign::routeTaskBatch(), with calls in fanout_numeric_seed.cpp, fanout_shared_input_repair.cpp,
// fanout_trunk_handoff.cpp, moving_test.cpp and source_candidate_inputs.cpp.
// Each indexed net has distinct bindings and physical source exits to inspect.
bool RouteDesign::sourceTreeHasCompleteExit(rtl::Inst &from,
                                            const std::string &from_port) const
{
    auto indexed = source_route_nets.find(sourceRouteKey(&from, from_port));
    if (indexed != source_route_nets.end())
    {
        for (const rtl::Net *net : indexed->second)
        {
            if (!net)
            {
                continue;
            }

            for (const rtl::NetRouteBinding &binding : net->routes)
            {
                if (samePhysicalSource(binding.from, binding.from_port, &from,
                                       from_port) &&
                    bindingHasRoutedSourceExit(binding))
                {
                    return true;
                }

            }

        }

        return false;
    }

    return hasCompleteFanoutSeedBinding(from, from_port);
}

// Branch indexes are pass-local.
// Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch().
//
// Historical preemptions do not ban repairs.
void RouteDesign::resetPassPreemptionState()
{
    fanout_branch_indexes.clear();
}

// Classify repairs that can keep their source-connected Takeoff.
// Called by RouteDesign::ActiveRouteRequest::finish().
bool pnr::hasRetainedFanoutPrefix(const std::vector<Wire> *route)
{
    return routeStartsWithSharedPrefix(route);
}

namespace pnr
{
bool attachSharedDestinationLocalFanout(
    RouteDesign::RouteTask &task,
    const RouteDesign::FanoutBranchIndex &branch_index,
    const std::vector<Tile *> &to_route_tiles)
{
    using namespace route_detail;

    // Complete a fanout at an endpoint already reached by the same source tree.
    // Reuse either its exact local or its terminal dst/joints and lease only a
    // new local.
    if (!task.net || !task.to || !task.to->tile.peer)
    {
        return false;
    }

    for (Tile *to_route_tile : to_route_tiles)
    {
        if (!to_route_tile)
        {
            continue;
        }

        NodeMask pin_nodes =
            routeTileInputNodes(*to_route_tile, *task.to, task.to_port);
        if (pin_nodes == NodeMask{})
        {
            continue;
        }

        auto endpoints = branch_index.endpoints_by_tile.find(to_route_tile);
        if (endpoints == branch_index.endpoints_by_tile.end())
        {
            continue;
        }

        for (const RouteDesign::FanoutEndpointIndexEntry &endpoint :
             endpoints->second)
        {
            if (!endpoint.owner ||
                endpoint.route_index >= endpoint.owner->wires.size())
            {
                continue;
            }

            const std::vector<Wire> &base =
                endpoint.owner->wires[endpoint.route_index];
            if (endpoint.fragment_index >= base.size())
            {
                continue;
            }

            const size_t fragment_index = endpoint.fragment_index;
            const Wire &fragment = base[fragment_index];
            if (fragment.type != Wire::WIRE_TILE_PIN ||
                !sameCoord(fragment.from, to_route_tile->coord) ||
                !sameCoord(fragment.to, to_route_tile->coord))
            {
                continue;
            }

            int selected_pin = -1;
            size_t shared_end = fragment_index;
            std::optional<Wire> terminal_extension;
            int new_terminal_joint = -1;
            bool maps_to_target =
                (pin_nodes & (NodeMask{0, 1} << fragment.local)) != NodeMask{};
            bool has_foreign_owner = false;
            if (maps_to_target)
            {
                std::vector<NetRouteRef> owners = findNetOwnersByNode(
                    *to_route_tile, fpga::CB_NODE_LOCAL, fragment.local, false);
                has_foreign_owner = std::any_of(
                    owners.begin(), owners.end(),
                    [&](const NetRouteRef &owner)
                    {
                        if (!owner.net ||
                            owner.binding_index >= owner.net->routes.size())
                        {
                            return false;
                        }

                        const rtl::NetRouteBinding &binding =
                            owner.net->routes[owner.binding_index];
                        return !samePhysicalSource(binding.from,
                                                   binding.from_port, task.from,
                                                   task.from_port);
                    });
            }

            bool reuse_exact_local = pnr::fanoutMayReuseExactLocal(
                maps_to_target, has_foreign_owner);
            if (reuse_exact_local)
            {
                selected_pin = fragment.local;
            }

            else if (fragment_index > 0 && to_route_tile->cb_type)
            {
                const Wire &terminal = base[fragment_index - 1];
                bool terminal_on_target =
                    terminal.type == Wire::WIRE_CROSSBAR && terminal.jump < 0 &&
                    terminal.local >= 0 &&
                    sameCoord(terminal.from, to_route_tile->coord) &&
                    sameCoord(terminal.to, to_route_tile->coord);
                if (terminal_on_target)
                {
                    pin_nodes.for_each_set_bit(
                        [&](int pin)
                        {
                            NodeMask pin_bit = NodeMask{0, 1} << pin;
                            if (to_route_tile->isPinNodeLeased(pin) ||
                                (to_route_tile->cb.local_busy.nodes & pin_bit) !=
                                    NodeMask{})
                            {
                                return false;
                            }

                            const bool shares_terminal = localSearch(
                                *to_route_tile->cb_type, LocalSearchDirection::input,
                                pin, terminal.local, {}, [&](LocalPath entry)
                                {
                                    return entry.joint == terminal.joint &&
                                           entry.joint2 == terminal.joint2;
                                });
                            if (shares_terminal)
                            {
                                selected_pin = pin;
                                return true;
                            }

                            return false;
                        });
                }

                if (selected_pin < 0 && terminal_on_target)
                {
                    const int first_joint = terminal.joint2 >= 0 ? terminal.joint2 : terminal.joint;
                    const auto same_source = [&](const NetRouteRef &owner)
                    {
                        if (!owner.net || owner.binding_index >= owner.net->routes.size())
                            return false;
                        const auto &binding = owner.net->routes[owner.binding_index];
                        return samePhysicalSource(binding.from, binding.from_port, task.from, task.from_port);
                    };
                    // Keep partial Grounding reuse on the requesting driver's live tree.
                    // Called for the shared DST and its first JOINT.
                    if (first_joint >= 0 &&
                        to_route_tile->cb.dst_busy.nodes.testBit(terminal.local) &&
                        to_route_tile->cb.joint_busy.nodes.testBit(first_joint) &&
                        fpga::allNetOwnersMatch(*to_route_tile, fpga::CB_NODE_DST, terminal.local, same_source) &&
                        fpga::allNetOwnersMatch(*to_route_tile, fpga::CB_NODE_JOINT, first_joint, same_source))
                    {
                        const NodeMask unavailable = to_route_tile->cb.joint_busy.nodes |
                            fpga::packedInputJointReservations(*to_route_tile, task.to, task.to_port);
                        const NodeMask free_pins = pin_nodes & ~to_route_tile->cb.local_busy.nodes &
                            ~to_route_tile->pin_state.leased_nodes;
                        free_pins.for_each_set_bit([&](int pin)
                        {
                            return localSearch(*to_route_tile->cb_type, LocalSearchDirection::input,
                                pin, terminal.local, {}, [&](LocalPath path)
                                {
                                    const int shared_joint = path.joint2 >= 0 ? path.joint2 : path.joint;
                                    const int extra_joint = path.joint2 >= 0 ? path.joint : -1;
                                    if (shared_joint != first_joint ||
                                        (extra_joint >= 0 && unavailable.testBit(extra_joint)))
                                        return false;
                                    selected_pin = pin;
                                    shared_end = fragment_index - 1;
                                    new_terminal_joint = extra_joint;
                                    terminal_extension = terminal;
                                    terminal_extension->joint = path.joint;
                                    terminal_extension->joint2 = path.joint2;
                                    // The exact destination fragment differs, so each branch
                                    // records its own claim for the reused DST and JOINT.
                                    terminal_extension->shared = false;
                                    terminal_extension->owns_dst = true;
                                    return true;
                                });
                        });
                        // Select an input that shares the first JOINT and has its own continuation.
                        // Called for each free mapped pin during compact Grounding reuse.
                    }
                }

                // A numeric repair can end in an arbitrary JOINT chain. Reuse
                // its connected prefix up to the node feeding the new pin, not
                // its old pin.
                if (selected_pin < 0 && terminal.type == Wire::WIRE_ROUTE_EDGE)
                {
                    for (size_t end = fragment_index;
                         end > 0 && selected_pin < 0; --end)
                    {
                        const Wire &edge = base[end - 1];
                        if (edge.type != Wire::WIRE_ROUTE_EDGE ||
                            !sameCoord(edge.from, to_route_tile->coord) ||
                            !sameCoord(edge.to, to_route_tile->coord))
                            break;
                        const int node = edge.from_node;
                        if (node < 0 || node >= CB_MAX_NODES)
                            continue;
                        const auto kind = static_cast<fpga::CBNodeNameType>(
                            edge.from_node_type);
                        const CBType &cb = *to_route_tile->cb_type;
                        NodeMask reachable;
                        if (kind == fpga::CB_NODE_DST)
                            reachable = cb.dst_local.get(node).nodes;
                        else if (kind == fpga::CB_NODE_JOINT)
                            reachable = cb.joint_local.get(node).nodes;
                        else if (kind == fpga::CB_NODE_LOCAL)
                            reachable = cb.local_local.get(node).nodes;
                        else
                            continue;
                        NodeMask free_pins =
                            reachable & pin_nodes &
                            ~to_route_tile->cb.local_busy.nodes &
                            ~to_route_tile->pin_state.leased_nodes;
                        if (free_pins == NodeMask{} ||
                            !fpga::congestionNodeMask(to_route_tile->cb, kind)
                                 .testBit(node))
                            continue;
                        const auto owners = findNetOwnersByNode(
                            *to_route_tile, kind, node, false);
                        if (owners.empty() ||
                            std::any_of(
                                owners.begin(), owners.end(),
                                [&](const NetRouteRef &owner)
                                {
                                    if (!owner.net ||
                                        owner.binding_index >=
                                            owner.net->routes.size())
                                        return true;
                                    const auto &binding =
                                        owner.net->routes[owner.binding_index];
                                    return !samePhysicalSource(
                                        binding.from, binding.from_port,
                                        task.from, task.from_port);
                                }))
                            continue;
                        selected_pin = free_pins.firstSetBit();
                        shared_end = end - 1;
                        auto &numeric_terminal = terminal_extension.emplace();
                        numeric_terminal.type = Wire::WIRE_ROUTE_EDGE;
                        numeric_terminal.from = numeric_terminal.to =
                            to_route_tile->coord;
                        numeric_terminal.from_node_type = kind;
                        numeric_terminal.from_node = node;
                        numeric_terminal.to_node_type = fpga::CB_NODE_LOCAL;
                        numeric_terminal.to_node = selected_pin;
                        if (const auto *name = cb.nodeName(kind, node))
                            numeric_terminal.from_wire_name = *name;
                        if (const auto *name =
                                cb.nodeName(fpga::CB_NODE_LOCAL, selected_pin))
                            numeric_terminal.dst_wire_name = *name;
                    }

                }

            }

            if (selected_pin < 0)
            {
                continue;
            }

            std::vector<Wire> shared_route(
                base.begin(),
                base.begin() + static_cast<std::ptrdiff_t>(shared_end));
            if (!routeHasFabricFragments(&shared_route))
            {
                continue;
            }

            for (Wire &shared_fragment : shared_route)
            {
                shared_fragment.shared = true;
            }

            if (!reuse_exact_local)
            {
                if (!to_route_tile->leasePinNode(selected_pin))
                {
                    continue;
                }

                to_route_tile->cb.local_busy.nodes |= NodeMask{0, 1} << selected_pin;
                // This branch shares the terminal dst/joints and must not
                // release them.
                if (new_terminal_joint >= 0)
                    to_route_tile->cb.joint_busy.nodes.setBit(new_terminal_joint);
                if (!terminal_extension)
                    shared_route.back().owns_dst = false;
            }

            if (terminal_extension)
                shared_route.push_back(std::move(*terminal_extension));
            Wire pin;
            pin.from = to_route_tile->coord;
            pin.to = to_route_tile->coord;
            pin.local = selected_pin;
            pin.shared = reuse_exact_local;
            fillTilePinEndpoint(pin, *task.to, task.to_port,
                                   fpga::TILE_PIN_INPUT);
            shared_route.push_back(std::move(pin));
            task.to->wires.emplace_back(std::move(shared_route));
            size_t binding_index = fpga::attachNetRoute(
                *task.net, *task.to, task.to->wires.size() - 1, task.from,
                task.to, task.from_port, task.to_port, task.net_name);
            fpga::registerNetRouteTiles(*task.net, task.to->wires.back(),
                                        binding_index);
            PNR_LOG3("ROUT",
                     "routeFanoutTask shared terminal reuse: net='{}', "
                     "tile=({},{}), local={}, exact_local={}",
                     task.net_name, to_route_tile->coord.x,
                     to_route_tile->coord.y, selected_pin, reuse_exact_local);
            return true;
        }

    }

    return false;
}

// Complete a matching Fanout through its placed driver's existing Grounding.
// Called by RouteDesign::routeFanoutConnection() and reuseCompletedMovedInput().

// Borrow an exact Grounding path already owned by the same physical source.
// Called by RouteDesign::sinkMoving() for a reached candidate at a leased input.
std::vector<Wire> route_detail::borrowCompleteTerminal(
    const RouteDesign::RouteTask &task, Tile &tile, int dst, int pin,
    absl::FunctionRef<bool(rtl::Inst *)> moved_endpoint)
{
    std::vector<Wire> borrowed;
    if (!tile.cb_type || !tile.isPinNodeLeased(pin))
        return borrowed;
    auto owner_matches = [&](const fpga::NetRouteRef &owner)
    {
        if (!owner.net ||
            owner.binding_index >= owner.net->routes.size())
            return false;
        auto &binding = owner.net->routes[owner.binding_index];
        const auto *route = fpga::routeBindingStorage(binding);
        return samePhysicalSource(binding.from, binding.from_port,
                                  task.from,
                                  task.from_port) &&
               !moved_endpoint(binding.from) &&
               !moved_endpoint(binding.to) && route &&
               routeIsComplete(*route);
    };

    auto leased_by_source = [&](fpga::CBNodeNameType type, int node)
    {
        return node >= 0 && node < CB_MAX_NODES &&
               fpga::congestionNodeMask(tile.cb, type).testBit(node) &&
               fpga::allNetOwnersMatch(tile, type, node, owner_matches,
                                       false);
    };

    if (!leased_by_source(fpga::CB_NODE_DST, dst) ||
        !leased_by_source(fpga::CB_NODE_LOCAL, pin))
        return borrowed;
    const auto owners = fpga::findNetOwnersByNode(
        tile, fpga::CB_NODE_LOCAL, pin, false);
    for (const auto &owner : owners)
    {
        if (!owner_matches(owner))
            return std::vector<Wire>{};
        auto &binding = owner.net->routes[owner.binding_index];
        const auto *route = fpga::routeBindingStorage(binding);
        if (route->size() < 3)
            return std::vector<Wire>{};
        const Wire &last = route->back();
        if (last.type != Wire::WIRE_TILE_PIN ||
            last.endpoint().pin_dir != fpga::TILE_PIN_INPUT || last.local != pin ||
            !sameCoord(last.to, tile.coord))
            return std::vector<Wire>{};
        size_t start = route->size() - 2;
        const Wire &terminal = (*route)[start];
        if (terminal.type == Wire::WIRE_CROSSBAR)
        {
            if (terminal.jump >= 0 || terminal.local != dst ||
                !sameCoord(terminal.from, tile.coord) ||
                !sameCoord(terminal.to, tile.coord))
                return std::vector<Wire>{};
            bool mapped = false;
            for (const auto &entry : pnr::localSearchEntries(*(tile.cb_type), pin))
                mapped |= entry.dst == dst &&
                          entry.joint == terminal.joint &&
                          entry.joint2 == terminal.joint2;
            if (!mapped ||
                (terminal.joint >= 0 &&
                 !leased_by_source(fpga::CB_NODE_JOINT,
                                   terminal.joint)) ||
                (terminal.joint2 >= 0 &&
                 !leased_by_source(fpga::CB_NODE_JOINT,
                                   terminal.joint2)))
                return std::vector<Wire>{};
        }

        else if (terminal.type == Wire::WIRE_ROUTE_EDGE)
        {
            if (terminal.to_node_type != fpga::CB_NODE_LOCAL ||
                terminal.to_node != pin ||
                !sameCoord(terminal.to, tile.coord))
                return std::vector<Wire>{};
            while ((*route)[start].from_node_type != fpga::CB_NODE_DST)
            {
                if (start == 0 ||
                    (*route)[start - 1].type != Wire::WIRE_ROUTE_EDGE ||
                    !sameCoord((*route)[start - 1].to,
                               (*route)[start].from) ||
                    (*route)[start - 1].to_node_type !=
                        (*route)[start].from_node_type ||
                    (*route)[start - 1].to_node !=
                        (*route)[start].from_node)
                    return std::vector<Wire>{};
                --start;
            }

            if ((*route)[start].from_node != dst ||
                !sameCoord((*route)[start].from, tile.coord))
                return std::vector<Wire>{};
            for (size_t i = start; i + 1 < route->size(); ++i)
                if ((*route)[i].type != Wire::WIRE_ROUTE_EDGE ||
                    (i > start && (*route)[i].from_node_type !=
                                      fpga::CB_NODE_JOINT) ||
                    (i + 2 < route->size() &&
                     (*route)[i].to_node_type != fpga::CB_NODE_JOINT) ||
                    (i + 2 == route->size() &&
                     (*route)[i].to_node_type != fpga::CB_NODE_LOCAL) ||
                    !sameCoord((*route)[i].from, tile.coord) ||
                    !sameCoord((*route)[i].to, tile.coord) ||
                    !numericRouteEdgeExists((*route)[i]) ||
                    !leased_by_source(static_cast<fpga::CBNodeNameType>(
                                          (*route)[i].to_node_type),
                                      (*route)[i].to_node))
                    return std::vector<Wire>{};
        }

        else
        {
            return std::vector<Wire>{};
        }

        if (start == 0)
            return std::vector<Wire>{};
        const Wire &prefix_end = (*route)[start - 1];
        const bool connected =
            (prefix_end.type == Wire::WIRE_CROSSBAR &&
             prefix_end.jump >= 0 && prefix_end.dst == dst &&
             sameCoord(prefix_end.to, tile.coord)) ||
            (prefix_end.type == Wire::WIRE_ROUTE_EDGE &&
             prefix_end.to_node_type == fpga::CB_NODE_DST &&
             prefix_end.to_node == dst &&
             sameCoord(prefix_end.to, tile.coord));
        if (!connected)
            return std::vector<Wire>{};
        if (borrowed.empty())
        {
            borrowed.assign(route->begin() +
                                static_cast<std::ptrdiff_t>(start),
                            route->end() - 1);
            Wire endpoint;
            endpoint.from = endpoint.to = tile.coord;
            endpoint.local = pin;
            fillTilePinEndpoint(endpoint, *task.to,
                                   task.to_port,
                                   fpga::TILE_PIN_INPUT);
            borrowed.push_back(std::move(endpoint));
            for (Wire &wire : borrowed)
            {
                wire.shared = true;
                wire.owns_dst = false;
                wire.owns_landing = false;
            }

        }

    }

    return borrowed;
}

} // namespace pnr
