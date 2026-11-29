#include "RouteFanouts.h"
#include "RouteDesign.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "Docking.h"
#include "LocalSearch.h"
#include "FullSearch.h"
#include "RouteRepair.h"
#include "RouteDiagnostic.h"
#include "RoutePreemption.h"
#include "RouteSource.h"
#include "Tech.h"
#include "TraceRouteForward.h"
#include "Wire.h"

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
// Called by RouteDesign::moveUnfinishedCellImpl(), RouteDesign::moveUnfinishedTrunkImpl(),
// collectIncompleteIncidentRouteTasks() and collectIncompleteRouteTasks().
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
// Called by RouteDesign::moveUnfinishedCellImpl(), RouteDesign::routeFanoutConnection() and traceMovingConnection().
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

// Relocation can leave a private prefix aimed at the previous location while a completed sibling already supplies the new shared control pin.
// Called by RouteDesign::routeNetTaskImpl().
//
// Consult live terminal owners before continuing that prefix. attachNetRoute publishes the shared replacement
// before releasing the obsolete private leases.
bool reuseCompletedDestinationInput(RouteDesign::RouteTask &task)
{
    if (!task.net || !task.from || !task.to || !task.to->tile.peer)
        return false;
    const auto found = task.net->findRouteBinding(
        task.from, task.to, task.from_port, task.to_port, task.net_name);
    if (found.index < task.net->routes.size())
    {
        const auto *stored = fpga::routeBindingStorage(task.net->routes[found.index]);
        if (stored && routeIsComplete(*stored))
            return false;
    }

    const auto targets = routeTileCandidates(*task.to, task.to_port, false);
    RouteDesign::FanoutBranchIndex completed_input;
    for (Tile *tile : targets)
    {
        if (!tile)
            continue;
        const NodeMask occupied =
            routeTileInputNodes(*tile, *task.to, task.to_port) &
            (tile->pin_state.leased_nodes | tile->cb.local_busy.local);
        occupied.for_each_set_bit(
            [&](int pin)
            {
                for (const auto &owner :
                     fpga::findNetOwnersByNode(*tile, fpga::CB_NODE_LOCAL, pin))
                {
                    if (!owner.net ||
                        owner.binding_index >= owner.net->routes.size())
                        continue;
                    auto &binding = owner.net->routes[owner.binding_index];
                    const auto *base = fpga::routeBindingStorage(binding);
                    if (!samePhysicalSource(binding.from, binding.from_port,
                                            task.from, task.from_port) ||
                        !base || base->size() < 2 || !routeIsComplete(*base) ||
                        base->back().type != Wire::WIRE_TILE_PIN ||
                        base->back().local != pin ||
                        !sameCoord(base->back().from, tile->coord))
                        continue;
                    completed_input.endpoints_by_tile[tile].push_back(
                        RouteDesign::FanoutEndpointIndexEntry{
                            binding.owner, binding.route_index,
                            base->size() - 1});
                }

                return false;
            });
    }

    return attachSharedDestinationLocalFanout(task, completed_input, targets);
}

// Count the free exits that can fork from this Tile's connected DST.
// Called by RouteDesign::routeFanoutConnection() and fanoutBranchStarts().
// Exits from the same DST can have different bridge and SRC lease states.
int countAvailableForkExits(Tile &tile, int dst_node,
                            const std::string &incoming_wire,
                            bool exact_count = true)
{
    if (!tile.cb_type || dst_node < 0)
    {
        return 0;
    }

    const std::vector<uint16_t> *src_nodes =
        pnr::Docking::srcNodes(*(tile.cb_type), fpga::CB_NODE_DST, dst_node);
    if (!src_nodes)
    {
        return 0;
    }

    int count = 0;
    for (uint16_t src_node : *src_nodes)
    {
        int joint = -1;
        int joint2 = -1;
        if (!tile.cb_type->canJump(dst_node, src_node, src_node, joint,
                                   &joint2))
        {
            continue;
        }

        // Count the same unblocked sources used by tracing, without copying
        // state.
        if (pnr::canLeaseExistingDestinationFork(tile.cb, dst_node, src_node,
                                                 joint, joint2))
        {
            ++count;
            // Branch ordering uses only none/fallback/preferred. Once preferred
            // is proven, further counting cannot change that decision. This
            // does not restrict the SRC alternatives explored by the actual
            // router.
            if (!exact_count && pnr::fanoutBranchIsPreferred(count))
                break;
        }

    }

    return count;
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
                *target.tile, target.dst_node, target.dst_wire);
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

    if (!removed)
    {
        releaseRouteFragments(*existing_route);
        removed = true;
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

// Prepare one Fanout task for the batch or defer it until its trunk exists.
// Called by RouteDesign::routeTaskBatch().
bool RouteDesign::prepareFanoutBatchTask(RouteTask &task, RouteBatchResult &result)
{
    // The outer scheduler sends a demoted trunk back to Basic.
    if (!task.fanout)
        return false;

    if (prepareRouteTaskEndpoints(task, false))
    {
        logRouteTaskDecision(
            "batch.fanout.passthrough", task,
            "reused and retargeted tile-local passthrough before Fanout assertion");
    }

    task.endpoints_prepared = true;
    const bool has_complete_seed = sourceTreeHasCompleteExit(*task.from, task.from_port);
    const auto *route = findBoundRoute(task.net, task.from, task.to, task.from_port,
                                       task.to_port, task.net_name);
    if (!(route && fpga::hasRouteGaps(*route)) &&
        pnr::fanoutWaitsForGenericSeed(true, task.fanout,
                                      route && routeIsComplete(*route),
                                      has_complete_seed))
    {
        if (hasCutRoutes())
        {
            // Endpoint retargeting removed the root. Establish its replacement
            // before repairing the other branches.
            task.fanout = false;
        }

        else
        {
            logRouteTaskDecision("batch.fanout.defer_missing_seed", task,
                                 "fanout task waits until Generic creates a routed source exit");
            fanout_route_todo.push_back(std::move(task));
            task.remove_after_pass = true;
            ++result.deferred_fanout;
            return false;
        }

    }

    return true;
}

// Route one Fanout and complete repairs for any displaced bindings.
// Called by RouteDesign::routeNetTaskImpl(), with calls in 2.2_trace_forward.cpp, 6.1_close_nearby_gap.cpp,
// 7.0_moving_destination_find_branch.cpp, 8.2_moving_source_fix_inputs.cpp, arena_test.cpp,
// fanout_docking_owner.cpp, fanout_numeric_seed.cpp and moving_test.cpp,
// also exercised by 6.3_repair_shared_input_from_fork.cpp.
bool RouteDesign::routeFanoutTask(RouteTask &task, int depth, MovingForwardProbe probe)
{
    BlockingRouteRepair repair(*this, task, moving_stage || moving_trunks_stage);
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
        {
            existing_route->clear();
            discarded = true;
        }

        if (discarded)
        {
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

    // Incremental calls yield after a private hop is removed. Completion-only
    // callers must resume the parent here, not report that yield as failure.
    while (existing_route && !existing_route->empty())
    {
        if (routeStageSearchCancelled())
            return false;
        ++route_stats.continuation_attempts;
        if (task.fanout_branch_attempt >= fanout_branch_retry_limit)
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
                if (task.fanout_branch_attempt >= fanout_branch_retry_limit)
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
            if (task.fanout_branch_attempt >= fanout_branch_retry_limit)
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
        int score = 0;
        rtl::Inst *prefix_owner = nullptr;
        size_t prefix_route_index = std::numeric_limits<size_t>::max();
        size_t prefix_size = 0;
    };

    route_iteration_budget = iteration_limit;

    std::vector<BranchPoint> branches;
    std::vector<BranchPoint> fallback_branches;
    std::vector<BranchPoint> source_branches;
    std::unordered_map<Tile *, NodeMask> source_starts;
    std::vector<Tile *> to_route_tiles =
        routeTileCandidates(*task.to, task.to_port, false);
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
                    routeDistance(tile->coord, task.to->tile->coord),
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
    // Complete-only routing must collect every branch it can try in this call.
    size_t desired_candidates = branch_index.branches.size();
    if (!complete_routes_only)
    {
        const size_t retry_skip =
            std::min(task.fanout_branch_offset, desired_candidates);
        desired_candidates =
            std::min(desired_candidates,
                     max_fanout_branch_attempts_per_task + retry_skip);
    }

    auto collect_indexed_branch = [&](size_t indexed_branch_number)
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
            *target_tile, target_dst, target_wire,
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
            pnr::Docking::srcNodes(*target_tile->cb_type, fpga::CB_NODE_DST,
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
            routeDistance(target_tile->coord, task.to->tile->coord),
            indexed_branch.owner,
            indexed_branch.route_index,
            indexed_branch.prefix_size};
        if (at_destination || pnr::fanoutBranchIsPreferred(free_exits))
        {
            branches.push_back(std::move(candidate));
        }

        else
        {
            candidate.score += 10000;
            fallback_branches.push_back(std::move(candidate));
        }

    };

    std::vector<std::vector<size_t>> branches_by_use;
    for (size_t indexed_branch_number = 0;
         indexed_branch_number < branch_index.branches.size();
         ++indexed_branch_number)
    {
        Tile *tile = branch_index.branches[indexed_branch_number].tile;
        if (!tile)
        {
            continue;
        }

        const auto used = branch_index.forks_by_tile.find(tile);
        const size_t count =
            used == branch_index.forks_by_tile.end() ? 0 : used->second;
        if (branches_by_use.size() <= count)
        {
            branches_by_use.resize(count + 1);
        }

        branches_by_use[count].push_back(indexed_branch_number);
    }

    // Advance through the trunk, then completed sibling branches, before
    // reusing a Tile. Stable index order follows the connected tree from its
    // source; usage buckets prevent every suffix choosing the same nearest CB.
    // This visits indexed nodes only, without a grid scan or per-task sort.
    for (const std::vector<size_t> &use_bucket : branches_by_use)
    {
        for (size_t indexed_branch_number : use_bucket)
        {
            collect_indexed_branch(indexed_branch_number);
            if (branches.size() >= desired_candidates)
            {
                break;
            }

        }

        // A low-capacity unused Tile precedes a heavily used Tile, but within
        // this usage tier retain the preference for more free exits.
        branches.insert(branches.end(),
                        std::make_move_iterator(fallback_branches.begin()),
                        std::make_move_iterator(fallback_branches.end()));
        fallback_branches.clear();
        if (branches.size() >= desired_candidates)
        {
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
                "local={} '{}' dst_wire='{}' score={} shared_prefix={}",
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
                branch.dst_wire, branch.score, branch.prefix_size);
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

    ++route_stats.new_attempts;

    size_t branch_target_pairs = branches.size() * to_route_tiles.size();
    const int fanout_attempt_limit = static_cast<int>(std::min<size_t>(
        branch_target_pairs,
        complete_routes_only
            ? static_cast<size_t>(std::numeric_limits<int>::max())
            : max_fanout_branch_attempts_per_task));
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

    // Each branch first searches for a free route. If the path needs
    // preemption, only that branch's Takeoff or the sink's Grounding qualifies.
    int fanout_attempt_budget = fanout_attempt_limit;
    size_t fanout_docking_budget = route_detail::fixed_trace_budget *
        dockingHopLimit(isIOBEndpoint(*task.to) ? 12 : fpga::GROUNDING_RADIUS);
    for (size_t branch_index = 0; branch_index < branches.size();
         ++branch_index)
    {
        const BranchPoint &branch = branches[branch_index];
        for (size_t target_index = 0; target_index < to_route_tiles.size();
             ++target_index)
        {
            Tile *to_route_tile = to_route_tiles[target_index];
            if (fanout_attempt_budget <= 0)
            {
                break;
            }

            if (routeStageSearchCancelled())
            {
                fanout_attempt_budget = 0;
                break;
            }

            --fanout_attempt_budget;
            if (!branch.tile || !to_route_tile)
            {
                continue;
            }

            if (!branch_prefix(branch))
            {
                continue;
            }

            ++fanout_attempts_used;
            std::vector<Wire> wire;
            bool attempt_complete = false;
            NodeMask pin_nodes =
                to_route_tile ? routeTileInputNodes(*to_route_tile,
                                                    *task.to, task.to_port)
                              : NodeMask{};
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
            const auto *retained = branch_prefix(branch);
            if (!retained)
                continue;
            if (!route_detail::traceFixedConnection(
                    *branch.tile, *to_route_tile, branch.local, *task.to,
                    task.to_port, wire, fanout_depth_limit,
                    branch.start_from_dst, branch.dst_wire,
                    &attempt_complete, &route_stats, this, task.net, true,
                    task.from, task.from_port, task.net_name, pin_nodes,
                    debug_fanout_route, nullptr, allow_preempt,
                    allow_preempt && task.fanout, nullptr,
                    std::span<const Wire>(*retained).first(
                        branch.prefix_size), &fanout_docking_budget))
            {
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

                continue;
            }

            if (wire.empty())
            {
                if (debug_fanout_net)
                {
                    PNR_LOG1("ROUT", "routeFanoutTask debug attempt "
                                     "produced empty wire");
                }

                continue;
            }

            if (!commit_fanout_route(branch, wire, attempt_complete))
            {
                releaseRouteFragments(wire);
                continue;
            }

            --route_recursion_budget;
            return attempt_complete;
        }

        if (fanout_attempt_budget <= 0)
        {
            break;
        }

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

// Index a net under its physical driver and port for later branch lookup.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::enqueueRouteTask(),
// RouteDesign::moveUnfinishedCellImpl(), RouteDesign::routeDesign(), RouteDesign::routeNetTaskImpl() and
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
// Called by RouteDesign::collectMovingSourceTasks(), RouteDesign::moveInputSources(),
// RouteDesign::moveUnfinishedCellImpl(), RouteDesign::moveUnfinishedTrunkImpl(),
// RouteDesign::movingInputTasks(), RouteDesign::movingSourceTrunksComplete(),
// RouteDesign::normalizeMovingQueue(), RouteDesign::performMovingRelocation(),
// RouteDesign::prepareFanoutBatchTask(), RouteDesign::repairCutRoute(), RouteDesign::routeDesign() and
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

// Reuse a source-connected branch that can enter another mapped sink input.
// Called by RouteDesign::repairTaskGapsImpl(), RouteDesign::routeFanoutConnection() and reuseCompletedDestinationInput().
bool pnr::attachSharedDestinationLocalFanout(
    RouteDesign::RouteTask &task,
    const RouteDesign::FanoutBranchIndex &branch_index,
    const std::vector<Tile *> &to_route_tiles)
{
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
            Wire numeric_terminal;
            bool append_numeric_terminal = false;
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
                                (to_route_tile->cb.local_busy.local & pin_bit) !=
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
                            reachable = cb.dst_local.get(node).local;
                        else if (kind == fpga::CB_NODE_JOINT)
                            reachable = cb.joint_local.get(node).local;
                        else if (kind == fpga::CB_NODE_LOCAL)
                            reachable = cb.local_local.get(node).local;
                        else
                            continue;
                        NodeMask free_pins =
                            reachable & pin_nodes &
                            ~to_route_tile->cb.local_busy.local &
                            ~to_route_tile->pin_state.leased_nodes;
                        if (free_pins == NodeMask{} ||
                            !fpga::congestionNodeMask(to_route_tile->cb, kind)
                                 .testBit(node))
                            continue;
                        // Never borrow a detached tail or a node driven by
                        // another signal.
                        if (std::any_of(base.begin(), base.begin() + end - 1,
                                        [](const Wire &w)
                                        { return w.type == Wire::WIRE_GAP; }))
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
                        append_numeric_terminal = true;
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

                to_route_tile->cb.local_busy.local |= NodeMask{0, 1} << selected_pin;
                // This branch shares the terminal dst/joints and must not
                // release them.
                if (!append_numeric_terminal)
                    shared_route.back().owns_dst = false;
            }

            if (append_numeric_terminal)
                shared_route.push_back(std::move(numeric_terminal));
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

// Classify repairs that can keep their source-connected Takeoff.
// Called by RouteDesign::BlockingRouteRepair::finish().
bool pnr::routeNeedsFanoutRepair(const std::vector<Wire> *route)
{
    // A retained gap has a Takeoff even when its prefix is private (the
    // original trunk). Repair it in the current routing stage, just like a
    // shared branch; it does not need a new Generic seed or relocation of its
    // fixed endpoints.
    return route &&
           (fpga::hasRouteGaps(*route) || routeStartsWithSharedPrefix(route));
}
