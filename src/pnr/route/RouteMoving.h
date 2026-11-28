#pragma once

#include <iterator>

#include "Docking.h"
#include "RoutePreemption.h"
#include "Tile.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <ostream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace rtl
{
struct Inst;
}

namespace pnr
{

// Find the movable placement represented by a logical routing endpoint.
// Called by RouteDesign::failRouting(), RouteDesign::moveUnfinishedDestinationImpl(),
// RouteDesign::performMovingRelocation(), RouteDesign::repairTaskGapsImpl(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::routeTaskOrFail() and traceMovingConnection().
// The physical placement owner is reached through the generated endpoint's connections.
rtl::Inst *movingPlacementTarget(rtl::Inst *inst);

// Store every completed cluster member directly so later endpoint checks are cheap; route-tree invalidation explicitly clears these marks when needed.
// Called by RouteDesign::moveUnfinishedCellImpl(), RouteDesign::performMovingRelocation(),
// RouteDesign::preemptGroundingTerminal(), RouteDesign::preemptTakeoff() and
// RouteDesign::sourceTreeTouchesFinishedInst().
bool movingInstIsFinished(const std::unordered_set<uintptr_t> &finished,
                          const rtl::Inst *inst);

// State shared by the Moving source and destination scheduler passes.
template <typename Task>
struct MovingStageState
{
    int passes = 0;
    int placement_passes = 0;
    bool placement_has_completion = false;
    int relocation_epoch = 0;
    std::unordered_map<uintptr_t, int> blocked_until_epoch;
    std::vector<Task> source_retry_todo;
    bool relocate_next = false;
    bool force_incident_relocation = false;
    size_t incident_retries = 0;
    size_t source_prefix_releases_since_generic = 0;
    size_t source_moves_since_generic = 0;
    size_t source_changed_routes_since_generic = 0;
    bool source_generic_routing_pending = false;
    int no_completion_passes = 0;
    rtl::Inst *cached_focus = nullptr;
    std::unordered_set<rtl::Inst *> cached_endpoints;
    int last_cooldown_clear_epoch = -1;
    int cooldown_clears_without_move = 0;
};

// Expand a Moving placement cluster through generated tile-local endpoint links.
// Called by RouteDesign::moveUnfinishedCellImpl() and RouteDesign::performMovingRelocation(), with calls in routing_test.cpp.
// New neighbors extend the cluster and may in turn expose further dependent endpoints.
//
// The growing-index traversal includes complete chains without duplicating members.
template <typename Member, typename NeighborFn>
void appendMovingEndpointChain(std::vector<Member> &cluster,
                               NeighborFn &&neighbors)
{
    for (size_t member_index = 0; member_index < cluster.size(); ++member_index)
    {
        for (Member neighbor : neighbors(cluster[member_index]))
        {
            if (neighbor != Member{} &&
                std::find(cluster.begin(), cluster.end(), neighbor) ==
                    cluster.end())
            {
                cluster.push_back(neighbor);
            }

        }

    }

}

// Relocation can replace generated tile-local endpoints while retaining the same focus pointer, so pointer identity alone cannot validate this cache.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
template <typename Focus, typename EndpointSet>
void invalidateMovingEndpointCache(Focus *&cached_focus,
                                   EndpointSet &cached_endpoints)
{
    cached_focus = nullptr;
    cached_endpoints.clear();
}

// Rehome generated endpoint chains in dependency order without sorting them.
// Called by RouteDesign::moveUnfinishedCellImpl(), with calls in routing_test.cpp.
// An endpoint can become placeable only after another endpoint succeeds on an earlier pass.
//
// A full pass with no successful placement proves the remaining chain blocked.
template <typename Member, typename TryFn>
bool resolveMovingEndpointDependencies(std::vector<Member> &endpoints,
                                       TryFn &&try_endpoint)
{
    std::vector<bool> done(endpoints.size(), false);
    size_t remaining = endpoints.size();
    while (remaining != 0)
    {
        bool progress = false;
        for (size_t index = 0; index < endpoints.size(); ++index)
        {
            if (done[index] || !try_endpoint(endpoints[index]))
            {
                continue;
            }

            done[index] = true;
            --remaining;
            progress = true;
        }

        if (!progress)
        {
            return false;
        }

    }

    return true;
}

// Synchronous input repair uses endpoint preemption only in a focused move or during Moving Trunks.
// Used in routing_test.cpp.
inline bool immediateMovingInputMayPreempt(bool preemption_enabled,
                                           bool moving_trunks,
                                           bool has_moving_focus)
{
    return preemption_enabled && (moving_trunks || has_moving_focus);
}

// Moving computes its complete endpoint closure once per focus.
// Called by allIncidentRoutesComplete() and collectIncompleteIncidentRouteTasks(), with calls in moving_test.cpp.
//
// Binding audits then use only constant-time membership checks over that closure.
template <typename Binding, typename Contains>
bool routeBindingTouchesKnownEndpoint(const Binding &binding,
                                      Contains &&contains)
{
    return (binding.from && contains(binding.from)) ||
           (binding.to && contains(binding.to));
}

// Decide whether the packing trace should record this placement candidate.
// Called by RouteDesign::moveUnfinishedCellImpl(), with calls in routing_test.cpp.
inline bool movingPackingTraceEnabled(bool detailed, long bytes)
{
    // Keep every candidate decision, including those beyond the former 1 MiB
    // cutoff. Only an unavailable stream position disables automatic tracing.
    return detailed || bytes >= 0;
}

// Basic hands only unresolved trunks to Moving Trunks.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
// Each trunk task carries its own retry flags and source endpoint.
//
// Deferred suffixes stay parked until every trunk has a complete physical source exit.
template <typename Task>
size_t prepareMovingSourceTasks(std::vector<Task> &trunk_tasks)
{
    for (Task &task : trunk_tasks)
    {
        task.fanout = false;
    }

    return trunk_tasks.size();
}

// Moving Trunks docks its reverse search to an incomplete Generic prefix.
// Called by RouteDesign::tryCompleteMovingSourcePrefix(), with calls in moving_test.cpp and routing_test.cpp.
//
// Complete routes need no routing and empty routes provide no anchor.
inline bool movingSourceUsesBackwardAnchor(bool has_route, bool route_complete)
{
    return has_route && !route_complete;
}

// An incomplete prefix is released only after reverse routing has failed to dock to every retained anchor; a successful dock preserves it.
// Used in moving_test.cpp and routing_test.cpp.
inline bool movingSourceReleasesPrefixAfterDockMiss(bool has_anchor,
                                                    bool docked)
{
    return has_anchor && !docked;
}

// Moving Trunks is a mandatory barrier: neither a focused relocation nor a deferred trunk may survive when the scheduler releases Fanout work.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool movingSourcesReachedZero(size_t active_trunks,
                                     size_t deferred_trunks, bool has_focus)
{
    return active_trunks == 0 && deferred_trunks == 0 && !has_focus;
}

// Both moving stages begin with relocation.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp and routing_test.cpp.
//
// Moving Trunks must run its destination-to-source route probe before another generic trunk retry.
inline bool movingStageStartsWithRelocation(bool moving_trunks, bool has_tasks)
{
    (void)moving_trunks;
    return has_tasks;
}

// Both moving stages finish one focused endpoint before selecting the next.
// Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool movingRelocatesImmediatelyAfterFocus(bool moving_trunks)
{
    (void)moving_trunks;
    return true;
}

// Source relocation uses small route-first batches so Generic routing can consume newly freed capacity before another large group is displaced.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
inline size_t movingSourceRelocationBatchLimit(int move_attempt_limit,
                                               size_t pending_sources)
{
    size_t design_quantum =
        static_cast<size_t>(std::max(1, move_attempt_limit));
    size_t batch_quantum =
        std::max<size_t>(8, std::min<size_t>(64, design_quantum / 80));
    return std::min(pending_sources, batch_quantum);
}

// Sparse late-stage queues may require many rejected probes per accepted move.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
//
// Bound attempts as well as successes so routing passes retain stage time.
inline size_t movingSourceRelocationAttemptLimit(size_t relocation_limit,
                                                 size_t pending_sources)
{
    return std::min(pending_sources, relocation_limit);
}

// Basic handoff removes stale prefixes once; incremental Moving Trunks routing must retain every newly committed prefix across later passes.
// Used in moving_test.cpp.
inline bool movingSourceRetainsPrefix(bool has_partial_prefix)
{
    return has_partial_prefix;
}

// Route-first source placement may use any tile reached by the bounded reverse frontier; candidate buckets still examine positions nearest the old source first.
// Used in docking_test.cpp and moving_test.cpp.
inline int movingSourcePlacementRadius()
{
    return -1;
}

// Bound source-placement growth and retained-output docking.
// Called by RouteDesign::tryCompleteMovingSourcePrefix(), with calls in docking_test.cpp and moving_test.cpp.
//
// Fixed-driver input repair uses ordinary completion's hop bound. Count hops, not tiles.
inline int movingSourceSearchDepth()
{
    return 10;
}

// Examine all route-guided placements within the depth-limited search.
// Used in docking_test.cpp and moving_test.cpp.
//
// Zero disables a separate placement-probe count limit.
inline size_t movingSourceProbeLimit()
{
    return 0;
}

// Generic routing is amortized over meaningful topology changes instead of rescanning the complete unfinished queue after one rejected relocation batch.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
inline bool movingSourceGenericRoutingDue(size_t released_prefixes,
                                          size_t source_moves,
                                          size_t changed_routes,
                                          size_t pending_tasks = 0)
{
    // Preempted work must reach the normal queue merge even when fewer than
    // one batch of sources remains. The Generic pass is still chunk-bounded.
    return pending_tasks != 0 || released_prefixes >= 256 ||
           source_moves >= 32 || changed_routes >= 1024;
}

// Relocation may finish the last trunk without a routing pass.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
//
// Fall through once in that case so stage handoff releases deferred fanouts before exit.
inline bool movingRelocationCanContinue(bool requested, bool active_work,
                                        bool deferred_work, bool pending_work)
{
    return requested && !pending_work && (active_work || deferred_work);
}

// Prefixes rejected immediately after their producing routing chunk are cleanup from that chunk; only an initial independent sweep exposes new work.
// Used in moving_test.cpp.
inline size_t movingSourceReleaseCount(size_t released_prefixes,
                                       bool follows_routing)
{
    return follows_routing ? 0 : released_prefixes;
}

// Process a rotating Generic routing chunk so large Moving Trunks worksets return promptly to reverse-anchor and route-guided placement probes.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
inline size_t movingSourceGenericTaskLimit(size_t pending_tasks)
{
    return std::min<size_t>(pending_tasks, 4096);
}

// Moving Trunks rebuilds every unfinished trunk from its destination.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
//
// A committed partial prefix is not completion and must not suppress relocation.
inline bool movingSourceRouteGuidedTaskNeedsRelocation(bool route_complete)
{
    return !route_complete;
}

// An exhausted Moving task is a routing failure, in either routing stage.
// Used in moving_test.cpp.
//
// Candidate retries belong inside the same search, never in another task's turn. Even a bounded/retryable
// failure must not escape the stage boundary.
inline bool movingFailureRequiresExit(bool move_succeeded,
                                      bool candidate_retryable = false)
{
    (void)candidate_retryable;
    return !move_succeeded;
}

// A tile-local void connection is implemented by the packed element chain and must not consume a fabric input terminal during source-placement preflight.
// Used in moving_test.cpp.
inline bool movingSourceInputNeedsFabricTerminal(bool has_driver,
                                                 bool is_void_net)
{
    return has_driver && !is_void_net;
}

// An input owns its retained prefix even before it reaches the sink.
// Used in docking_test.cpp and moving_test.cpp.
//
// Sibling anchors still need complete routes, and moving a driver invalidates both.
inline bool movingInputMayReuseRoute(bool own_input, bool complete,
                                     bool source_moves, bool sink_moves)
{
    return (own_input || complete) && !source_moves &&
           (!sink_moves || own_input);
}

// Generated distributed endpoints implement a constant value, not the logical constant's cell identity.
// Used in moving_test.cpp.
//
// Ordinary drivers retain exact identity.
inline bool movingSourceInputOwnerMatches(bool constant_input, bool input_one,
                                          bool distributed_owner,
                                          bool owner_one,
                                          bool same_physical_source)
{
    return constant_input ? distributed_owner && input_one == owner_one
                          : !distributed_owner && same_physical_source;
}

// A live pin lease may be reused only when a routed binding from the same physical driver owns it; placement reservation metadata alone is not enough.
// Used in moving_test.cpp.
inline bool movingSourceInputTerminalAvailable(bool pin_leased,
                                               bool candidate_reserved,
                                               bool same_driver,
                                               bool live_same_driver_owner)
{
    return !candidate_reserved &&
           (!pin_leased || (same_driver && live_same_driver_owner));
}

// A bounded probe window is incomplete while candidates or unexpanded free nodes remain.
// Used in moving_test.cpp.
//
// Discovered candidate count is not the whole search space.
inline bool movingSourceProbeWindowHasRemaining(size_t candidate_count,
                                                size_t offset, size_t scanned,
                                                size_t remaining_frontier = 0)
{
    return remaining_frontier != 0 ||
           (offset < candidate_count && scanned < candidate_count - offset);
}

// The original placement occupies one history entry but is not a failed alternative and therefore must not expand the first relocation radius.
// Used in moving_test.cpp.
inline size_t movingTriedAlternativeCount(size_t tried_placements)
{
    return tried_placements == 0 ? 0 : tried_placements - 1;
}

// A source placement needs batch relocation only when it owns no committed takeoff and its current output local exposes no free concrete takeoff.
// Called by RouteDesign::movingSourceNeedsRelocation(), with calls in moving_test.cpp.
inline bool movingSourceNeedsRelocation(bool has_committed_takeoff,
                                        bool has_free_takeoff)
{
    return !has_committed_takeoff && !has_free_takeoff;
}

// Park an exhausted source focus for the next fair scheduler cycle.
// Called by RouteDesign::restoreMovingDeferredTasks(), with calls in routing_test.cpp.
//
// Current deferred sources remain ahead of it and therefore receive one slice first.
template <typename Task>
void deferMovingSourceRetry(std::vector<Task> &retry_tasks,
                            std::vector<Task> &active_tasks)
{
    retry_tasks.insert(retry_tasks.end(),
                       std::make_move_iterator(active_tasks.begin()),
                       std::make_move_iterator(active_tasks.end()));
    active_tasks.clear();
}

// Begin another source cycle only after the current deferred source pool has been consumed, preventing a blocked focus from starving unrelated sources.
// Called by RouteDesign::performMovingRelocation(), with calls in routing_test.cpp.
template <typename Task>
bool activateMovingSourceRetryCycle(std::vector<Task> &deferred_tasks,
                                    std::vector<Task> &retry_tasks)
{
    if (!deferred_tasks.empty() || retry_tasks.empty())
    {
        return false;
    }

    deferred_tasks.swap(retry_tasks);
    return true;
}

// Source routing operates on the complete trunk workset.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
//
// Destination-style one-focus activation would turn a fair retry cycle into thousands of passes.
template <typename Task>
bool activateMovingSourceWorkset(std::vector<Task> &active_tasks,
                                 std::vector<Task> &deferred_tasks)
{
    if (!active_tasks.empty() || deferred_tasks.empty())
    {
        return false;
    }

    active_tasks.swap(deferred_tasks);
    return true;
}

// Widen route-first reverse search only after both its numeric frontier and placement window are exhausted; every retry remains independently bounded.
// Used in moving_test.cpp.
inline size_t nextMovingSourceExpansionBudget(size_t current,
                                              bool frontier_exhausted,
                                              bool probes_exhausted,
                                              size_t maximum)
{
    if (!frontier_exhausted || !probes_exhausted || current >= maximum)
    {
        return current;
    }

    return std::min(maximum, current * 2);
}

// Starting a focused move replaces incident routes, but every unrelated task from both the old deferred queue and active queue must survive the rebuild.
// Used in routing_test.cpp.
// Deferred and active tasks must be matched individually against the current focus.
template <typename Task, typename IsIncident>
void retainNonFocusMovingTasks(std::vector<Task> &deferred_tasks,
                               const std::vector<Task> &active_tasks,
                               IsIncident &&is_incident)
{
    std::vector<Task> retained;
    retained.reserve(deferred_tasks.size() + active_tasks.size());
    for (Task &task : deferred_tasks)
    {
        if (!is_incident(task))
        {
            retained.push_back(std::move(task));
        }

    }

    for (const Task &task : active_tasks)
    {
        if (!is_incident(task))
        {
            retained.push_back(task);
        }

    }

    deferred_tasks = std::move(retained);
}

// Keep pending deferred branches when their source or sink becomes the focus.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
// Each task has distinct endpoints and completion state that require individual checks.
template <typename Task, typename IsIncident, typename IsStaleDeferred>
size_t appendNonFocusMovingTasks(std::vector<Task> &deferred_tasks,
                                 const std::vector<Task> &active_tasks,
                                 IsIncident &&is_incident,
                                 IsStaleDeferred &&is_stale_deferred)
{
    size_t removed = std::erase_if(deferred_tasks, is_stale_deferred);
    for (const Task &task : active_tasks)
    {
        if (!is_incident(task))
        {
            deferred_tasks.push_back(task);
        }

    }

    return removed;
}

struct MovingStageQueueCompaction
{
    size_t completed = 0;
    size_t duplicates = 0;
};

// Consolidate the queues once when Moving begins.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
// Each pending entry's flags determine whether it survives queue compaction.
//
// Completed stale entries are discarded and duplicate scheduler state is merged in expected linear time.
template <typename Task, typename IsComplete, typename Hash, typename Same,
          typename Merge>
MovingStageQueueCompaction compactMovingStageQueues(
    std::vector<Task> &active_tasks, std::vector<Task> &deferred_tasks,
    IsComplete &&is_complete, Hash &&hash, Same &&same, Merge &&merge)
{
    std::vector<Task> pending;
    pending.reserve(active_tasks.size() + deferred_tasks.size());
    pending.insert(pending.end(), std::make_move_iterator(active_tasks.begin()),
                   std::make_move_iterator(active_tasks.end()));
    pending.insert(pending.end(),
                   std::make_move_iterator(deferred_tasks.begin()),
                   std::make_move_iterator(deferred_tasks.end()));
    active_tasks.clear();
    deferred_tasks.clear();

    std::vector<Task> unique;
    unique.reserve(pending.size());
    std::unordered_map<size_t, std::vector<size_t>> buckets;
    buckets.reserve(pending.size());
    MovingStageQueueCompaction result;
    for (Task &task : pending)
    {
        if (is_complete(task))
        {
            ++result.completed;
            continue;
        }

        std::vector<size_t> &candidates = buckets[hash(task)];
        auto existing =
            std::find_if(candidates.begin(), candidates.end(), [&](size_t index)
                         { return same(unique[index], task); });
        if (existing != candidates.end())
        {
            merge(unique[*existing], task);
            ++result.duplicates;
            continue;
        }

        candidates.push_back(unique.size());
        unique.push_back(std::move(task));
    }

    active_tasks = std::move(unique);
    return result;
}

// Source-tree invalidation may return both routes incident to the moved cell and displaced sibling branches.
// Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign(), with calls in moving_test.cpp.
// Each replacement task is assigned to a queue according to its endpoints.
//
// Keep only incident work in the atomic focus.
template <typename Task, typename IsIncident, typename Defer>
size_t partitionMovingReplacementTasks(std::vector<Task> &replacement_tasks,
                                       IsIncident &&is_incident, Defer &&defer)
{
    std::vector<Task> incident_tasks;
    incident_tasks.reserve(replacement_tasks.size());
    size_t deferred = 0;
    for (Task &task : replacement_tasks)
    {
        if (is_incident(task))
        {
            incident_tasks.push_back(std::move(task));
        }

        else
        {
            defer(task);
            ++deferred;
        }

    }

    replacement_tasks = std::move(incident_tasks);
    return deferred;
}

// Fixed placement forbids relocation, not destination wire routing.
// Called by RouteDesign::performMovingRelocation(), with calls in fanout_gap_replay.cpp.
//
// Apply the same admission rule to deferred work as to the active Moving queue.
inline bool movingDeferredTaskEligible(bool moving_trunks, bool can_move,
                                       bool placed, bool fixed, bool io)
{
    return can_move || (!moving_trunks && placed && (fixed || io));
}

// A deferred scan that found only cooling-down endpoints must advance the relocation epoch and retry; otherwise Moving emits empty passes forever.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
inline bool movingDeferredScanNeedsRetry(size_t remaining_tasks,
                                         size_t cooldown_tasks)
{
    return remaining_tasks != 0 && cooldown_tasks != 0;
}

// Moving receives queues accumulated by earlier stages.
// Called by RouteDesign::retireCompletedMovingTasks().
//
// Remove bindings that became complete before relocation so the persistent pool represents work.
template <typename Task, typename IsComplete>
size_t removeCompletedMovingTasks(std::vector<Task> &tasks,
                                  IsComplete &&is_complete)
{
    size_t before = tasks.size();
    std::erase_if(tasks, is_complete);
    return before - tasks.size();
}

// Moving preserves ordinary protected trees for their dedicated owner.
// Called by RouteDesign::moveUnfinishedCellImpl(), RouteDesign::moveUnfinishedTrunkImpl() and moveTrunkSink(), with calls in routing_test.cpp.
//
// A distributed constant branch is instead rebuilt synchronously in Const mode.
inline bool movementDefersProtectedTree(bool route_protected,
                                        bool distributed_source)
{
    return route_protected && !distributed_source;
}

// Repeated focused source-tree repairs may rediscover an external sibling.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
// Merging requires comparing task identities and preserving the matching entry's state.
//
// Keep one deferred task and merge its live retry state in place.
template <typename Task, typename Same, typename Merge>
bool mergeMovingDeferredTask(std::vector<Task> &deferred, const Task &task,
                             Same &&same, Merge &&merge)
{
    for (Task &old : deferred)
    {
        if (!same(old, task))
        {
            continue;
        }

        merge(old, task);
        return false;
    }

    deferred.push_back(task);
    return true;
}

// Relocation schedules every affected incomplete binding immediately, including bindings that were already empty before the selected route was unrouted.
// Called by RouteDesign::moveUnfinishedCellImpl(), with calls in routing_test.cpp.
// Completion must be checked on each affected physical route before queuing it.
template <typename Task, typename IsComplete, typename Enqueue>
size_t enqueueIncompleteAffectedTasks(const std::vector<Task> &affected_tasks,
                                      IsComplete &&is_complete,
                                      Enqueue &&enqueue)
{
    size_t queued = 0;
    for (const Task &task : affected_tasks)
    {
        if (is_complete(task))
        {
            continue;
        }

        queued += enqueue(task) ? 1 : 0;
    }

    return queued;
}

// A relocation exists to repair its triggering binding.
// Called by RouteDesign::moveUnfinishedCellImpl(), with calls in routing_test.cpp.
//
// Put that binding first so an impossible candidate is rejected before rebuilding unrelated routes.
template <typename Task, typename SameTask>
bool prioritizeMovingTrigger(std::vector<Task> &tasks, const Task &trigger,
                             SameTask &&same_task)
{
    auto found = std::find_if(tasks.begin(), tasks.end(), [&](const Task &task)
                              { return same_task(task, trigger); });
    if (found == tasks.end())
    {
        return false;
    }

    std::rotate(tasks.begin(), found, found + 1);
    return true;
}

// Replacing a focused Moving queue must defer active source-tree siblings that are not present in the replacement set; otherwise their empty routes vanish.
// Used in routing_test.cpp.
// Each active route has its own displaced status and retry state.
template <typename Task, typename SameTask, typename Enqueue>
size_t deferDisplacedActiveTasks(const std::vector<Task> &active_tasks,
                                 const std::vector<Task> &replacement_tasks,
                                 SameTask &&same_task, Enqueue &&enqueue)
{
    size_t deferred = 0;
    for (const Task &active : active_tasks)
    {
        bool replaced =
            std::any_of(replacement_tasks.begin(), replacement_tasks.end(),
                        [&](const Task &replacement)
                        { return same_task(active, replacement); });
        if (!replaced && enqueue(active))
        {
            ++deferred;
        }

    }

    return deferred;
}

// Relocation rebuilds tasks from route bindings, but a previously invalidated incident suffix may temporarily exist only in the active scheduler queue.
// Called by RouteDesign::performMovingRelocation() and preserveActiveIncidentTasks(), with calls in moving_test.cpp.
// Incident work must be selected by each active task's endpoint identity.
template <typename Task, typename IsIncident, typename SameTask,
          typename MergeState>
size_t preserveActiveIncidentTasks(std::vector<Task> &replacement_tasks,
                                   const std::vector<Task> &active_tasks,
                                   IsIncident &&is_incident,
                                   SameTask &&same_task,
                                   MergeState &&merge_state)
{
    size_t preserved = 0;
    for (const Task &active : active_tasks)
    {
        if (!is_incident(active))
        {
            continue;
        }

        auto replacement =
            std::find_if(replacement_tasks.begin(), replacement_tasks.end(),
                         [&](const Task &candidate)
                         { return same_task(active, candidate); });
        if (replacement == replacement_tasks.end())
        {
            replacement_tasks.push_back(active);
            ++preserved;
        }

        else
        {
            // Binding reconstruction restores endpoint identity; the active
            // task remains authoritative for its bounded-search retry cursor.
            merge_state(*replacement, active);
        }

    }

    return preserved;
}

// Relocation preserves route-choice cursors but starts a fresh no-progress window because the rebuilt task now targets a different physical placement.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
template <typename Task, typename MergeState>
void mergeRelocatedMovingTaskState(Task &replacement, const Task &active,
                                   MergeState &&merge_state)
{
    merge_state(replacement, active);
    replacement.no_progress_passes = 0;
}

// Compatibility overload for task types that carry no scheduler state.
// Used in moving_test.cpp.
template <typename Task, typename IsIncident, typename SameTask>
size_t preserveActiveIncidentTasks(std::vector<Task> &replacement_tasks,
                                   const std::vector<Task> &active_tasks,
                                   IsIncident &&is_incident,
                                   SameTask &&same_task)
{
    return preserveActiveIncidentTasks(
        replacement_tasks, active_tasks, std::forward<IsIncident>(is_incident),
        std::forward<SameTask>(same_task), [](Task &, const Task &) {});
}

// Mandatory source routing may exchange its blocked reverse boundary with one completed transit route; other Moving modes retain completed work.
// Used in routing_test.cpp.
inline bool movingSourceBoundaryMayExchangeComplete(bool moving_trunks_stage)
{
    return moving_trunks_stage;
}

// Moving may rip unfinished trees, but a completed moved endpoint is immutable.
// Called by RouteDesign::preemptGroundingTerminal() and RouteDesign::preemptTakeoff(), with calls in routing_test.cpp.
inline bool canPreemptMovingRoute(bool moving_stage, bool endpoint_finished)
{
    return !moving_stage || !endpoint_finished;
}

// Moving keeps the current placement while an incident route completes or grows.
// Used in moving_test.cpp and routing_test.cpp.
inline bool movingPassMadeProgress(size_t completed, size_t advanced)
{
    return completed != 0 || advanced != 0;
}

// Count passes since the last completed incident route.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
//
// Prefix growth alone cannot prove that the current placement will ever route all of its pins.
inline int updateMovingNoCompletionPasses(int no_completion_passes,
                                          bool moving_mode, size_t completed)
{
    if (!moving_mode || completed != 0)
    {
        return 0;
    }

    return no_completion_passes + 1;
}

// Give one bounded routing slice to a focused placement.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
//
// Prefix growth is retained, but no completed incident route means the next placement is due.
inline int movingFocusNoCompletionLimit(int recursion_limit)
{
    return std::max(1, recursion_limit);
}

// Once every unfinished route targets a downstream load, the current focus is stable and Moving must hand the work off instead of moving that driver again.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp and routing_test.cpp.
inline bool movingFocusHandsOffToLoads(bool moving_trunks,
                                       bool has_route_into_focus,
                                       bool has_route_out_of_focus)
{
    return !moving_trunks && !has_route_into_focus && has_route_out_of_focus;
}

// A distributed source can reach the moved sink independently of placement.
// Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch(), with calls in moving_test.cpp.
//
// Only an ordinary incident completion proves this placement worth retaining.
inline bool movingCompletionRenewsPlacement(bool route_completed,
                                            bool distributed_source)
{
    return route_completed && !distributed_source;
}

// An incident outgoing route belongs in the focus's repair queue, but cannot guide relocation of that source: its retained prefix must remain connected.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
//
// Preserve the focus only for a route entering it from a stationary source.
template <typename Inst>
Inst *movingDestinationPlacementTarget(Inst *focus, Inst *sink,
                                       bool source_in_focus, bool sink_in_focus)
{
    return focus && sink_in_focus && !source_in_focus ? focus : sink;
}

// Completing an incident route proves the current placement useful and starts a fresh bounded slice.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp and routing_test.cpp.
//
// Partial-prefix growth alone cannot extend the slice.
inline int updateMovingPlacementNoProgressPasses(int no_progress_passes,
                                                 bool route_completed)
{
    return route_completed ? 0 : no_progress_passes + 1;
}

// A completed sibling changes the focused incident set.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
// Each surviving task has its own timing window to renew.
//
// Give every remaining sibling a fresh bounded retry window before considering another relocation.
template <typename Task>
void renewMovingTaskWindowsAfterCompletion(std::vector<Task> &tasks,
                                           bool route_completed)
{
    if (!route_completed)
    {
        return;
    }

    for (Task &task : tasks)
    {
        task.no_progress_passes = 0;
    }

}

// Track each required incident route independently; progress on one sibling must not hide another route that is persistently unable to grow.
// Used in moving_test.cpp.
inline size_t updateMovingTaskNoProgressPasses(size_t no_progress_passes,
                                               bool task_made_progress)
{
    return task_made_progress ? 0 : no_progress_passes + 1;
}

// Detect exhaustion of the Moving passes allowed without progress.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
inline bool movingTaskNoProgressExhausted(size_t no_progress_passes,
                                          int recursion_limit)
{
    return no_progress_passes >=
           static_cast<size_t>(std::max(1, recursion_limit));
}

// Every focused pass attempts every remaining incident route.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
//
// A completed sibling renews one ordinary retry window; task count must not multiply it.
inline int movingUsefulPlacementRetryLimit(int recursion_limit,
                                           size_t /*remaining_routes*/)
{
    return std::max(1, recursion_limit);
}

// A placement gets a bounded number of unproductive passes before relocation.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp and routing_test.cpp.
inline bool movingPlacementPassesExhausted(int placement_passes,
                                           int recursion_limit)
{
    return placement_passes >= std::max(1, recursion_limit);
}

// A focused placement gets one bounded Generic/Fanout pass slice.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp and routing_test.cpp.
//
// If its incident routes remain incomplete, Moving tries the next sink placement.
inline bool focusedMovingShouldRelocate(bool blocked, int low_progress_passes,
                                        int watchdog_limit,
                                        bool no_completion_exhausted,
                                        bool placement_passes_exhausted)
{
    return blocked || low_progress_passes >= watchdog_limit ||
           no_completion_exhausted || placement_passes_exhausted;
}

// An inactive pass proves the placement blocked only after its bounded task or placement retry window is exhausted; one failed suffix must try alternatives.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
inline bool focusedMovingPassIsBlocked(bool no_active_work,
                                       bool retry_window_exhausted)
{
    return no_active_work && retry_window_exhausted;
}

// The global no-progress invariant must allow an active focus to consume its bounded retry window; outside that case a zero-work pass remains an error.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
inline bool focusedMovingMayRetryInactivePass(bool has_focus,
                                              bool retry_window_exhausted)
{
    return has_focus && !retry_window_exhausted;
}

// A bounded focused retry may finish by scheduling a new placement rather than advancing a wire; that pending relocation is valid scheduler progress.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool movingRelocationSatisfiesProgress(bool moving_stage,
                                              bool relocation_pending)
{
    return moving_stage && relocation_pending;
}

// Resolve generated source adapters to the physical element whose placement owns them; a malformed ownership cycle leaves the last stable endpoint.
// Called by RouteDesign::moveUnfinishedTrunkImpl(), RouteDesign::performMovingRelocation() and
// RouteDesign::routeTaskOrFail(), with calls in moving_test.cpp and routing_test.cpp.
// Each passthrough hop determines the next endpoint to follow.
template <typename Endpoint, typename ResolveOwner>
Endpoint *movingSourcePlacementTarget(Endpoint *source,
                                      ResolveOwner &&resolve_owner)
{
    Endpoint *current = source;
    for (int depth = 0; current && depth < 16; ++depth)
    {
        Endpoint *owner = resolve_owner(current);
        if (!owner || owner == current)
        {
            return current;
        }

        current = owner;
    }

    return current;
}

// A route-first placement is usable only when its preview assigns every member of the physical source cluster, including generated route endpoints.
// Called by RouteDesign::moveUnfinishedTrunkImpl(), with calls in moving_test.cpp.
template <typename Member, typename Choice, typename ChoiceMember>
bool routeFirstClusterPlacementComplete(const std::vector<Member> &cluster,
                                        const std::vector<Choice> &choices,
                                        ChoiceMember &&choice_member)
{
    return std::all_of(
        cluster.begin(), cluster.end(),
        [&](Member member)
        {
            return member != Member{} &&
                   std::any_of(choices.begin(), choices.end(),
                               [&](const Choice &choice)
                               { return choice_member(choice) == member; });
        });
}

// A restored Moving queue selects its next endpoint immediately; the previous focus already completed its isolated Generic/Fanout routing.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
//
// A bounded initial sweep also selects a blocked endpoint even when a few unrelated tasks complete and make the
// large global queue slightly smaller.
inline bool movingStageShouldRelocate(bool restored_focus, bool has_focus,
                                      size_t remaining, size_t before,
                                      bool should_move_unfocused,
                                      bool should_move_focus)
{
    if (remaining == 0)
    {
        return false;
    }

    if (restored_focus)
    {
        return true;
    }

    if (!has_focus)
    {
        return should_move_unfocused;
    }

    return remaining >= before && should_move_focus;
}

// Moving validates the selected deferred task lazily; a completed route is not a relocation candidate and must be skipped without auditing the whole queue.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
inline bool movingTaskNeedsRelocation(bool route_complete)
{
    return !route_complete;
}

// An empty active Moving queue with deferred work is a scheduler handoff, not an empty routing pass.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
//
// Wake relocation immediately when no focus owns work.
inline bool movingDeferredWorkNeedsRelocation(bool moving_stage, bool has_focus,
                                              bool active_work,
                                              bool deferred_moving_work)
{
    return moving_stage && !has_focus && !active_work && deferred_moving_work;
}

// Newly requeued incident routes run once at the current placement.
// Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign(), with calls in routing_test.cpp.
//
// If the same incomplete bindings return, Moving must try the next placement.
inline bool relocateAfterIncidentRequeue(size_t requeued, size_t prior_retries)
{
    return requeued == 0 || prior_retries != 0;
}

// Candidate validation and commit must refer to the same still-placed resource position; repacking can silently select an unvalidated position.
// Called by RouteDesign::moveUnfinishedCellImpl(), with calls in routing_test.cpp.
inline bool acceptMovingPlacedCandidate(bool candidate_remains_placed,
                                        bool final_placement_was_tried)
{
    return candidate_remains_placed && !final_placement_was_tried;
}

// Tile-local void connections are complete without an inter-tile Wire route.
// Called by collectIncompleteIncidentRouteTasks() and collectIncompleteRouteTasks(), with calls in routing_test.cpp.
inline bool incidentBindingNeedsRouting(bool void_net, bool has_route,
                                        bool route_complete)
{
    return !void_net && (!has_route || !route_complete);
}

// Generic trunk routing and an active destination focus may preempt transit routes.
// Called by RouteDesign::preemptGroundingTerminal() and RouteDesign::preemptTakeoff(), with calls in routing_test.cpp.
//
// Only unfocused destination repair must preserve unrelated trees.
inline bool canPreemptDuringFocusedMove(bool moving_stage,
                                        bool has_moving_focus,
                                        bool moving_trunks = false)
{
    return !moving_stage || moving_trunks || has_moving_focus;
}

// A bounded Moving Generic failure preserves its committed prefix.
// Called by RouteDesign::routeNetTaskImpl(), with calls in routing_test.cpp.
//
// A blocked route is resolved by relocating the focused sink, not by hop rollback.
inline bool failedMovingGenericKeepsPrefix(bool moving_mode,
                                           bool task_is_fanout)
{
    return moving_mode && !task_is_fanout;
}

// Moving placement history uses independent 16-bit coordinates and a 32-bit resource position; coordinate fields must never alias one another.
// Called by placementKey(), with calls in recursive_moving.cpp, routing_test.cpp, source_candidate_inputs.cpp and source_input_preflight.cpp.
inline uint64_t movingPlacementKey(int x, int y, int pos)
{
    return (static_cast<uint64_t>(static_cast<uint16_t>(x)) << 48) |
           (static_cast<uint64_t>(static_cast<uint16_t>(y)) << 32) |
           static_cast<uint32_t>(pos);
}

// A cooldown cannot expire when every unfinished candidate is blocked because relocation epochs advance only after a candidate is selected for relocation.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
inline bool movingCooldownMustBeReleased(size_t unfinished_tasks,
                                         size_t relocation_attempts,
                                         bool has_blocked_candidates,
                                         int relocation_epoch,
                                         int last_release_epoch)
{
    return unfinished_tasks != 0 && relocation_attempts == 0 &&
           has_blocked_candidates && relocation_epoch != last_release_epoch;
}

// A moved packing cluster is positioned from every route that crosses its boundary; connections internal to the cluster do not supply an anchor.
// Used in routing_test.cpp.
template <typename Endpoint, typename IsMoved>
Endpoint *externalMoveAnchor(Endpoint *from, Endpoint *to, IsMoved is_moved)
{
    bool from_moved = from && is_moved(from);
    bool to_moved = to && is_moved(to);
    if (from_moved == to_moved)
    {
        return nullptr;
    }

    return from_moved ? to : from;
}

// Moving starts its deterministic candidate walk at the failed trigger route.
// Called by movingSearchCenter(), with calls in moving_test.cpp.
//
// Secondary incident endpoints constrain legality but cannot pull that origin away.
template <typename Coord>
Coord movingSearchCenter(const Coord &fallback,
                         const std::vector<Coord> &anchors)
{
    return anchors.empty() ? fallback : anchors.front();
}

// A sink with several incoming routes must be reachable from all of them.
// Used in moving_test.cpp.
// Each incoming anchor contributes its coordinates to the placement center.
//
// Center their bounding box, while excluding output fanouts from the balance.
template <typename Coord>
Coord movingSearchCenter(const Coord &fallback,
                         const std::vector<Coord> &anchors,
                         const std::vector<Coord> &incoming_anchors)
{
    Coord primary = movingSearchCenter(fallback, anchors);
    if (incoming_anchors.size() < 2)
    {
        return primary;
    }

    int min_x = incoming_anchors.front().x;
    int max_x = incoming_anchors.front().x;
    int min_y = incoming_anchors.front().y;
    int max_y = incoming_anchors.front().y;
    for (const Coord &anchor : incoming_anchors)
    {
        min_x = std::min(min_x, anchor.x);
        max_x = std::max(max_x, anchor.x);
        min_y = std::min(min_y, anchor.y);
        max_y = std::max(max_y, anchor.y);
    }

    return Coord{(min_x + max_x) / 2, (min_y + max_y) / 2};
}

// Every member of a strict packing cluster shares one Moving history owner, so selecting another member cannot restart the same placement sequence.
// Called by movingClusterKey() and movingClusterOwner(), with calls in routing_test.cpp.
// The owner is identified by inspecting the individual cluster members.
template <typename Endpoint, typename Less>
Endpoint *movingClusterOwner(const std::vector<Endpoint *> &cluster,
                             Endpoint *fallback, Less less)
{
    Endpoint *owner = nullptr;
    for (Endpoint *member : cluster)
    {
        if (member && (!owner || less(member, owner)))
        {
            owner = member;
        }

    }

    return owner ? owner : fallback;
}

// Choose the member with the lowest address as cluster owner, or use the supplied fallback.
// Used in routing_test.cpp.
template <typename Endpoint>
Endpoint *movingClusterOwner(const std::vector<Endpoint *> &cluster,
                             Endpoint *fallback)
{
    return movingClusterOwner(cluster, fallback,
                              [](Endpoint *left, Endpoint *right)
                              {
                                  return reinterpret_cast<uintptr_t>(left) <
                                         reinterpret_cast<uintptr_t>(right);
                              });
}

// A completed focus stays fixed while its incident routes remain complete.
// Called by RouteDesign::moveUnfinishedCellImpl() and RouteDesign::performMovingRelocation(), with calls in moving_test.cpp and routing_test.cpp.
//
// Later route-tree invalidation makes the mark stale and permits relocation.
inline bool movingFinishedMarkIsValid(bool marked,
                                      bool incident_routes_complete)
{
    // A finished mark protects placement only while all routes touching it
    // survive.
    return marked && incident_routes_complete;
}

// An explicitly queued incomplete endpoint invalidates a prior finished mark, including when no route binding exists yet for the missing connection.
// Called by RouteDesign::performMovingRelocation(), with calls in moving_test.cpp.
inline bool movingQueuedTaskInvalidatesFinishedMark(bool marked,
                                                    bool task_is_incomplete)
{
    return marked && task_is_incomplete;
}

struct MovingSeedNormalization
{
    size_t promoted = 0;
    size_t demoted = 0;
};

// Keep exactly one Generic task for every source without a completed seed.
// Called by RouteDesign::collectMovingSourceTasks(), RouteDesign::normalizeMovingQueue() and
// RouteDesign::performMovingRelocation(), with calls in routing_test.cpp and source_candidate_inputs.cpp.
//
// Sources that already own a completed seed contain Fanout tasks only.
template <typename Task, typename SourceKey, typename HasCompleteSeed,
          typename IsIndependentSource>
MovingSeedNormalization
normalizeMovingSourceRoles(std::vector<Task> &tasks, SourceKey source_key,
                           HasCompleteSeed has_complete_seed,
                           IsIndependentSource is_independent_source)
{
    std::unordered_map<std::string, size_t> first_task;
    std::unordered_map<std::string, size_t> preferred_generic;
    std::unordered_set<std::string> completed_sources;
    std::vector<std::string> source_keys(tasks.size());
    for (size_t index = 0; index < tasks.size(); ++index)
    {
        // Distributed roots have no shared physical takeoff and therefore do
        // not participate in one-Generic-plus-fanouts source normalization.
        if (is_independent_source(tasks[index]))
        {
            continue;
        }

        std::string &key = source_keys[index];
        key = source_key(tasks[index]);
        if (key.empty())
        {
            continue;
        }

        bool inserted = first_task.try_emplace(key, index).second;
        if (inserted && has_complete_seed(tasks[index]))
        {
            completed_sources.insert(key);
        }

        if (!tasks[index].fanout)
        {
            preferred_generic.try_emplace(key, index);
        }

    }

    MovingSeedNormalization result;
    for (size_t index = 0; index < tasks.size(); ++index)
    {
        if (is_independent_source(tasks[index]))
        {
            if (tasks[index].fanout)
            {
                tasks[index].fanout = false;
                ++result.promoted;
            }

            continue;
        }

        const std::string &key = source_keys[index];
        if (key.empty())
        {
            continue;
        }

        size_t generic_index = preferred_generic.contains(key)
                                   ? preferred_generic.at(key)
                                   : first_task.at(key);
        bool should_be_fanout =
            completed_sources.contains(key) || index != generic_index;
        if (tasks[index].fanout == should_be_fanout)
        {
            continue;
        }

        tasks[index].fanout = should_be_fanout;
        if (should_be_fanout)
        {
            ++result.demoted;
        }

        else
        {
            ++result.promoted;
        }

    }

    // Moving executes the requeued Generic seeds before any dependent
    // branches. This is a stage-level stable partition, not route-edge order.
    std::vector<Task> ordered;
    ordered.reserve(tasks.size());
    for (Task &task : tasks)
    {
        if (!task.fanout)
        {
            ordered.push_back(std::move(task));
        }

    }

    for (Task &task : tasks)
    {
        if (task.fanout)
        {
            ordered.push_back(std::move(task));
        }

    }

    tasks = std::move(ordered);
    return result;
}

// Source routing is Generic trunk routing and may preempt transit globally; destination routing requires an isolated focus before it may do so.
// Called by RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl() and
// RouteDesign::routePlacedConnection(), with calls in moving_test.cpp and routing_test.cpp.
inline bool movingRouteMayPreempt(bool moving_stage, bool has_moving_focus,
                                  bool moving_trunks = false)
{
    return !moving_stage || moving_trunks || has_moving_focus;
}

// Visit Moving candidates in deterministic expanding-square order and stop as soon as the caller accepts one; later rings are never materialized.
// Used in routing_test.cpp.
// Candidates must be visited in distance order and the visitor can terminate the search.
template <typename Visit>
bool forEachMovingCandidateCoord(int center_x, int center_y, int radius,
                                 Visit visit)
{
    if (visit(center_x, center_y))
    {
        return true;
    }

    for (int dist = 1; dist <= radius; ++dist)
    {
        for (int dx = -dist; dx <= dist; ++dx)
        {
            if (visit(center_x + dx, center_y - dist) ||
                visit(center_x + dx, center_y + dist))
            {
                return true;
            }

        }

        for (int dy = -dist + 1; dy <= dist - 1; ++dy)
        {
            if (visit(center_x - dist, center_y + dy) ||
                visit(center_x + dist, center_y + dy))
            {
                return true;
            }

        }

    }

    return false;
}

// Diagnostics cannot extend a stage or turn expired work into a failed-node proof.
// Called by sourceTimeoutTraceEnabled(), with calls in source_candidate_inputs.cpp.
//
// The half-open interval lets tests check the window without sleeping.
inline bool
sourceTimeoutDiagnosticWindow(bool moving_trunks, bool deadline_enabled,
                              std::chrono::steady_clock::time_point deadline,
                              std::chrono::steady_clock::time_point now,
                              std::chrono::milliseconds window)
{
    return moving_trunks && deadline_enabled && window.count() > 0 &&
           now < deadline && deadline - now <= window;
}

using MovingTerminalOwners = std::unordered_map<int, std::string>;

// Read-only snapshots taken DURING the candidate probe, before rollback.
// Called by RouteCongestionTrace::blocked(), RouteDesign::failRouting(), RouteDesign::moveUnfinishedCellImpl()
// and dumpFailureTileContents(), with calls in moving_test.cpp.
// The report pairs each typed resource mask with its own name and state.
//
// Base excludes the forward prefix; tile.cb includes it; trial also includes the trigger and previously
// reserved inputs. Never call a search lease an orphan.
inline void printMovingCandidateState(std::ostream &out, fpga::Tile &tile,
                                      const fpga::CBState &base)
{
    out << "CANDIDATE_CB tile=(" << tile.coord.x << ',' << tile.coord.y
        << ")\n";
    auto mask = [&](const char *label, const NodeMask &bits)
    {
        out << label << "=[";
        bits.for_each_set_bit(
            [&](int node)
            {
                out << node << ',';
                return false;
            });
        out << "]\n";
    };

    for (auto [type, name] : {std::pair{fpga::CB_NODE_SRC, "SRC"},
                              {fpga::CB_NODE_DST, "DST"},
                              {fpga::CB_NODE_JOINT, "JOINT"},
                              {fpga::CB_NODE_LOCAL, "LOCAL"}})
    {
        out << name << ' ';
        mask("base", fpga::congestionNodeMask(base, type));
        out << name << ' ';
        mask("prefix_only", fpga::congestionNodeMask(tile.cb, type) &
                                ~fpga::congestionNodeMask(base, type));
    }

    mask("PIN", tile.pin_state.leased_nodes);
    mask("DEADEND", tile.cb.src_deadend.jump);
    mask("DST_DEADEND", tile.cb.dst_deadend.jump);
    mask("INCOMING", tile.incoming_dst_nodes);
}

// Describe alternative Moving terminal nodes and their occupying routes.
// Used in moving_test.cpp.
inline void printMovingTerminalAlternatives(
    std::ostream &out, fpga::Tile &tile, const NodeMask &locals,
    const fpga::CBState &base, const fpga::CBState &trial,
    const NodeMask &trial_pins, const MovingTerminalOwners &local_owners,
    const MovingTerminalOwners &dst_owners,
    const MovingTerminalOwners &joint_owners)
{
    auto node = [&](fpga::CBNodeNameType type, const char *label, int id,
                    const MovingTerminalOwners &owners)
    {
        if (id < 0)
            return;
        const auto *name = tile.cb_type->nodeName(type, id);
        auto *owner = fpga::findNetByNode(tile, type, id, false);
        auto temporary = owners.find(id);
        out << "  " << label << ':' << id
            << " name=" << std::quoted(name ? *name : "?")
            << " base=" << fpga::congestionNodeMask(base, type).testBit(id)
            << " prefix_only="
            << (fpga::congestionNodeMask(tile.cb, type).testBit(id) &&
                !fpga::congestionNodeMask(base, type).testBit(id))
            << " trial=" << fpga::congestionNodeMask(trial, type).testBit(id)
            << " registered_route_owner="
            << std::quoted(owner ? owner->makeName(1000000) : "<none>")
            << " temporary_owner="
            << std::quoted(temporary == owners.end() ? "<none>"
                                                     : temporary->second);
        if (type == fpga::CB_NODE_LOCAL)
            out << " base_pin=" << tile.isPinNodeLeased(id)
                << " trial_pin=" << trial_pins.testBit(id);
        out << '\n';
    };

    locals.for_each_set_bit(
        [&](int local)
        {
            const auto &entries = pnr::localSearchEntries(*(tile.cb_type), local);
            if (entries.empty())
                out << "TERMINAL_PATH local=" << local
                    << " reason=no-topology\n";
            for (const auto &entry : entries)
            {
                const bool incoming =
                    tile.incoming_dst_nodes.testBit(entry.dst);
                const bool occupied = trial_pins.testBit(local) ||
                                      trial.local_busy.local.testBit(local) ||
                                      trial.dst_busy.jump.testBit(entry.dst) ||
                                      (entry.joint >= 0 &&
                                       trial.joint_busy.jump.testBit(entry.joint)) ||
                                      (entry.joint2 >= 0 &&
                                       trial.joint_busy.jump.testBit(entry.joint2));
                out << "TERMINAL_PATH local=" << local << " dst=" << entry.dst
                    << " joint=" << entry.joint << " joint2=" << entry.joint2
                    << " reason="
                    << (!incoming  ? "no-incoming-src"
                        : occupied ? "occupied"
                                   : "free")
                    << '\n';
                node(fpga::CB_NODE_LOCAL, "LOCAL", local, local_owners);
                node(fpga::CB_NODE_DST, "DST", entry.dst, dst_owners);
                node(fpga::CB_NODE_JOINT, "JOINT", entry.joint, joint_owners);
                node(fpga::CB_NODE_JOINT, "JOINT", entry.joint2, joint_owners);
            }

            return false;
        });
}


// Follow lazily recorded physical-source replacements.
// Called by RouteDesign::canonicalizeRouteTaskSource() and RouteDesign::routeTaskIsComplete(), with calls in routing_test.cpp.
// Each replacement source determines the key for the next retarget lookup.
//
// Queue-wide callers can canonicalize each task once instead of rescanning every queue per insertion.
template <typename Endpoint, typename Retargets, typename KeyFn>
bool resolveSourceRetarget(Endpoint &endpoint, const Retargets &retargets,
                           KeyFn &&key_fn)
{
    bool changed = false;
    for (size_t hop = 0; hop <= retargets.size(); ++hop)
    {
        auto found = retargets.find(key_fn(endpoint));
        if (found == retargets.end() || found->second == endpoint)
        {
            return changed;
        }

        endpoint = found->second;
        changed = true;
    }

    return changed;
}

// Roll back work created by a rejected relocation but retain foreign victim tasks produced by transit preemption so no displaced route is forgotten.
// Called by RouteDesign::moveUnfinishedTrunkImpl(), with calls in routing_test.cpp.
// Only individually displaced tasks beyond the recorded queue boundary must be preserved.
template <typename Task, typename IsAffected>
size_t preserveExternalPreemptionTasks(std::vector<Task> &tasks,
                                       size_t transaction_start,
                                       IsAffected &&is_affected)
{
    if (transaction_start >= tasks.size())
    {
        return 0;
    }

    std::vector<Task> external;
    external.reserve(tasks.size() - transaction_start);
    for (size_t index = transaction_start; index < tasks.size(); ++index)
    {
        if (!is_affected(tasks[index]))
        {
            external.push_back(std::move(tasks[index]));
        }

    }

    tasks.resize(transaction_start);
    tasks.insert(tasks.end(), std::make_move_iterator(external.begin()),
                 std::make_move_iterator(external.end()));
    return external.size();
}

} // namespace pnr

namespace pnr::route_detail
{

// Build distinct placement orders for the members of a Moving cluster.
// Called by RouteDesign::failRouting() and RouteDesign::moveUnfinishedCellImpl().
// Each cluster member can start a different dependency-respecting packing order.
std::vector<std::vector<rtl::Inst *>>
clusterPlacementOrders(const std::vector<rtl::Inst *> &cluster);
// Collect the placed cells and attached passthroughs that must move with this cell.
// Called by RouteDesign::failRouting(), RouteDesign::moveUnfinishedCellImpl(),
// RouteDesign::moveUnfinishedTrunkImpl(), RouteDesign::performMovingRelocation(), markMovingClusterFinished(),
// moveTrunkSink(), movingClusterKey(), movingFocusEndpointClosure() and unmarkMovingClusterFinished(), with
// calls in 8.3_moving_trunks_move_grounding_preemption.cpp.
std::vector<rtl::Inst *> strictMoveCluster(rtl::Inst *seed);
// Resolve the current canonical owner because passthrough insertion can change strict packing-cluster membership while Moving routing is active.
// Called by RouteDesign::moveUnfinishedCellImpl(), RouteDesign::moveUnfinishedTrunkImpl(),
// RouteDesign::movingCooldownEpochs(), RouteDesign::performMovingRelocation(), RouteDesign::routeDesign() and
// RouteDesign::tryCompleteMovingSourcePrefix().
uintptr_t movingClusterKey(rtl::Inst *inst);
// Mark all members because later route tasks can reference any element in the strict packing cluster, not only its canonical placement-history owner.
// Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
// Each member has its own identity in the set of finished placements.
void markMovingClusterFinished(std::unordered_set<uintptr_t> &finished,
                               rtl::Inst *inst);
// Invalidate every member mark when later routing work breaks a completed cluster.
// Called by RouteDesign::moveUnfinishedCellImpl() and RouteDesign::performMovingRelocation().
// Each cluster member's identity must be erased from the finished set.
void unmarkMovingClusterFinished(std::unordered_set<uintptr_t> &finished,
                                 rtl::Inst *inst);
// Read the output limit for detailed Moving path diagnostics.
// No in-tree callers.
int movePathDebugLineLimit();
// Build the complete tile-local endpoint ownership set once when Moving selects a focus; large deferred queues can then test membership directly.
// Called by RouteDesign::moveUnfinishedTrunkImpl(), RouteDesign::movingFocusContainsEndpoint(),
// RouteDesign::movingSourceTrunksComplete(), allIncidentRoutesComplete() and
// collectIncompleteIncidentRouteTasks().
std::unordered_set<rtl::Inst *> movingFocusEndpointClosure(rtl::Inst *focus);
// Collect generated passthroughs attached to the moving endpoint.
// Called by RouteDesign::moveUnfinishedCellImpl() and RouteDesign::performMovingRelocation().
// Each input or output reaches a different set of neighboring passthrough instances.
std::vector<rtl::Inst *> generatedPassthroughNeighbors(rtl::Inst &inst);
// Check completion of all route bindings incident on the instance and its endpoint chain.
// Called by RouteDesign::moveUnfinishedCellImpl() and RouteDesign::movingFocusIsComplete().
bool allIncidentRoutesComplete(rtl::Inst &inst);
// Return only the contiguous, live fabric starting at the stationary driver's actual output.
// Called by RouteDesign::moveUnfinishedCellImpl(), RouteDesign::routeNetTaskImpl() and traceMovingConnection().
size_t movingConnectedPrefixSize(rtl::NetRouteBinding &binding);
// Derive the Moving attempt limit from the active cell count.
// Called by RouteDesign::routeDesign().
int moveAttemptLimitFromCells(int cells);

} // namespace pnr::route_detail

namespace pnr::route_detail
{

// Enable source diagnostics within the configured window before the Moving Trunks deadline.
// Called by RouteDesign::routeOutTry(), RouteDesign::routeStageSearchCancelled() and TaskCongestionDiagnostic::refresh().
bool sourceTimeoutTraceEnabled(const RouteDesign &router,
                               std::chrono::steady_clock::time_point now =
                                   std::chrono::steady_clock::now());

} // namespace pnr::route_detail
