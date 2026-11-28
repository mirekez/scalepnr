#pragma once

#include "Crossbar.h"

#include <algorithm>
#include <cstddef>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fpga
{
struct Wire;
}

namespace rtl
{
struct Inst;
struct NetRouteBinding;
struct Net;
}

namespace pnr
{

struct RouteDesign;

// Classify repairs that can keep their source-connected Takeoff.
// Called by RouteDesign::BlockingRouteRepair::finish().
bool routeNeedsFanoutRepair(const std::vector<fpga::Wire> *route);

// Detect when a Fanout stage timeout requires handing off remaining work.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool fanoutStageBudgetRequiresHandoff(bool fanout_stage, bool timed_out,
                                             bool watchdog_expired)
{
    return fanout_stage && (timed_out || watchdog_expired);
}

// Fanout timeout hands both its active residue and pass-deferred branches to Moving; none may remain parked in the inactive Fanout queue.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
// Each deferred task retains its own retry state and queue position.
template <typename Task, typename Append>
size_t deferFanoutTimeoutTasks(std::vector<Task> &fanout_tasks,
                               std::vector<Task> &moving_tasks, Append &&append)
{
    size_t deferred = fanout_tasks.size();
    for (Task &task : fanout_tasks)
    {
        append(moving_tasks, task);
    }

    fanout_tasks.clear();
    return deferred;
}

// Keep one Generic seed per physical source port and defer its siblings.
// Called by RouteDesign::scheduleOneSeedPerSource(), with calls in routing_test.cpp.
// The first trunk must be selected separately for each physical driver port.
template <typename Task, typename SourceKeyFn, typename AppendFn>
void scheduleOneSeedPerSourcePort(std::vector<Task> &tasks,
                                  std::vector<Task> &generic_tasks,
                                  std::vector<Task> &fanout_tasks,
                                  SourceKeyFn &&source_key,
                                  AppendFn &&append_task)
{
    std::unordered_set<std::string> sources;
    for (const Task &task : generic_tasks)
    {
        sources.insert(source_key(task));
    }

    for (Task &task : tasks)
    {
        if (sources.insert(source_key(task)).second)
        {
            task.fanout = false;
            append_task(generic_tasks, task);
        }

        else
        {
            task.fanout = true;
            append_task(fanout_tasks, task);
        }

    }

}

// Choose the nearest placed sink as the one Generic trunk for each physical source.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
// Each sibling has its own distance from its driver and its own seed entry.
//
// All other sinks remain Fanout tasks; no route-search ordering changes.
template <typename Task, typename SourceKeyFn, typename DistanceFn>
size_t selectNearestGenericSeeds(std::vector<Task> &generic_tasks,
                                 std::vector<Task> &fanout_tasks,
                                 SourceKeyFn &&source_key,
                                 DistanceFn &&distance)
{
    std::unordered_map<std::string, size_t> generic_by_source;
    generic_by_source.reserve(generic_tasks.size());
    for (size_t index = 0; index < generic_tasks.size(); ++index)
    {
        generic_by_source.emplace(source_key(generic_tasks[index]), index);
    }

    size_t replacements = 0;
    for (Task &fanout : fanout_tasks)
    {
        auto generic = generic_by_source.find(source_key(fanout));
        if (generic == generic_by_source.end())
        {
            continue;
        }

        Task &seed = generic_tasks[generic->second];
        if (distance(fanout) >= distance(seed))
        {
            continue;
        }

        std::swap(seed, fanout);
        seed.fanout = false;
        fanout.fanout = true;
        ++replacements;
    }

    return replacements;
}

// A Fanout task cannot run until one route from the same physical source port has completed the Generic stage and provides a branchable source tree.
// Called by RouteDesign::prepareFanoutBatchTask() and RouteDesign::routeDesign().
inline bool fanoutWaitsForGenericSeed(bool fanout_stage, bool task_is_fanout,
                                      bool task_is_complete,
                                      bool has_complete_seed)
{
    return fanout_stage && task_is_fanout && !task_is_complete &&
           !has_complete_seed;
}

// Fanout starts only after every physical source has a branchable Generic trunk.
// Called by RouteDesign::routeDesign().
inline bool fanoutStageCanStart(size_t ready_fanouts,
                                size_t missing_seed_fanouts)
{
    return ready_fanouts != 0 && missing_seed_fanouts == 0;
}

// An exact terminal local may be shared inside one net's route tree.
// Called by attachSharedDestinationLocalFanout(), with calls in routing_test.cpp.
//
// A route from another net owns a different electrical signal and blocks that reuse.
inline bool fanoutMayReuseExactLocal(bool maps_to_target,
                                     bool has_foreign_owner)
{
    return maps_to_target && !has_foreign_owner;
}

// Requeue an atomically removed source tree as one Generic seed followed by Fanout siblings, preserving this ordering across all nets from the source port.
// Called by enqueueInvalidatedSourceTreeTasks(), with calls in grounding_preemption.cpp.
// Each displaced task must be classified and enqueued with its endpoint identity intact.
template <typename Task, typename Enqueue>
size_t enqueuePreemptedSourceTasks(std::vector<Task> &source_tasks,
                                   bool &generic_task_added, Enqueue &&enqueue)
{
    size_t queued = 0;
    for (Task &task : source_tasks)
    {
        task.fanout = generic_task_added;
        generic_task_added = true;
        if (enqueue(task))
        {
            ++queued;
        }

    }

    return queued;
}

// Atomic source-tree invalidation requeues every binding, including a sibling whose route was already empty before this particular cleanup call.
// Called by RouteDesign::unrouteSourceTree(), with calls in moving_test.cpp.
template <typename Task, typename Enqueue>
size_t enqueueInvalidatedSourceTreeTasks(std::vector<Task> &source_tasks,
                                         bool &generic_task_added,
                                         bool route_state_changed,
                                         Enqueue &&enqueue)
{
    // Physical cleanup can report false when an earlier operation already
    // emptied a sibling, but that binding still needs a new routing task.
    (void)route_state_changed;
    // Restore one Generic seed followed by Fanout siblings for the whole source
    // tree.
    return enqueuePreemptedSourceTasks(
        source_tasks, generic_task_added,
        // Preserve the scheduler supplied by the caller.
        std::forward<Enqueue>(enqueue));
}

// A Fanout pass is still productive when an existing branch advances or changes.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool fanoutPassMadeProgress(size_t completed, size_t advanced,
                                   size_t changed)
{
    return completed != 0 || advanced != 0 || changed != 0;
}

// Consuming a failed Fanout branch advances both branch rotation and source-tree selection, then resets the retry count for the next branch candidate.
// Called by rotateFanoutBranch(), with calls in routing_test.cpp.
inline void consumeFanoutBranch(size_t &source_attempt, size_t &branch_offset,
                                size_t &branch_attempt)
{
    ++source_attempt;
    ++branch_offset;
    branch_attempt = 0;
}

// Removing a shared-prefix replica is cleanup for an already-consumed branch; it must not skip another branch candidate.
// Called by RouteDesign::routeFanoutConnection(), with calls in routing_test.cpp.
inline void cleanFanoutSharedPrefix(size_t &branch_attempt)
{
    branch_attempt = 0;
}

// Fanout prefers a well-connected fork, but may use any fork with a free exit.
// Called by RouteDesign::routeFanoutConnection(), countAvailableForkExits() and fanoutBranchStarts(), with calls in routing_test.cpp.
inline bool fanoutBranchIsPreferred(int free_exits)
{
    return free_exits > 2;
}

// Test whether a branch point has a free exit for a fallback attempt.
// Called by RouteDesign::routeFanoutConnection() and fanoutBranchStarts(), with calls in routing_test.cpp.
inline bool fanoutBranchIsUsableFallback(int free_exits)
{
    return free_exits > 0;
}

enum class BlockedFanoutAction
{
    retry,
    backstep,
    rotate
};

// Pop even the last private hop: its shared branch root may still have another untried child.
// Called by RouteDesign::routeFanoutConnection(), with calls in routing_test.cpp.
//
// Rotate only after that root's alternatives are exhausted.
inline BlockedFanoutAction blockedFanoutAction(bool root_blocked,
                                               size_t private_crossbars)
{
    if (!root_blocked)
    {
        return BlockedFanoutAction::retry;
    }

    return private_crossbars > 0 ? BlockedFanoutAction::backstep
                                 : BlockedFanoutAction::rotate;
}

// Start each Fanout task from any usable Generic-trunk fork.
// Used in routing_test.cpp.
//
// Routed siblings are considered only after that fork fails or when the trunk has none.
inline bool fanoutShouldInspectSiblingTrees(bool trunk_has_preferred_branch,
                                            bool trunk_has_fallback_branch,
                                            size_t prior_failed_attempts)
{
    return (!trunk_has_preferred_branch && !trunk_has_fallback_branch) ||
           prior_failed_attempts != 0;
}

// Each retry selects one complete sibling tree.
// Used in routing_test.cpp.
//
// Wrap over the currently complete trees because additional siblings may finish after earlier retries.
inline size_t fanoutSiblingBindingOrdinal(size_t prior_failed_attempts,
                                          size_t complete_binding_count)
{
    if (complete_binding_count <= 1)
    {
        return 0;
    }

    return 1 + (prior_failed_attempts % (complete_binding_count - 1));
}

// Fanout-demoted Generic seeds get a bounded repair window.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
//
// A seed still blocked after two recursion windows is conserved for Moving with its tree.
inline bool fanoutSeedRepairPassesExhausted(bool repair_active, int stage_pass,
                                            int recursion_limit)
{
    return repair_active && stage_pass >= std::max(2, recursion_limit * 2);
}

// Fanout partial movement is bounded; persistent low completion belongs to Moving.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool fanoutShouldHandOff(int stage_pass, size_t completed,
                                int recursion_limit)
{
    return stage_pass >= std::max(32, recursion_limit * 8) && completed <= 2;
}

// Track whether a Fanout pass improved the best unfinished-task count.
// Used in routing_test.cpp.
inline bool updateFanoutPlateau(size_t remaining, size_t &best_remaining,
                                size_t &passes_without_improvement)
{
    if (remaining < best_remaining)
    {
        best_remaining = remaining;
        passes_without_improvement = 0;
        return true;
    }

    ++passes_without_improvement;
    return false;
}

// Secondary source-tree routes stay deferred until Fanout routing owns the queue.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool deferToFanoutStage(bool task_is_fanout, bool fanout_stage,
                               bool moving_stage, bool moving_focus)
{
    return task_is_fanout && !fanout_stage && !moving_stage && !moving_focus;
}

// A Generic repair matching deferred Fanout work must move to the active repair queue.
// Called by RouteDesign::enqueueRouteTask(), with calls in routing_test.cpp.
inline bool promoteGenericOutOfFanoutQueue(bool incoming_is_fanout,
                                           bool deferred_match)
{
    return !incoming_is_fanout && deferred_match;
}

// Source passthrough insertion must not restore a promoted Generic task's old Fanout role; that task becomes the one physical takeoff for the new source.
// Called by RouteDesign::prepareRouteTaskEndpoints(), with calls in routing_test.cpp.
inline bool retargetedCurrentTaskIsFanout(bool preserve_generic_seed,
                                          bool requeued_current,
                                          bool requeued_fanout,
                                          bool requeued_has_generic)
{
    return preserve_generic_seed
               ? false
               : (requeued_current ? requeued_fanout : requeued_has_generic);
}

// When a promoted Generic task changes source identity, every requeued sibling remains deferred Fanout work for the replacement source tree.
// Called by RouteDesign::prepareRouteTaskEndpoints(), with calls in routing_test.cpp.
inline bool retargetedSiblingTaskIsFanout(bool preserve_generic_seed,
                                          bool requeued_fanout)
{
    return preserve_generic_seed || requeued_fanout;
}

// Fanout can start only after the source-moving barrier and after validating that every deferred suffix still has a completed source trunk.
// Used in routing_test.cpp.
inline bool fanoutMayStartAfterMovingSources(bool source_stage_complete,
                                             size_t suffixes_without_trunk)
{
    return source_stage_complete && suffixes_without_trunk == 0;
}

// A moved source's same-port routes share the newly committed physical trunk; only routes from another output port can become new Generic trunk work.
// Called by RouteDesign::moveUnfinishedTrunkImpl(), with calls in moving_test.cpp.
inline bool movedSourceRouteBecomesFanout(bool same_source_port,
                                          bool source_has_complete_exit)
{
    return same_source_port || source_has_complete_exit;
}

// Moving delays a fanout only while the Generic seed for that same physical source pin is pending; an unrelated seed cannot block the fanout queue.
// Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch(), with calls in moving_test.cpp.
inline bool movingFanoutWaitsForSourceSeed(bool moving_mode,
                                           bool task_is_fanout,
                                           bool same_source_seed_pending)
{
    return moving_mode && task_is_fanout && same_source_seed_pending;
}

// Requeued incident work branches from an existing physical source tree.
// Called by collectIncompleteIncidentRouteTasks() and collectIncompleteRouteTasks(), with calls in routing_test.cpp.
inline bool incidentBindingIsFanout(bool has_other_complete_source_binding)
{
    return has_other_complete_source_binding;
}

// Once Fanout owns the active queue, a demoted Generic victim belongs to Moving routing; it must not re-enter Basic and interrupt every branch.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool deferFanoutRepairToMoving(bool fanout_stage, bool task_is_fanout)
{
    return fanout_stage && !task_is_fanout;
}

// A fanout fork reuses a destination leased by its existing trunk.
// Called by countAvailableForkExits() and leaseExistingDestinationFork(), with calls in routing_test.cpp.
//
// It may lease a new source or joints, but it must never create an unowned dst lease.
inline bool canLeaseExistingDestinationFork(const fpga::CBState &state, int dst,
                                            int src, int joint = -1,
                                            int joint2 = -1)
{
    if (dst < 0 || dst >= CB_MAX_NODES || src < 0 || src >= CB_MAX_NODES)
    {
        return false;
    }

    // Both the branch-counting probe and the actual lease inspect the same
    // few bits. Do not copy CBState or construct full-width one-bit masks.
    return state.dst_busy.jump.testBit(dst) &&
           !state.src_busy.jump.testBit(src) && !state.joint_busy.jump.testBit(joint) &&
           !state.joint_busy.jump.testBit(joint2);
}

// Reserve the exit and bridge of a new branch from an already leased DST.
// Called by leaseConcreteFork(), with calls in routing_test.cpp.
inline bool leaseExistingDestinationFork(fpga::CBState &state, int dst, int src,
                                         int joint = -1, int joint2 = -1)
{
    if (!canLeaseExistingDestinationFork(state, dst, src, joint, joint2))
    {
        return false;
    }

    state.src_busy.jump.setBit(src);
    state.joint_busy.jump.setBit(joint);
    state.joint_busy.jump.setBit(joint2);
    return true;
}

} // namespace pnr

namespace pnr::route_detail
{

struct SourceRouteBinding
{
    rtl::Net *net = nullptr;
    rtl::NetRouteBinding *binding = nullptr;
};

// Check whether a sibling binding can supply a complete Fanout seed.
// Called by RouteDesign::moveUnfinishedCellImpl(), RouteDesign::moveUnfinishedTrunkImpl(),
// collectIncompleteIncidentRouteTasks() and collectIncompleteRouteTasks().
// A seed is usable only after comparing its binding identity with the excluded route.
bool hasOtherCompleteSourceBinding(rtl::Inst &inst, const std::string &port,
                                   const rtl::NetRouteBinding *current);
// Find complete Fanout seeds through the router's physical source index.
// Called by RouteDesign::moveUnfinishedCellImpl(), RouteDesign::routeFanoutConnection() and traceMovingConnection().
std::vector<SourceRouteBinding> completeIndexedFanoutSeedBindings(
    RouteDesign &router, rtl::Inst &inst, const std::string &port,
    rtl::Inst **seed_inst = nullptr, std::string *seed_port = nullptr,
    size_t max_results = 0);

} // namespace pnr::route_detail
