#pragma once

#include "RouteMoving.h"
#include "RouteRepair.h"
#include "RoutePreemption.h"
#include "RouteDiagnostic.h"

#include "Clocks.h"
#include "Design.h"
#include "Device.h"
#include "Docking.h"
#include "Inst.h"
#include "RegBunch.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "TileSet.h"
#include "png_draw.h"

#include <absl/functional/function_ref.h>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <functional>
#include <iosfwd>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <span>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace technology
{
struct Tech;
}

namespace pnr
{

namespace route_detail
{
struct RouteStageReport;

enum class MovingForwardProbe
{
    normal,
    before_endpoint_relocation,
    after_placed_driver_probe,
    protected_endpoint,
    retained_landing_only,
};
}

// Continuation state for the scheduler’s retained route prefix.
// One level records the SRC choices already tried at each retained Tile.
struct RouteSearchStack
{
    struct Edge
    {
        fpga::Coord from{}, to{};
        int local = -1, src = -1, dst = -1, joint = -1, joint2 = -1;
        // Compare whether two saved levels describe the same incoming edge.
        // Called by RouteSearchStack::resume() and mergeRouteTaskState().
        bool operator==(const Edge &other) const;

    };

    struct Level
    {
        Edge incoming;
        NodeMask tried_sources{};
    };

    std::vector<Level> levels;
    fpga::Coord target{-1, -1};
    int target_pos = -1;

    // Reset the saved continuation after the retained prefix changes.
    // Called by RouteDesign::moveUnfinishedDestinationImpl(), RouteDesign::repairTaskGapsImpl(),
    // RouteDesign::routeDesign(), RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(),
    // RouteDesign::routeTaskBatch(), RouteDesign::routeTaskOrFail(), RouteSearchStack::resume(),
    // extendPartialRoute(), rotateFanoutBranch() and traceMovingConnection().
    void clear();
    // Reconcile the saved cursors with the retained prefix and destination.
    // Called by extendPartialRoute(), with calls in moving_test.cpp.
    // Scan the ordered fragments because mask operations cannot recover prefix order.
    void resume(std::span<const fpga::Wire> route, fpga::Coord destination,
                int position);

};

struct RouteDesign
{
    technology::Tech *tech = nullptr;
    fpga::Device *fpga = nullptr;

    static constexpr const int mesh_width = 10;
    static constexpr const int mesh_height = 10;

    int fpga_width = 0;
    int fpga_height = 0;

    float aspect_x = 0;
    float aspect_y = 0;

    float image_zoom = 4;

    uint64_t travers_mark = 0;
    int iteration_limit = 1;
    int move_attempt_limit = 16;
    int route_iteration_budget = 0;
    int route_recursion_budget = 0;
    int route_suffix_depth_limit = 5;
    // A preliminary current-position check; failed relocation still gets the
    // normal full repair budget before this connection is declared failed.
    std::chrono::steady_clock::time_point route_stage_deadline{};
    bool route_stage_deadline_enabled = false;
    bool route_stage_deadline_expired = false;
    bool route_deadline_diagnostics = false;
    RouteProgressWatchdog route_progress_watchdog;
    size_t route_progress_remaining_tasks = 0;
    size_t route_progress_stage = std::numeric_limits<size_t>::max();
    bool route_stage_watchdog_expired = false;
    RouteWatchdogDiagnostics watchdog_diagnostics;
    unsigned watchdog_attempt_limit = 3;
    std::string route_progress_stage_name;
    // A reported whole-task failure ends this stage, including later dispatch
    // calls.
    bool route_stage_failed = false;
    // Keep only bounded operation/cut history in memory; emit it on failure,
    // not per node.
    static constexpr size_t failure_decision_limit = 256;
    std::array<std::string, failure_decision_limit> failure_decisions;
    uint64_t failure_decision_sequence = 0;
    uint64_t failure_attempt_sequence = 0;
    uint64_t active_failure_attempt = 0;
    // Keep coarse decisions bounded independently of run length and verbosity.
    // Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
    // RouteDesign::moveUnfinishedTrunk(), RouteDesign::preemptTakeoff(),
    // TaskCongestionDiagnostic::TaskCongestionDiagnostic(),
    // TaskCongestionDiagnostic::~TaskCongestionDiagnostic() and traceMovingConnection(), with calls in
    // arena_test.cpp.
    void rememberFailureDecision(std::string decision);
    // Emit chronological retained decisions, identifying any deliberately dropped history.
    // Called by RouteDesign::failRouting(), with calls in moving_input_crossbar_replay.cpp, moving_test.cpp,
    // recursive_moving.cpp and source_input_branch_preemption.cpp.
    // The ring's records must be emitted in sequence-number order.
    void dumpFailureDecisions(std::ostream &out) const;
    // Only the latest failed Moving task; captured while trial packing is live.
    std::shared_ptr<std::FILE> failure_packing_trace;
    std::string failure_packing_net;
    std::string failure_candidate_directory;
    bool route_changed = false;
    bool route_progress = false;
    bool clock_routes_dirty = false;
    BackwardResolveCache docking_resolved_arcs;
    bool docking_resolved_arcs_complete = false;

    struct RouteStats
    {
        static constexpr size_t max_depth = 8;
        size_t task_attempts = 0;
        size_t new_attempts = 0;
        size_t continuation_attempts = 0;
        size_t already_complete = 0;
        size_t new_completed = 0;
        size_t new_partial = 0;
        size_t new_empty = 0;
        size_t new_failed = 0;
        size_t cont_completed = 0;
        size_t cont_advanced = 0;
        size_t cont_no_advance = 0;
        size_t cont_failed_rip = 0;
        size_t cont_failed_empty = 0;
        size_t completed = 0;
        size_t partial_started = 0;
        size_t partial_advanced = 0;
        size_t rip_backs = 0;
        size_t backstep_attempts = 0;
        size_t backstep_success = 0;
        size_t backstep_fragments = 0;
        size_t commit_rollbacks = 0;
        size_t src_deadend_marks = 0;
        size_t failed = 0;
        size_t route_searches = 0;
        size_t moving_observer_calls = 0;
        size_t moving_observer_state_copies = 0;
        size_t search_pops = 0;
        size_t pops_on_deadend_tile = 0;
        size_t pops_on_src_deadend_tile = 0;
        size_t edge_trials = 0;
        size_t edge_accepted = 0;
        size_t edge_rejected_no_name = 0;
        size_t edge_rejected_busy = 0;
        size_t edge_rejected_busy_dst = 0;
        size_t edge_rejected_busy_src = 0;
        size_t edge_rejected_busy_local = 0;
        size_t edge_rejected_no_target = 0;
        size_t edge_rejected_deadend = 0;
        size_t edge_rejected_src_deadend = 0;
        uint64_t edge_name_ns = 0;
        uint64_t edge_order_ns = 0;
        uint64_t edge_priority_ns = 0;
        uint64_t edge_conflict_ns = 0;
        uint64_t edge_cb_copy_ns = 0;
        uint64_t edge_lease_ns = 0;
        uint64_t edge_resolve_ns = 0;
        uint64_t edge_target_pin_ns = 0;
        uint64_t edge_state_ns = 0;
        uint64_t best_first_loop_ns = 0;
        uint64_t best_first_dock_ns = 0;
        uint64_t best_first_commit_ns = 0;
        uint64_t best_first_materialize_ns = 0;
        uint64_t task_passthrough_ns = 0;
        uint64_t task_find_ns = 0;
        uint64_t task_route_ns = 0;
        uint64_t task_candidate_ns = 0;
        uint64_t task_endpoint_ns = 0;
        uint64_t task_direct_ns = 0;
        uint64_t task_best_first_ns = 0;
        uint64_t task_attach_ns = 0;
        uint64_t task_invoke_ns = 0;
        uint64_t distributed_lookup_ns = 0;
        uint64_t distributed_endpoint_ns = 0;
        uint64_t distributed_path_ns = 0;
        uint64_t distributed_commit_ns = 0;
        size_t distributed_path_calls = 0;
        size_t distributed_path_roots = 0;
        size_t distributed_path_nodes = 0;
        size_t no_src_nodes = 0;
        size_t no_src_nodes_depth0 = 0;
        size_t no_src_nodes_with_joint_path = 0;
        size_t preempt_attempts = 0;
        size_t preempt_success = 0;
        size_t preempt_complete_victims = 0;
        size_t preempt_partial_victims = 0;
        size_t preempt_removed_fragments = 0;
        size_t preempt_takeoff_complete_victims = 0;
        size_t preempt_takeoff_partial_victims = 0;
        size_t preempt_grounding_complete_victims = 0;
        size_t preempt_grounding_partial_victims = 0;
        bool has_last_busy = false;
        fpga::Coord last_busy_coord;
        int last_busy_depth = 0;
        int last_busy_local = -1;
        int last_busy_src = -1;
        NodeMask last_busy_src_mask{};
        NodeMask last_busy_dst_mask{};
        NodeMask last_busy_local_mask{};
        bool has_last_no_src = false;
        fpga::Coord last_no_src_coord;
        int last_no_src_depth = 0;
        int last_no_src_local = -1;
        fpga::CBNodeNameType last_no_src_type = fpga::CB_NODE_LOCAL;
        NodeMask last_no_src_joint_mask{};
        // Failed uncommitted search endpoint, not the retained Wire tail.
        fpga::Coord exhausted_coord{-1, -1};
        fpga::CBNodeNameType exhausted_type = fpga::CB_NODE_DST;
        int exhausted_node = -1;
        bool has_last_deadend_mark = false;
        fpga::Coord last_src_deadend_coord;
        int last_src_deadend_node = -1;
        std::string last_deadend_net;
        std::array<size_t, max_depth> pops_by_depth{};
        std::array<size_t, max_depth> trials_by_depth{};
        std::array<size_t, max_depth> accepted_by_depth{};
        std::array<size_t, max_depth> backsteps_by_depth{};
        std::array<size_t, max_depth> rollbacks_by_depth{};
        std::array<size_t, max_depth> deadends_by_depth{};
        std::array<size_t, max_depth> partial_by_depth{};
        std::array<size_t, max_depth> completed_by_depth{};

        // Reset the routing counters for a fresh statistics interval.
        // Called by RouteDesign::routeDesign(), with calls in arena_test.cpp.
        void clear();
    };

    RouteStats route_stats;
    enum class RouteTaskMode
    {
        Constant,
        Generic,
        Fanout,
        Moving,
    };

    struct RouteTask
    {
        rtl::Inst *from = nullptr;
        rtl::Inst *to = nullptr;
        rtl::Net *net = nullptr;
        std::string from_port;
        std::string to_port;
        std::string net_name;
        size_t attempt = 0;
        size_t fanout_branch_attempt = 0;
        size_t fanout_branch_offset = 0;
        bool fanout = false;
        bool distributed_one = true;
        size_t no_progress_passes = 0;
        bool endpoints_prepared = false;
        bool remove_after_pass = false;
        // Last numeric tile where this unfinished task could not continue.
        fpga::Coord failure_coord{-1, -1};
        uint64_t failure_sequence = 0;
        fpga::CBNodeNameType failure_node_type = fpga::CB_NODE_LOCAL;
        int failure_node = -1;
        RouteSearchStack search;
    };

    struct MovingConnectionFailure
    {
        std::optional<RouteTask> task;
        std::string reason;
        bool published_move = false;
    };

    // A requesting connection owns its cuts until it has published its route.
    // Nested connections finish their own repairs before returning.
    struct BlockingRouteRepair
    {
        RouteDesign &router;
        const RouteTask &request;
        BlockingRouteRepair *previous;
        RouteTileVisit::Attempt route_visit_attempt;
        bool hard_failure;
        std::optional<bool> watchdog_attempt;
        std::vector<fpga::Tile::RoutedBinding> cuts;
        struct ConstBranch
        {
            fpga::Tile::RoutedBinding binding;
            std::vector<fpga::Wire> replacement;
        };
        std::vector<ConstBranch> const_cuts;

        // Associate cuts with the routing request responsible for repairing them.
        // Called by RouteDesign::moveInputSources(), RouteDesign::moveUnfinishedCell(),
        // RouteDesign::sinkMoving(), RouteDesign::moveUnfinishedDestination(),
        // RouteDesign::moveUnfinishedTrunk(), RouteDesign::repairCutRoute(), RouteDesign::repairTaskGaps(),
        // RouteDesign::routeFanoutTask(), RouteDesign::routeNetTask(), RouteDesign::routeTaskBatch() and
        // RouteDesign::routeTaskOrFail(), with calls in 5.1_repair_after_cut.cpp, fanout_gap_replay.cpp and
        // partial_preemption.cpp.
        BlockingRouteRepair(RouteDesign &router, const RouteTask &request,
                            bool hard_failure);
        // Close the watchdog attempt after the requester and its cut repairs have finished.
        // Called on scope exit in RouteDesign::moveInputSources(), RouteDesign::moveUnfinishedCell(),
        // RouteDesign::sinkMoving(), RouteDesign::moveUnfinishedDestination(),
        // RouteDesign::moveUnfinishedTrunk(), RouteDesign::repairCutRoute(), RouteDesign::repairTaskGaps(),
        // RouteDesign::routeFanoutTask(), RouteDesign::routeNetTask(), RouteDesign::routeTaskBatch() and
        // RouteDesign::routeTaskOrFail(), with calls in 5.1_repair_after_cut.cpp, fanout_gap_replay.cpp and
        // partial_preemption.cpp.
        ~BlockingRouteRepair();
        // Install the already-proven local branches after the signal owns its route.
        // Called by RouteDesign::BlockingRouteRepair::finish() and RouteDesign::routeWithDriverMoving().
        // Each typed edge and its individual lease must be published to its original binding.
        void constRepair();
        // Repair every cut or unroute the failed net for ordinary routing.
        // Called by RouteDesign::moveInputSources(), RouteDesign::moveUnfinishedCell(),
        // RouteDesign::sinkMoving(), RouteDesign::moveUnfinishedDestination(),
        // RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving(),
        // RouteDesign::repairCutRoute(), RouteDesign::repairTaskGaps(), RouteDesign::routeFanoutTask(),
        // RouteDesign::routeNetTask(), RouteDesign::routeTaskBatch() and RouteDesign::routeTaskOrFail(), with
        // calls in 5.1_repair_after_cut.cpp and partial_preemption.cpp.
        bool finish(bool completed);
    };

    BlockingRouteRepair *active_route_repair = nullptr;
    // Charge a finished routing attempt to the watchdog and log the remaining allowance.
    // Called by RouteDesign::BlockingRouteRepair::~BlockingRouteRepair() and TaskCongestionDiagnostic::~TaskCongestionDiagnostic().
    void finishWatchdogAttempt(const RouteTask &task, bool counted);
    // Check whether the live request may preempt a route in this stage.
    // Called by RouteDesign::sinkMoving(), RouteDesign::preemptGroundingTerminal(),
    // RouteDesign::preemptTakeoff(), RouteDesign::rememberCutRoute(), RouteDesign::unrouteSourceTree() and
    // traceMovingConnection().
    bool canCutRoutes() const;
    // Check whether the active requester has displaced a route that needs repair.
    // Called by RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving() and RouteDesign::prepareFanoutBatchTask().
    bool hasCutRoutes() const;
    // Check whether this route task refers to a cut owned by the active repair request.
    // Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
    // RouteDesign::prepareRouteTaskEndpoints(), RouteDesign::routeTaskOrFail() and
    // RouteDesign::unrouteSourceTree().
    // Cut records carry individual net and binding identities.
    bool routeWasCut(const RouteTask &task) const;
    // Record a cut binding under the active routing request for subsequent repair.
    // Called by RouteDesign::sinkMoving(), RouteDesign::preemptGroundingTerminal(),
    // RouteDesign::preemptTakeoff() and RouteDesign::unrouteSourceTree().
    void rememberCutRoute(rtl::Net &net, size_t index);
    // Reconnect one invalidated binding while the requesting route stays leased.
    // Called by RouteDesign::BlockingRouteRepair::finish(), with calls in 6.2_finish_retained_gap.cpp.
    bool repairCutRoute(RouteTask &task, size_t binding_index, bool hard_failure);
    bool inFanoutRoutingStage() const;
    bool repairKeepsSourceTree(const RouteTask &task) const;
    bool trimFailedFanout(const RouteTask &task);
    bool queueRepairRestart(const RouteTask &task);
    bool repairRestartQueued(const RouteTask &task) const;

    struct RouteBatchResult
    {
        size_t before = 0;
        size_t after = 0;
        size_t completed = 0;
        size_t placement_completed = 0;
        size_t active = 0;
        size_t advanced = 0;
        size_t changed = 0;
        size_t attempted = 0;
        size_t deferred_fanout = 0;
        // End the stage immediately; tasks.front() is the unfinished connection
        // that must enter routing before any remaining task is attempted.
        bool failed = false;
        std::vector<std::string> attempted_names;
    };

    RouteBatchResult routeRepairRestarts(std::string_view stage, int attempt_budget,
                                         bool moving, std::vector<RouteTask> *deferred,
                                         std::vector<RouteTask> &moving_source_retries,
                                         MovingStageState<RouteTask> *moving_state = nullptr);

    struct DebugRouteWatch
    {
        RouteTask task;
        bool initialized = false;
    };

    // Validate shared fanout prefixes and rebuild damaged source trees in place.
    // Called by RouteDesign::routeDesign(), with calls in repair_prefixes.cpp.
    void checkSharedRoutePrefixOwners(rtl::Design &design);
    // Keep one trunk task per physical driver and defer its siblings to Fanouts.
    // Used in routing_puzzle.cpp.
    static void scheduleOneSeedPerSource(std::vector<RouteTask> &tasks,
                                         std::vector<RouteTask> &generic_tasks,
                                         std::vector<RouteTask> &fanout_tasks);
    std::vector<RouteTask> route_todo;
    std::vector<RouteTask> pending_route_todo;
    std::vector<RouteTask> repair_restart_todo;
    std::vector<RouteTask> constant_repair_todo;
    std::vector<RouteTask> fanout_route_todo;
    // Sink-routing tasks stay parked until Fanout routing has finished.
    std::vector<RouteTask> moving_destination_todo;
    // Failed Basic trunks wait here for Moving Trunks. During Moving this
    // queue parks tasks outside the current relocation focus.
    std::vector<RouteTask> moving_deferred_todo;
    bool fanout_stage = false;
    bool fanout_preemption_enabled = true;
    bool route_preemption_enabled = true;
    // Physical source trees rebuilt by one relocation are mutually protected;
    // focused preemption remains available against unrelated transit routes.
    std::unordered_set<std::string> preemption_protected_source_keys;
    bool protected_route_preemption_enabled = false;
    bool moving_trunks_stage = false;
    bool moving_stage = false;
    rtl::Inst *moving_focus_inst = nullptr;
    // Active upstream cells prevent recursive relocation through a feedback
    // cycle.
    std::unordered_set<rtl::Inst *> moving_input_cells;
    std::unordered_map<uintptr_t, std::vector<uint64_t>> move_tried_placements;
    std::unordered_map<uintptr_t, size_t> moving_source_probe_offsets;
    std::unordered_map<uintptr_t, int> move_failed_scans;
    std::unordered_set<uintptr_t> move_finished_insts;
    std::unordered_set<std::string> source_route_marks;
    // Logical source-tree membership is stable across bounded route retries.
    // Index it once so congestion invalidation never scans every design net.
    std::unordered_map<std::string, std::vector<rtl::Net *>> source_route_nets;
    // Physical passthrough insertion records source replacements lazily so a
    // large task queue is canonicalized once per pass rather than per source.
    std::unordered_map<std::string, std::pair<rtl::Inst *, std::string>>
        source_endpoint_retargets;

    struct FanoutBranchIndexEntry
    {
        rtl::Inst *owner = nullptr;
        size_t route_index = 0;
        size_t prefix_size = 0;
        fpga::Tile *tile = nullptr;
        int dst = -1;
        std::string dst_wire;
        std::string route_name;
    };

    struct FanoutEndpointIndexEntry
    {
        rtl::Inst *owner = nullptr;
        size_t route_index = 0;
        size_t fragment_index = 0;
    };

    struct FanoutBranchIndex
    {
        std::vector<FanoutBranchIndexEntry> branches;
        // Count physical private forks, not replicated shared prefixes. Rebuilt
        // from live bindings when preemption or a new pass invalidates the
        // index.
        std::unordered_map<fpga::Tile *, size_t> forks_by_tile;
        std::unordered_map<rtl::Inst *, std::unordered_set<size_t>>
            indexed_routes;
        std::unordered_map<fpga::Tile *, std::unordered_set<int>> indexed_nodes;
        std::unordered_map<fpga::Tile *, std::vector<size_t>> branches_by_tile;
        std::unordered_map<fpga::Tile *, std::vector<FanoutEndpointIndexEntry>>
            endpoints_by_tile;
    };

    // Fanout adds one route at a time to a source tree. Keep a pass-local index
    // so every suffix only indexes its newly completed route instead of
    // rescanning every shared prefix in the tree.
    std::unordered_map<std::string, FanoutBranchIndex> fanout_branch_indexes;
    // Diagnostic history only. Eligibility is determined by physical endpoint /
    // transit ownership, never by the names of previously displaced routes.
    PreemptionBlockers preempted_route_blockers;
    DebugRouteWatch debug_route_watch;
    RouteTask debug_active_route_task;

    struct FailureVisualizationPath
    {
        RouteTask task;
        std::vector<fpga::Wire> route;
    };

    // Recent unleased failed-search paths retained solely for terminal output.
    std::vector<FailureVisualizationPath> failure_visualization_paths;
    bool debug_active_route_task_valid = false;
    uint64_t failure_sequence = 0;
    // Branch indexes are pass-local.
    // Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch().
    void resetPassPreemptionState();
    // Check the routing deadline and report the active work when the watchdog latches.
    // Called by RouteDesign::moveInputSources(), RouteDesign::sinkMoving(),
    // RouteDesign::moveUnfinishedDestinationImpl(), RouteDesign::moveUnfinishedTrunk(),
    // RouteDesign::driverMoving(), RouteDesign::noteRouteTaskRetired(),
    // RouteDesign::performMovingRelocation(), RouteDesign::preemptGroundingTerminal(),
    // RouteDesign::preemptTakeoff(), RouteDesign::repairTaskGapsImpl(), RouteDesign::routeDesign(),
    // RouteDesign::routeFanoutConnection(), RouteDesign::routeTaskBatch(), RouteDesign::routeTaskOrFail(),
    // RouteDesign::tryCompleteMovingSourcePrefix(), RouteDesign::updateRouteProgressRemaining(),
    // RouteDesign::visitTakeoffJumps(), installRetainedFork(), moveTrunkSink(), repairFromRetainedFork(),
    // traceFixedConnection(), traceMovingConnection() and visitTrunkGrounding(), with calls in
    // destination_direct_move.cpp and moving_test.cpp,
    // also exercised by 2.3_trace_forward_moving_destination.cpp.
    bool routeStageSearchCancelled();
    // Count each unfinished Moving Fanout connection once at a watchdog window boundary.
    // Called by RouteDesign::routeStageSearchCancelled().
    size_t movingFanoutWatchdogRemainingTasks() const;
    // A stage transition starts a fresh watchdog; re-entering the same stage keeps its existing deficient-window history.
    // Called by RouteDesign::routeDesign(), with calls in arena_test.cpp and moving_test.cpp.
    void resetRouteProgressWatchdog(size_t stage, std::string stage_name,
                                    size_t remaining_tasks, int window_seconds,
                                    unsigned low_progress_windows);
    // Queue compaction supplies the exact outstanding count after each pass.
    // Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign(), with calls in moving_test.cpp.
    void updateRouteProgressRemaining(size_t remaining_tasks);
    // Count a completed or handed-off task before pass compaction.
    // Called by RouteDesign::routeDesign(), RouteDesign::routeTaskBatch() and RouteDesign::routeTaskOrFail().
    void noteRouteTaskRetired();
    // Create a bounded backward Docking index backed by the router's shared connectivity cache.
    // Called by RouteDesign::failRouting(), RouteDesign::driverMoving(),
    // RouteDesign::repairTaskGapsImpl(), RouteDesign::tryCompleteMovingSourcePrefix(),
    // auditMovingInputFailure(), moveTrunkSink(), traceFixedConnection() and traceMovingConnection(), with
    // calls in 1.4_trace_docking_5x5.cpp, 3.3_endpoint_preemption_proof.cpp, 6.1_close_nearby_gap.cpp,
    // moving_test.cpp, source_boundary_restarts.cpp, source_candidate_inputs.cpp and source_local_output.cpp.
    //
    // Each active search owns its bounded view; only resolved topology is shared.
    BackwardResolveIndex backwardDockingIndex(fpga::Coord center, int radius);
    // Walk the instance connections to collect the routing tasks for this run.
    // Called by RouteDesign::collectRouteTasks() and RouteDesign::routeDesign(), with calls in multi_clock.cpp.
    void collectRouteTasks(rtl::Inst &inst, RegBunch *bunch = nullptr);
    // Dispatch a batch of eligible routing tasks and summarize the remaining work.
    // Called by RouteDesign::routeDesign(), with calls in arena_test.cpp, fanout_shared_input_repair.cpp,
    // fanout_trunk_handoff.cpp, moving_incident_retry.cpp, moving_test.cpp, multi_clock.cpp,
    // recursive_moving.cpp, routing_puzzle.cpp and source_candidate_inputs.cpp.
    RouteBatchResult
    routeTaskBatch(RouteTaskMode mode, std::vector<RouteTask> &tasks,
                   size_t task_limit = std::numeric_limits<size_t>::max(),
                   int recursion_limit = 5, bool allow_source_move = false);
    // Resolve the task's physical endpoints and prepare any required passthrough.
    // Called by RouteDesign::prepareFanoutBatchTask() and RouteDesign::routeNetTaskImpl().
    bool prepareRouteTaskEndpoints(RouteTask &task,
                                   bool allow_new_source_passthrough);
    // Route one task whose source is a database-declared local capability.
    // Called by RouteDesign::routeConstantTasksImmediately() and RouteDesign::routeNetTaskImpl(), with calls in
    // 10.1_const_competing_local_paths.cpp, 8.1_moving_source_find_place_preemption.cpp,
    // 8.3_moving_trunks_move_grounding_preemption.cpp, 9.1_const_repair_during_preemption.cpp,
    // grounding_preemption.cpp and partial_preemption.cpp.
    bool routeDistributedLocalTask(RouteTask &task);
    // Rebuild constant branches invalidated by a placement change before the move is exposed to ordinary routing.
    // Called by RouteDesign::moveInputSources() and RouteDesign::sinkMoving(), with calls in grounding_preemption.cpp.
    // Each constant task requires its own routing attempt and result.
    bool routeConstantTasksImmediately(std::vector<RouteTask> &tasks,
                                       std::string *fail_reason = nullptr);
    // Rebuild released Const loads at a routing pass boundary.
    // Called by routeDesign() and 9.1_const_repair_during_preemption.cpp.
    void retryConstantRepairs();
    // Route one net task and finish repairs for routes displaced by the attempt.
    // Called by RouteDesign::moveInputSources(), RouteDesign::repairCutRoute(),
    // RouteDesign::routeFanoutConnection() and RouteDesign::routeTaskOrFail(), with calls in
    // 2.1_finish_to_local_also_preemption.cpp, 2.2_trace_forward.cpp, 2.4_trace_forward_docking_5x5.cpp,
    // 3.3_endpoint_preemption_proof.cpp, 7.5_moving_preserves_deferred_fanout.cpp, arena_test.cpp,
    // destination_output_island.cpp, destination_retained_shared_ce.cpp, destination_triangle.cpp,
    // fanout_diagnostic_work.cpp, moving_preemption_cycle.cpp, moving_test.cpp,
    // numeric_transit_annotations.cpp, recursive_moving.cpp and source_candidate_inputs.cpp.
    bool routeNetTask(RouteTask &task, int depth = 0,
                      route_detail::MovingForwardProbe probe = route_detail::MovingForwardProbe::normal);
    // Query the live physical binding, not a cached whole-net completion flag.
    // Called by RouteDesign::BlockingRouteRepair::finish(), RouteDesign::collectMovingSeedSources(),
    // RouteDesign::firstUnfinishedTask(), RouteDesign::moveInputSources(),
    // RouteDesign::sinkMoving(), RouteDesign::moveUnfinishedDestinationImpl(),
    // RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving(),
    // RouteDesign::performMovingRelocation(), RouteDesign::repairCutRoute(),
    // RouteDesign::retireCompletedMovingTasks(), RouteDesign::routeDesign(), RouteDesign::routeNetTaskImpl(),
    // RouteDesign::routeTaskBatch(), RouteDesign::routeTaskOrFail(), RouteDesign::unrouteSourceTree() and
    // traceMovingConnection(), with calls in 10.1_const_competing_local_paths.cpp, 2.2_trace_forward.cpp,
    // 4.2_docking_driver_preemption.cpp, 7.4_moving_destination_to_io.cpp,
    // 7.6_unattempted_fanout_at_placed_sink.cpp, 8.1_moving_source_find_place_preemption.cpp,
    // 8.2_moving_source_fix_inputs.cpp, 8.3_moving_trunks_move_grounding_preemption.cpp,
    // 9.1_const_repair_during_preemption.cpp, destination_input_order.cpp, destination_output_island.cpp,
    // destination_triangle.cpp, fanout_gap_replay.cpp, moving_completed_retirement.cpp,
    // moving_incident_retry.cpp, moving_input_crossbar_replay.cpp, moving_local_gap_routing.cpp,
    // moving_partial_routing.cpp, moving_preemption_cycle.cpp, moving_terminal_ownership.cpp, moving_test.cpp,
    // numeric_transit_annotations.cpp, recursive_moving.cpp, source_candidate_inputs.cpp,
    // source_exhausted_retry.cpp, source_input_frontier.cpp and source_local_input.cpp.
    bool routeTaskIsComplete(const RouteTask &task) const;
    // Check the Moving focus and its cached generated endpoint chain for this endpoint.
    // Called by RouteDesign::performMovingRelocation(), RouteDesign::routeDesign() and RouteDesign::taskMatchesMovingFocus().
    bool movingFocusContainsEndpoint(MovingStageState<RouteTask> &moving,
                                    rtl::Inst *endpoint);
    // Decide whether the task belongs to the current source or destination Moving focus.
    // Called by RouteDesign::performMovingRelocation(), RouteDesign::routeDesign() and routeRepairRestarts().
    bool taskMatchesMovingFocus(MovingStageState<RouteTask> &moving,
                                const RouteTask &task);
    // Find the unfinished task across the router's active and deferred queues.
    // Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
    const RouteTask *
    firstUnfinishedTask(const MovingStageState<RouteTask> &moving) const;
    // Count live tasks remaining in the requested routing stage.
    // Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
    size_t stageRemainingTasks(const MovingStageState<RouteTask> &moving,
                               size_t stage_index) const;
    // Derive the relocation cooldown from the placements already tried for the cluster.
    // Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
    int movingCooldownEpochs(rtl::Inst *inst) const;
    // Remove finished Moving tasks and report how many were retired.
    // Called by RouteDesign::performMovingRelocation(), RouteDesign::restoreMovingDeferredTasks() and RouteDesign::routeDesign().
    size_t dropCompletedMovingTasks(std::vector<RouteTask> &tasks,
                                   const char *queue_name);
    // Return deferred Moving tasks to their routing queues.
    // Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
    void restoreMovingDeferredTasks(MovingStageState<RouteTask> &moving);
    // Test the focus's source trunks or incident routes for completion in the active stage.
    // Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
    bool movingFocusIsComplete(rtl::Inst &inst);
    // Collect the unfinished tasks required to finish the current Moving focus.
    // Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
    size_t collectMovingFocusTasks(rtl::Inst &inst, std::vector<RouteTask> &tasks);
    // Relocate unfinished endpoints and publish the remaining routing work.
    // Called by RouteDesign::routeDesign(), with calls in 7.5_moving_preserves_deferred_fanout.cpp,
    // 7.6_unattempted_fanout_at_placed_sink.cpp, 7.8_restore_takeoff_after_failed_repair.cpp,
    // 7.9_pending_generic_before_sibling.cpp, 7.13_moving_preserves_deadline_cancellation.cpp and
    // 8.4_moving_trunks_keep_unbound_output.cpp.
    bool performMovingRelocation(
        MovingStageState<RouteTask> &moving, int &low_progress_passes,
        std::span<route_detail::RouteStageReport> stage_reports,
        const std::function<void(const char *)> &print_stage_report);
    // Collect the pending seed drivers by physical source port.
    // Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch().
    // Each live task carries a separate source key and queue disposition.
    std::unordered_set<std::string>
    collectMovingSeedSources(std::vector<RouteTask> &tasks, bool active);
    // Check whether the task's driver still has a seed waiting for routing.
    // Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch().
    static bool movingSourceSeedPending(
        const std::unordered_set<std::string> &sources, const RouteTask &task);
    // Canonicalize Moving source endpoints and normalize trunk and sibling queue roles.
    // Called by RouteDesign::routeDesign().
    void normalizeMovingQueue();
    // Retire the same physical endpoints that recursive routing considers complete.
    // Called by RouteDesign::dropCompletedMovingTasks(), with calls in moving_completed_retirement.cpp.
    // Each task's completion must be checked against its current binding.
    size_t retireCompletedMovingTasks(std::vector<RouteTask> &tasks);
    // Reconstruct live inputs, including connections without a route binding yet.
    // Called by RouteDesign::sinkMoving(), RouteDesign::moveUnfinishedTrunk() and
    // RouteDesign::driverMoving(), with calls in destination_input_order.cpp,
    // destination_triangle.cpp, source_local_input.cpp and src/tests/pnr/pnr.cpp.
    std::vector<RouteTask> movingInputTasks(rtl::Inst &inst,
                                           rtl::Net *physical_net = nullptr);
    // Finish the requested inputs and report failure after an exhausted published move.
    // Called in 7.7_nested_trunk_displaced_fanout.cpp,
    // 8.2_moving_source_fix_inputs.cpp, 8.7_moving_trunks_bounds_fixed_forward_probe.cpp,
    // moving_input_peer_scope.cpp, moving_numeric_input_anchor.cpp and moving_test.cpp.
    bool moveInputSources(std::vector<RouteTask> &inputs, std::string *reason);
    // Finish each input at the parent placement and return failures to its placement search.
    // Called by RouteDesign::moveInputSources(), RouteDesign::sinkMoving(),
    // RouteDesign::moveTrunkForRequest() and RouteDesign::driverMoving().
    bool moveInputSources(std::vector<RouteTask> &inputs, std::string *reason,
                          MovingConnectionFailure &failure);
    // Give a connection disrupted by Moving one complete Repair attempt at its current placements.
    // Called by moveInputSources() and rerouteMovedOutputs().
    bool repairMovedConnection(RouteTask &task);
    // Route an open incident connection through the ordinary dispatch at its current placements.
    // Called by moveInputSources() and rerouteMovedOutputs() after Repair returns.
    bool reconnectPlacedConnection(RouteTask &task, route_detail::MovingForwardProbe probe);
    // Restore the outputs disrupted when their driver was moved.
    // Called by routeWithDriverMoving() and moveUnfinishedCell().
    bool rerouteMovedOutputs(std::vector<RouteTask> &outputs, std::string *reason,
                             MovingConnectionFailure &failure);
    // Repair a binding and synchronously finish any eligible endpoint cuts.
    // Used in 6.2_finish_retained_gap.cpp, fanout_complete_input.cpp, fanout_gap_replay.cpp and route_region_replay.cpp.
    bool repairTaskGaps(RouteTask &task, size_t binding_index,
                        size_t max_states = fpga::DEFAULT_ROUTE_REPAIR_STATES);
    // Report unsuccessful whole-connection attempts without treating them as complete.
    // Called by RouteDesign::routeDesign(), RouteDesign::routeInstTask() and RouteDesign::routeTaskBatch(),
    // with calls in 7.4_moving_destination_to_io.cpp, 7.6_unattempted_fanout_at_placed_sink.cpp,
    // 7.7_nested_trunk_displaced_fanout.cpp, 7.8_restore_takeoff_after_failed_repair.cpp, arena_test.cpp,
    // basic_transit_local.cpp, fanout_local_trunk.cpp,
    // fanout_numeric_grounding.cpp, fanout_numeric_seed.cpp, fanout_transit_local.cpp,
    // moving_foreign_victim.cpp, moving_incident_retry.cpp, moving_test.cpp, source_boundary_restarts.cpp,
    // source_candidate_inputs.cpp, source_input_branch_preemption.cpp and source_input_preemption.cpp.
    //
    // Basic and Fanouts can defer a failed connection and continue until stage cancellation.
    bool routeTaskOrFail(RouteTask &task, std::string_view stage,
                         int attempt_budget = 5, bool hard_failure = true,
                         bool allow_source_move = false,
                         bool defer_soft_failure = false);
    bool complete_routes_only = false;
    // Route one Fanout and complete repairs for any displaced bindings.
    // Called by RouteDesign::routeNetTaskImpl(), with calls in 2.2_trace_forward.cpp, 6.1_close_nearby_gap.cpp,
    // 7.0_moving_destination_find_branch.cpp, 8.2_moving_source_fix_inputs.cpp, arena_test.cpp,
    // fanout_docking_owner.cpp, fanout_numeric_seed.cpp and moving_test.cpp.
    bool routeFanoutTask(RouteTask &task, int depth = 0,
                         route_detail::MovingForwardProbe probe = route_detail::MovingForwardProbe::normal);
    // Route an instance's input tasks up to the first blocking failure.
    // No in-tree callers.
    // Each input needs its own route attempt, stopping at the first blocking failure.
    bool routeInstTask(rtl::Inst &inst, int depth = 0);
    // Decide whether this task should emit deadline or net-filtered diagnostics.
    // Called by RouteDesign::logRouteTaskDecision(), RouteDesign::sinkMoving(),
    // RouteDesign::driverMoving(), RouteDesign::routeDesign(),
    // RouteDesign::routeDistributedLocalTask(), RouteDesign::routeNetTaskImpl() and
    // RouteDesign::routeTaskBatch(), with calls in moving_test.cpp.
    bool routeTaskDebugMatches(const RouteTask &task) const;
    // Log the routing decision together with the task's seed and binding state.
    // Called by RouteDesign::collectRouteTasks(), RouteDesign::moveInputSources(),
    // RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
    // RouteDesign::prepareFanoutBatchTask(), RouteDesign::routeDesign(), RouteDesign::routeNetTaskImpl() and
    // RouteDesign::routeTaskBatch().
    void logRouteTaskDecision(const char *phase, const RouteTask &task,
                              const std::string &detail = "") const;
    // Retain a bounded unleased physical attempt for terminal visualization.
    // Called by RouteDesign::driverMoving() and RouteDesign::tryCompleteMovingSourcePrefix().
    //
    // A newer attempt for the same route replaces its predecessor.
    void rememberFailureVisualizationPath(RouteTask task,
                                          std::vector<fpga::Wire> route);
    // Incremental orchestration keeps leases and reports failure to its caller.
    bool preserve_routes = false;
    // Dispatch the routing stages and report unfinished connections.
    // Called by Tech::routeDesign(), with calls in fanout_numeric_seed.cpp, fanout_search_budget.cpp,
    // fanout_shared_input_repair.cpp, fanout_trunk_handoff.cpp, fixed_endpoint_preemption.cpp,
    // fixed_endpoint_routing.cpp, 7.13_moving_preserves_deadline_cancellation.cpp and
    // 7.16_start_fanouts_from_retained_trunks.cpp.
    void routeDesign(std::list<Referable<RegBunch>> &bunch_list);
    // Traverse the design to draw placed instances and routed connections.
    // Called by RouteDesign::recurseDrawDesign() and RouteDesign::routeDesign().
    void recurseDrawDesign(rtl::Inst &inst, RegBunch *bunch, bool place,
                           int depth = 0);
    // Connect placed driver and sink ports through dedicated resources or the routing fabric.
    // Called by RouteDesign::routeNetTaskImpl().
    bool routePlacedConnection(
        rtl::Inst &from, const std::string &from_port, rtl::Inst &to,
        const std::string &to_port, std::vector<Wire> &wire, bool &complete,
        size_t attempt = 0, rtl::Net *net = nullptr,
        const std::string &route_name = std::string{});
    // Queue a routing task while maintaining its source index and retry state.
    // Called by RouteDesign::BlockingRouteRepair::finish(), RouteDesign::moveInputSources(),
    // RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
    // RouteDesign::prepareRouteTaskEndpoints(), RouteDesign::requeueNet(), RouteDesign::routeTaskOrFail() and
    // RouteDesign::unrouteSourceTree(), with calls in routing_puzzle.cpp.
    bool enqueueRouteTask(const RouteTask &task, std::vector<RouteTask> &queue);
    // Prepare physical passthrough endpoints and move every affected source-tree binding and queued task together, preserving one Generic seed for rerouting.
    // Called by RouteDesign::collectMovingSeedSources(), RouteDesign::collectMovingSourceTasks(),
    // RouteDesign::moveInputSources(), RouteDesign::sinkMoving(),
    // RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving(),
    // RouteDesign::movingInputTasks(), RouteDesign::movingSourceTrunksComplete(),
    // RouteDesign::normalizeMovingQueue(), RouteDesign::performMovingRelocation(),
    // RouteDesign::prepareRouteTaskEndpoints(), RouteDesign::repairCutRoute(),
    // RouteDesign::retireCompletedMovingTasks(), RouteDesign::routeDesign(), RouteDesign::routeNetTaskImpl(),
    // RouteDesign::routeTaskBatch() and RouteDesign::routeTaskOrFail(), with calls in
    // moving_completed_retirement.cpp.
    bool canonicalizeRouteTaskSource(RouteTask &task);
    // Index a net under its physical driver and port for later branch lookup.
    // Called by RouteDesign::collectRouteTasks(), RouteDesign::enqueueRouteTask(),
    // RouteDesign::sinkMoving(), RouteDesign::routeDesign(), RouteDesign::routeNetTaskImpl() and
    // RouteDesign::unrouteSourceTree(), with calls in Mesh.cpp, arena_test.cpp, destination_input_order.cpp,
    // destination_input_preemption.cpp, destination_output_island.cpp, destination_prefix_output.cpp,
    // destination_retained_shared_ce.cpp, destination_triangle.cpp, fanout_diagnostic_work.cpp,
    // fanout_numeric_seed.cpp, moving_input_peer_scope.cpp, moving_local_gap_routing.cpp,
    // moving_numeric_input_anchor.cpp, moving_partial_routing.cpp, moving_preemption_cycle.cpp,
    // moving_test.cpp, route_region_replay.cpp, source_candidate_inputs.cpp, source_input_frontier.cpp and
    // source_shared_terminal.cpp.
    void indexSourceRoute(rtl::Net *net, rtl::Inst *from,
                          const std::string &from_port);
    // Check the indexed source tree for a completed exit on the requested port.
    // Called by RouteDesign::collectMovingSourceTasks(), RouteDesign::moveInputSources(),
    // RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
    // RouteDesign::movingInputTasks(), RouteDesign::movingSourceTrunksComplete(),
    // RouteDesign::normalizeMovingQueue(), RouteDesign::performMovingRelocation(),
    // RouteDesign::prepareFanoutBatchTask(), RouteDesign::repairCutRoute(), RouteDesign::routeDesign() and
    // RouteDesign::routeTaskBatch(), with calls in fanout_numeric_seed.cpp, fanout_shared_input_repair.cpp,
    // fanout_trunk_handoff.cpp, moving_test.cpp and source_candidate_inputs.cpp.
    // Each indexed net has distinct bindings and physical source exits to inspect.
    bool sourceTreeHasCompleteExit(rtl::Inst &from,
                                   const std::string &from_port) const;
    // Recognize the empty binding of a Generic trunk whose source tree is gone.
    // Called by performMovingRelocation() and routeTaskOrFail().
    bool movingTrunkWasReleased(const RouteTask &task) const;
    // Check whether this driver has neither a committed nor a free Takeoff at its placement.
    // Called by performMovingRelocation() and routeTaskOrFail(), with calls in
    // 7.8_restore_takeoff_after_failed_repair.cpp, moving_test.cpp and source_candidate_inputs.cpp.
    bool movingSourceNeedsRelocation(const RouteTask &task) const;
    // Release the failed driver's source tree or the failed distributed Const net and queue its sinks.
    // Called by BlockingRouteRepair::constRepair(), BlockingRouteRepair::finish(), sinkMoving() and routeConstantTasksImmediately(), with calls in 7.8_restore_takeoff_after_failed_repair.cpp and 7.9_pending_generic_before_sibling.cpp.
    void unrouteFailedRepair(rtl::Net &net, rtl::Inst *from = nullptr,
                             const std::string &from_port = {},
                             std::vector<RouteTask> *restart = nullptr);
    // Count every routed branch that starts from the same physical source pin.
    // Used in moving_test.cpp.
    // Counts depend on the binding records associated with each candidate net.
    size_t sourceTreeRouteCount(rtl::Net &seed_net, rtl::Inst *from,
                                const std::string &from_port) const;
    // Check whether moving this source tree would disturb a finished instance.
    // No in-tree callers.
    bool sourceTreeTouchesFinishedInst(rtl::Net &seed_net, rtl::Inst *from,
                                       const std::string &from_port) const;
    // Unroute all bindings driven by one physical source port and queue the trunk and its Fanouts.
    // Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
    // RouteDesign::prepareRouteTaskEndpoints() and moveTrunkSink(), with calls in grounding_preemption.cpp and
    // moving_test.cpp.
    size_t unrouteSourceTree(rtl::Net &seed_net, rtl::Inst *from,
                             const std::string &from_port,
                             std::vector<RouteTask> *tasks = nullptr,
                             bool fanout = false,
                             bool include_empty_bindings = true,
                             bool repair_cuts = false);
    // Release the driver's bindings across logical aliases and queue its sinks.
    // Called by unrouteSourceTree() and unrouteFailedRepair().
    size_t unrouteSourceTreeImpl(rtl::Net &seed_net, rtl::Inst *from,
                                 const std::string &from_port,
                                 std::vector<RouteTask> *tasks, bool fanout,
                                 bool include_empty_bindings, bool repair_cuts);
    // Route an unfinished input at a new sink placement with blocking route repair.
    // Called by RouteDesign::moveUnfinishedDestinationImpl() and RouteDesign::performMovingRelocation(), with
    // calls in 7.0_moving_destination_find_branch.cpp, 7.2_moving_destination_preempt_place.cpp,
    // 7.3_moving_destination_fix_other_inputs.cpp, 7.13_moving_preserves_deadline_cancellation.cpp,
    // 7.14_moving_checks_later_grounding_before_detour.cpp, 7.15_moving_branches_from_inter_tile_jump.cpp,
    // destination_direct_move.cpp, destination_input_order.cpp,
    // destination_input_preemption.cpp, destination_output_island.cpp, destination_triangle.cpp,
    // moving_completed_retirement.cpp, moving_local_gap_routing.cpp, moving_partial_routing.cpp,
    // moving_preemption_cycle.cpp, moving_source_exit_preemption.cpp, moving_test.cpp, recursive_moving.cpp and
    // routing_puzzle.cpp.
    bool moveUnfinishedCell(const RouteTask &task,
                            std::vector<RouteTask> *moved_tasks = nullptr,
                            const RouteTask *trigger_task = nullptr,
                            std::string *fail_reason = nullptr,
                            bool replay_failed_candidates = false,
                            bool *already_complete = nullptr,
                            MovingConnectionFailure *parent_failure = nullptr);
    enum class MovingSourceAnchorResult
    {
        NoPrefix,
        Completed,
        Missed
    };

    // Complete one retained Generic prefix by routing backward from its sink to the newest reachable numeric landing; no placement is changed here.
    // No in-tree callers.
    MovingSourceAnchorResult tryCompleteMovingSourcePrefix(
        RouteTask &task, rtl::Inst &source, size_t max_expansions,
        fpga::NetRouteRef *missed_prefix = nullptr, size_t *expanded = nullptr);
    // Route an unfinished trunk with Moving enabled and finish its displaced routes.
    // Called by RouteDesign::moveUnfinishedDestinationImpl(),
    // RouteDesign::performMovingRelocation() and RouteDesign::routeTaskOrFail(), with calls in
    // 1.1_start_from_local_also_preemption.cpp, 1.3_trace_backward_moving_source.cpp,
    // 1.4_trace_docking_5x5.cpp, 4.2_docking_driver_preemption.cpp, 4.3_docking_driver_io.cpp,
    // 8.1_moving_source_find_place_preemption.cpp, 8.2_moving_source_fix_inputs.cpp,
    // 8.3_moving_trunks_move_grounding_preemption.cpp, 8.8_nested_trunk_allows_parent_retry.cpp,
    // 9.1_const_repair_during_preemption.cpp,
    // destination_triangle.cpp, moving_fixed_cells.cpp, moving_test.cpp, recursive_moving.cpp,
    // source_candidate_inputs.cpp, source_exhausted_retry.cpp, source_input_branch_preemption.cpp,
    // source_input_frontier.cpp, source_input_path_reuse.cpp, source_input_preemption.cpp,
    // source_input_preflight.cpp, source_local_input.cpp, source_local_output.cpp, source_shared_terminal.cpp
    // and src/tests/pnr/pnr.cpp.
    bool moveUnfinishedTrunk(RouteTask &task,
                              std::vector<RouteTask> *moved_tasks = nullptr,
                              std::string *fail_reason = nullptr,
                              size_t *released_prefixes = nullptr,
                              bool *source_moved = nullptr,
                              bool *candidate_retryable = nullptr);
    // Establish a trunk from Grounding, relocating the driver when allowed.
    // Called by moveUnfinishedTrunk(), moveInputSources(), routeWithSinkMoving(), performMovingRelocation() and routeTaskOrFail().
    bool routeWithDriverMoving(RouteTask &task, std::vector<RouteTask> *moved_tasks = nullptr,
                      std::string *fail_reason = nullptr, size_t *released_prefixes = nullptr,
                      bool *source_moved = nullptr, bool *candidate_retryable = nullptr,
                      MovingConnectionFailure *parent_failure = nullptr,
                      bool fixed_endpoints = false);
    // Retain the most precise numeric frontier reached by an unsuccessful task.
    // Called by RouteDesign::repairCutRoute(), RouteDesign::repairTaskGapsImpl() and RouteDesign::routeNetTaskImpl().
    //
    // Failure visualization uses this coordinate instead of guessing from pins.
    void
    rememberRouteTaskFailure(RouteTask &task,
                             const std::vector<fpga::Wire> *route = nullptr);
    // Preserve chronological failure evidence without affecting search or leases.
    // Called by RouteDesign::driverMoving(), RouteDesign::rememberRouteTaskFailure() and
    // RouteDesign::tryCompleteMovingSourcePrefix(), with calls in moving_test.cpp.
    void recordRouteTaskFailure(RouteTask &task, fpga::Coord coord,
                                fpga::CBNodeNameType type, int node);
    // Report a failed task and latch stage failures. Capture the first deferred route in each stage.
    // Called by RouteDesign::BlockingRouteRepair::constRepair(), RouteDesign::BlockingRouteRepair::finish(),
    // RouteDesign::checkSharedRoutePrefixOwners(), RouteDesign::sinkMoving(),
    // RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving(),
    // RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(), RouteDesign::routeTaskBatch(),
    // RouteDesign::routeTaskOrFail() and moveTrunkSink(), with calls in arena_test.cpp, basic_detour.cpp and
    // moving_test.cpp.
    void
    failRouting(const RouteTask *task, std::string_view reason,
                fpga::CBNodeNameType failure_node_type = fpga::CB_NODE_LOCAL,
                int failure_node = -1, bool hard_failure = true,
                bool continuing_stage = false);
    // Prove the required Takeoff and keep all outputs routable at the candidate placement.
    // Called by RouteDesign::driverMoving() and RouteDesign::routeInputSourceTry(), with calls in 1.4_trace_docking_5x5.cpp and source_local_input.cpp.
    bool routeOutTry(rtl::Inst &inst, fpga::Tile &resource_tile, int pos,
                     const std::string &required_port,
                     fpga::Tile &required_route_tile, int required_src,
                     BackwardTakeoffChoice &takeoff,
                     std::string *fail_reason = nullptr,
                     const BackwardTakeoffStateView *state_view = nullptr,
                     bool allow_busy_takeoff = false);
    // Try a physical Takeoff from the input driver's placed output.
    // Used in moving_test.cpp, source_boundary_restarts.cpp and source_candidate_inputs.cpp.
    bool
    routeInputSourceTry(rtl::Inst &driver, const std::string &port,
                        fpga::Tile &route_tile, int src,
                        BackwardTakeoffChoice &choice,
                        const BackwardTakeoffStateView *state_view = nullptr);
    // Find a new sink placement or use Moving Trunks for an eligible upstream driver.
    // Called by RouteDesign::sinkMoving(), RouteDesign::performMovingRelocation() and
    // RouteDesign::routeTaskOrFail(), with calls in 7.4_moving_destination_to_io.cpp, moving_fixed_cells.cpp,
    // moving_test.cpp, source_candidate_inputs.cpp and source_exhausted_retry.cpp.
    bool moveUnfinishedDestination(
        RouteTask &task, std::vector<RouteTask> *moved_tasks = nullptr,
        std::string *fail_reason = nullptr, bool allow_source_relocation = true);
    // Move a downstream sink and finish its disrupted connections.
    // Called by moveUnfinishedDestination(), rerouteMovedOutputs(), performMovingRelocation() and routeTaskOrFail().
    bool routeWithSinkMoving(RouteTask &task, std::vector<RouteTask> *moved_tasks = nullptr,
                    std::string *fail_reason = nullptr, bool allow_source_relocation = true,
                    MovingConnectionFailure *parent_failure = nullptr);
    // Free one exact grounding path atomically, trying later paths after rejection.
    // Called by RouteDesign::driverMoving(), RouteDesign::repairTaskGapsImpl(),
    // traceFixedConnection(), traceMovingConnection() and visitTrunkGrounding(), with calls in
    // grounding_preemption.cpp and partial_preemption.cpp.
    //
    // A non-null preview_releases performs only validation and returns the cut footprint; it does not mutate
    // routes, leases, counters, or pending tasks.
    GroundingTerminalPath preemptGroundingTerminal(
        fpga::Tile &tile, int local, NodeMask incoming_dsts,
        NodeMask unavailable_joints, const RouteTask &task,
        const GroundingTerminalPath &required_path,
        std::vector<fpga::RouteCutNode> *preview_releases = nullptr,
        bool allow_complete_victim = true,
        std::span<const fpga::Wire> requester = {},
        const fpga::RouteCutNode *incoming_cut = nullptr);
    // Release a privately owned local Const branch for a proven endpoint path.
    // Called by RouteDesign::preemptGroundingTerminal() and RouteDesign::preemptTakeoff().
    bool preemptLocalConstBranch(fpga::Tile &tile,
        const std::vector<fpga::RouteCutNode> &cuts,
        std::span<const fpga::Wire> requester,
        std::vector<fpga::RouteCutNode> *preview_releases);
    // Moving Trunks is complete when every source touched by the moved cluster owns one completed trunk; secondary bindings remain deferred fanouts.
    // Called by RouteDesign::movingFocusIsComplete().
    // Each unfinished task can belong to a different trunk or branch.
    bool movingSourceTrunksComplete(rtl::Inst &inst);
    // Rebuild one Generic trunk task per missing physical source and park every already-seeded secondary binding for the later Fanouts stage.
    // Called by RouteDesign::collectMovingFocusTasks().
    // Tasks must be classified individually by source role before queuing them.
    size_t collectMovingSourceTasks(rtl::Inst &inst,
                                    std::vector<RouteTask> &trunk_tasks,
                                    std::vector<RouteTask> &fanout_tasks);
    // Release only unfinished Basic prefixes before route-first source routing.
    // Completed source trees and deferred fanout branches remain leased.


    // Cut only the exact first jump of a proven Takeoff.
    // Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
    // RouteDesign::repairTaskGapsImpl(), installRetainedFork(), traceFixedConnection() and
    // traceMovingConnection(), with calls in 5.1_repair_after_cut.cpp and fanout_gap_replay.cpp.
    static bool preemptTakeoff(
        RouteDesign *router, const fpga::Wire &takeoff, const RouteTask &task,
        bool allow_complete_victim,
        std::vector<fpga::RouteCutNode> *preview_releases = nullptr,
        bool preview_moving_placement = false,
        bool preview_traced_landing = false,
        std::span<const fpga::Wire> requester = {},
        std::span<rtl::Inst *const> detached_source_cluster = {});
    // Visit physical first jumps in angle order.
    // Called by RouteDesign::sinkMoving(), RouteDesign::repairTaskGapsImpl(), repairThroughContinuedTakeoff() and traceMovingConnection().
    static bool visitTakeoffJumps(
        RouteDesign &router, fpga::Tile &tile, int node,
        fpga::CBNodeNameType type, fpga::Coord aim,
        absl::FunctionRef<bool(const fpga::Wire &, fpga::Tile &)> visit);
    // Trace a placed connection or advance its source-connected prefix.
    // Called by RouteDesign::routeNetTask().
    bool routeNetTaskImpl(RouteTask &task, int depth, route_detail::MovingForwardProbe probe);
    // Trace a Fanout from a source-connected branch to its placed sink.
    // Called by RouteDesign::routeFanoutTask().
    bool routeFanoutConnection(RouteTask &task, int depth, route_detail::MovingForwardProbe probe);
    // Prepare one Fanout task for the batch or defer it until its trunk exists.
    // Called by RouteDesign::routeTaskBatch().
    bool prepareFanoutBatchTask(RouteTask &task, RouteBatchResult &result);
    // Apply the caller's victim protection to Grounding during a repair.
    // Called by RouteDesign::repairCutRoute() and RouteDesign::repairTaskGaps().
    bool repairTaskGapsImpl(
        RouteTask &task, size_t binding_index, size_t max_states, bool blocking_cut = false);

    // Incident connections from one accepted placement are handled by the calling routing task.
    struct MovedRouteConnections
    {
        std::vector<RouteTask> inputs;
        std::vector<RouteTask> outputs;
        rtl::Inst *cell = nullptr;
        rtl::Net *trigger_net = nullptr;
        uint64_t trigger_route_id = 0;
        std::optional<size_t> retained_prefix;
        bool driver_stays_placed = false;
    };

    // Trace to a legal destination placement and route the trigger.
    // Called by RouteDesign::moveUnfinishedCell().
    bool sinkMoving(
        const RouteTask &task, std::vector<RouteTask> *moved_tasks,
        const RouteTask *trigger_task, std::string *fail_reason,
        bool replay_failed_candidates, bool *already_complete,
        MovedRouteConnections &connections, const std::string &recursive_connection_failure);

    struct TrunkSinkMove;
    // Trace backward to the mapped driver or a legal replacement placement.
    // Called by RouteDesign::routeWithDriverMoving().
    bool driverMoving(
        RouteTask &task,
        std::string *fail_reason, size_t *released_prefixes, bool *source_moved,
        bool *candidate_retryable, TrunkSinkMove &sink_move,
        MovedRouteConnections &connections, const std::string &recursive_input_failure,
        bool allow_sink_move, bool fixed_endpoints);

    // Classify displaced driver outputs after reconnecting its inputs.
    // Called by routeWithDriverMoving().
    void queueMovedDriverOutputs(const RouteTask &trigger, std::vector<RouteTask> &outputs,
                                 std::vector<RouteTask> *moved_tasks, bool inputs_completed);

    // Dispatch sink relocation and handle upstream relocation for fixed endpoints.
    // Called by RouteDesign::routeWithSinkMoving().
    bool moveUnfinishedDestinationImpl(
        RouteTask &task, std::vector<RouteTask> *moved_tasks,
        std::string *fail_reason, bool allow_source_relocation,
        MovingConnectionFailure *parent_failure);

    png_draw image;
};

// Repair a branch by attaching to an exact same-source terminal connection.
// Called by RouteDesign::repairTaskGapsImpl(), RouteDesign::routeFanoutConnection() and reuseCompletedMovedInput().
bool attachSharedDestinationLocalFanout(
    RouteDesign::RouteTask &task,
    const RouteDesign::FanoutBranchIndex &branch_index,
    const std::vector<fpga::Tile *> &to_route_tiles);

namespace route_detail
{
// Borrow the complete Grounding from this exact DST to a same-source input.
// Called by RouteDesign::sinkMoving() during placement validation.
std::vector<fpga::Wire> borrowCompleteRepairTerminal(
    const RouteDesign::RouteTask &task, fpga::Tile &tile, int dst, int pin,
    absl::FunctionRef<bool(rtl::Inst *)> moved_endpoint);
}

class RouteCongestionTrace;

// Shared scheduler utilities used by RouteDesign and its repair dispatcher.
// Called by InputRouteProtection::protect(), RouteDesign::canonicalizeRouteTaskSource(),
// RouteDesign::checkSharedRoutePrefixOwners(), RouteDesign::collectMovingSeedSources(),
// RouteDesign::collectMovingSourceTasks(), RouteDesign::collectRouteTasks(), RouteDesign::indexSourceRoute(),
// RouteDesign::driverMoving(), RouteDesign::movingSourceNeedsRelocation(),
// RouteDesign::movingSourceSeedPending(), RouteDesign::normalizeMovingQueue(),
// RouteDesign::performMovingRelocation(), RouteDesign::preemptGroundingTerminal(),
// RouteDesign::preemptTakeoff(), RouteDesign::prepareRouteTaskEndpoints(), RouteDesign::routeDesign(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeTaskBatch(), RouteDesign::routeTaskIsComplete(),
// RouteDesign::scheduleOneSeedPerSource(), RouteDesign::sourceTreeHasCompleteExit(),
// RouteDesign::sourceTreeRouteCount(), RouteDesign::sourceTreeTouchesFinishedInst(),
// RouteDesign::unrouteSourceTree(), TaskCongestionDiagnostic::definition(),
// completeIndexedFanoutSeedBindings(), incompleteMovingSourceBindings(), movingConnectedPrefixSize() and
// preemptionOwnerIsProtected(), with calls in 7.0_moving_destination_find_branch.cpp and
// 8.2_moving_source_fix_inputs.cpp.
std::string sourceRouteKey(const rtl::Inst *inst, const std::string &port);
// Merge an existing task's state or append the new task to the queue.
// Called by RouteDesign::collectMovingSourceTasks(), RouteDesign::sinkMoving(),
// RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving(), RouteDesign::movingInputTasks(),
// RouteDesign::normalizeMovingQueue(), RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(),
// RouteDesign::scheduleOneSeedPerSource(), RouteDesign::unrouteSourceTree(),
// collectIncompleteIncidentRouteTasks() and collectIncompleteRouteTasks().
// Task identity and retry state must be compared against individual queue entries.
bool appendUniqueRouteTask(std::vector<RouteDesign::RouteTask> &queue,
                           const RouteDesign::RouteTask &task);
} // namespace pnr

namespace pnr::route_detail
{

// Report the mapped terminal paths and owners at each candidate Tile.
// Called by RouteDesign::routeDesign() and dumpBasicUnfinishedDiagnosticsLog().
void logTargetTileEntryTable(const RouteDesign::RouteTask &task,
                             const char *context);

// Print candidate route tiles and entry masks for the destination pin, separate from the current partial endpoint.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving() and dumpBasicUnfinishedDiagnosticsLog().
void dumpTargetCandidateSummaryLog(const RouteDesign::RouteTask &task,
                                   size_t task_index);

// Log the nodes and ownership of route fragments.
// Called by RouteDesign::failRouting(), RouteDesign::driverMoving() and dumpBasicUnfinishedDiagnosticsLog().
void dumpRouteFragmentDiagnostics(const RouteDesign::RouteTask &task,
                                  size_t task_index,
                                  const std::vector<fpga::Wire> &route);

// Log a bounded sample of unfinished tasks and their frontiers.
// Called by RouteDesign::routeDesign() and dumpTimeoutQueue().
void dumpBasicUnfinishedDiagnosticsLog(
    const std::vector<RouteDesign::RouteTask> &route_todo, int stage_pass,
    const char *reason, bool detailed = true);

// Dump all routable state needed to trace a timeout without rerunning the placer.
// Called by RouteDesign::routeDesign().
void dumpFullRoutingState(
    const std::string &filename,
    const std::vector<RouteDesign::RouteTask> &route_todo,
    const std::vector<RouteDesign::RouteTask> &fanout_route_todo,
    const std::vector<RouteDesign::RouteTask> &pending_route_todo,
    const std::vector<RouteDesign::RouteTask> &moving_deferred_todo,
    rtl::Design *active_design);

// Log the unfinished tasks in one scheduler queue at stage timeout.
// Called by RouteDesign::routeDesign().
void dumpTimeoutQueue(const std::vector<RouteDesign::RouteTask> &tasks,
                      const char *queue_name, const char *stage_name,
                      const char *failure_kind, int stage_pass);

} // namespace pnr::route_detail

namespace pnr::route_detail
{

struct RouteSearchReport;

// Trace fixed endpoints whose mapped inputs admit local search or full Grounding.
// Called by RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection() and
// extendPartialRoute(), with calls in Mesh.cpp and fanout_gap_replay.cpp.
bool traceFixedConnection(
    fpga::Tile &from, fpga::Tile &to, int from_pos, rtl::Inst &dst_inst,
    const std::string &to_port, std::vector<fpga::Wire> &wire, int iteration_limit,
    bool start_from_dst, const std::string &start_dst_wire, bool *complete,
    RouteDesign::RouteStats *stats, RouteDesign *router, rtl::Net *current_net,
    bool branch_from_existing, rtl::Inst *current_source,
    const std::string &current_source_port,
    const std::string &current_route_name, NodeMask pins,
    bool debug_attempt, RouteSearchReport *report, bool allow_takeoff_preempt,
    bool allow_docking_terminal_preempt, const NodeMask *resume_sources = nullptr,
    std::span<const fpga::Wire> retained_prefix = {},
    size_t *docking_budget = nullptr);

// Continue a retained prefix from its open endpoint toward the requested sink.
// Called by RouteDesign::routeFanoutConnection() and RouteDesign::routeNetTaskImpl().
bool extendPartialRoute(
    std::vector<fpga::Wire> &route, rtl::Inst &to, const std::string &to_port,
    int iteration_limit, bool &complete,
    RouteDesign::RouteStats *stats = nullptr, RouteDesign *router = nullptr,
    rtl::Net *current_net = nullptr, rtl::Inst *current_source = nullptr,
    const std::string &current_source_port = std::string{},
    const std::string &current_route_name = std::string{},
    bool *root_blocked = nullptr, bool allow_docking_terminal_preempt = false,
    RouteSearchStack *search = nullptr);
// Merge retry and Fanout progress when two queue entries describe the same task.
// Called by RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(), appendUniqueRouteTask() and deduplicateRouteTasks().
void mergeRouteTaskState(RouteDesign::RouteTask &old,
                         const RouteDesign::RouteTask &task);
// Compare the net, endpoint instances and port identity of two routing tasks.
// Called by RouteDesign::enqueueRouteTask(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(),
// appendUniqueRouteTask(), deduplicateRouteTasks() and sameVisualizationRouteTask().
bool sameRouteTask(const RouteDesign::RouteTask &left,
                   const RouteDesign::RouteTask &right);
// Rebuild large scheduler queues in insertion order with expected O(n) identity lookup; focus rotation otherwise performs quadratic duplicate scans.
// Called by RouteDesign::retireCompletedMovingTasks() and RouteDesign::routeDesign().
// Duplicate tasks carry retry state that must be merged with their individual queue entries.
void deduplicateRouteTasks(std::vector<RouteDesign::RouteTask> &tasks);
// Finish a placed Moving connection from a nearby branch, with a bounded probe before backward Moving Trunks.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeFanoutConnection() and
// RouteDesign::routeNetTaskImpl(), with calls in 9.1_const_repair_during_preemption.cpp, SourceInputFixture.h,
// destination_prefix_output.cpp, fanout_gap_replay.cpp, moving_input_crossbar_replay.cpp and
// moving_terminal_ownership.cpp, 7.11_moving_prefers_nearby_branch.cpp,
// 7.14_moving_checks_later_grounding_before_detour.cpp,
// 7.15_moving_branches_from_inter_tile_jump.cpp and
// 8.7_moving_trunks_bounds_fixed_forward_probe.cpp.
bool traceMovingConnection(RouteDesign &router, RouteDesign::RouteTask &task,
                           bool allow_complete_victim = true,
                           MovingForwardProbe probe = MovingForwardProbe::normal);
class TaskCongestionDiagnostic
{
  public:
    inline static thread_local TaskCongestionDiagnostic *current = nullptr;

    // Start a diagnostic attempt and save the enclosing route task's attempt identifier.
    // Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
    // RouteDesign::routeDistributedLocalTask(), RouteDesign::routeFanoutConnection() and
    // RouteDesign::routeNetTaskImpl().
    TaskCongestionDiagnostic(RouteDesign &router,
                             const RouteDesign::RouteTask &task,
                             const char *operation,
                             bool sample_source_input = false);

    // Detection can occur inside a running search.
    // Called by RouteDesign::routeStageSearchCancelled() and TaskCongestionDiagnostic::TaskCongestionDiagnostic().
    //
    // Activate lazily there too, rather than waiting for the next task to construct its diagnostic scope.
    void refresh();

    // Identify the live connection and its enclosing work before cancellation unwinds it.
    // Called by RouteDesign::routeStageSearchCancelled() and RouteSearchBudget::expired().
    // Walk the task stack because each scope has its own endpoint identity and timing.
    static void reportActiveTasks(std::string_view event);
    // Test whether source-input diagnostics are active for this attempt.
    // No in-tree callers.
    bool tracingSourceInput() const;

    // Close the task's diagnostic trace and hand watchdog accounting to its repair scope.
    // Called on scope exit in RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
    // RouteDesign::routeDistributedLocalTask(), RouteDesign::routeFanoutConnection() and
    // RouteDesign::routeNetTaskImpl().
    ~TaskCongestionDiagnostic();

  private:
    RouteDesign &router;
    const RouteDesign::RouteTask &task;
    const char *operation;
    TaskCongestionDiagnostic *previous;
    bool counted;
    fpga::RouteHistoryScope history;
    RouteTaskTiming timing;
    std::unique_ptr<RouteCongestionTrace> trace;
    bool timeout_trace = false;
    bool sampled_source_input = false;
    uint64_t attempt = 0;
    uint64_t parent_attempt = 0;
    bool record_attempt = false;
    std::chrono::steady_clock::time_point started;
    std::clock_t cpu_started = 0;
    size_t searches_before = 0, pops_before = 0, cuts_before = 0;
    RouteSearchCounts engine_expansions_before;

    // Write the net and endpoints that define the current diagnostic task.
    // Called by TaskCongestionDiagnostic::refresh().
    void definition();

    // Record the state of this task's bound route at the requested phase.
    // Called by TaskCongestionDiagnostic::refresh() and TaskCongestionDiagnostic::~TaskCongestionDiagnostic().
    // Each fragment carries a different index, type and physical position to report.
    void state(const char *phase);

};

} // namespace pnr::route_detail
