#include "RouteDump.h"
#include "RouteDesign.h"
#include "RouteSearchBudget.h"
#include "RouteFanouts.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "Docking.h"
#include "LocalSearch.h"
#include "RouteDiagnostic.h"
#include "FastSearch.h"
#include "InputRepairBudget.h"
#include "PinLookupCache.h"
#include "RouteRepair.h"
#include "RouteClocks.h"
#include "RoutePreemption.h"
#include "RouteSource.h"
#include "RouteTaskTiming.h"
#include "RouteVCC.h"
#include "SearchNodeMask.h"
#include "Tech.h"
#include "TraceRouteBackward.h"
#include "TraceRouteCommon.h"
#include "TraceRouteForward.h"
#include "Visualizer.h"
#include "Wire.h"

#include <absl/container/flat_hash_set.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <format>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <print>
#include <queue>
#include <sstream>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

using namespace pnr;
using namespace pnr::route_detail;
using technology::Tech;

// Compare whether two saved levels describe the same incoming edge.
// Called by RouteSearchStack::resume() and mergeRouteTaskState().
bool RouteSearchStack::Edge::operator==(const Edge &other) const
{
    return from.x == other.from.x && from.y == other.from.y &&
           to.x == other.to.x && to.y == other.to.y &&
           local == other.local && src == other.src &&
           dst == other.dst && joint == other.joint &&
           joint2 == other.joint2;
}

// Reset the saved continuation after the retained prefix changes.
// Called by RouteDesign::moveUnfinishedDestinationImpl(), RouteDesign::repairTaskGapsImpl(),
// RouteDesign::routeDesign(), RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::routeTaskBatch(), RouteDesign::routeTaskOrFail(), RouteSearchStack::resume(),
// extendPartialRoute(), rotateFanoutBranch() and traceMovingConnection().
void RouteSearchStack::clear()
{
    levels.clear();
}

// Reconcile the saved cursors with the retained prefix and destination.
// Called by extendPartialRoute(), with calls in moving_test.cpp.
// Scan the ordered fragments because mask operations cannot recover prefix order.
void RouteSearchStack::resume(std::span<const fpga::Wire> route,
                              fpga::Coord destination, int position)
{
    if (target.x != destination.x || target.y != destination.y ||
        target_pos != position)
    {
        clear();
        target = destination;
        target_pos = position;
    }

    size_t depth = 0;
    auto enter = [&](const Edge &edge)
    {
        if (depth < levels.size() && !(levels[depth].incoming == edge))
            levels.resize(depth);
        if (depth == levels.size())
            levels.push_back({edge, {}});
        ++depth;
    };

    for (const fpga::Wire &wire : route)
    {
        if (wire.type != fpga::Wire::WIRE_CROSSBAR || wire.jump < 0)
            continue;
        if (depth == 0)
            enter({wire.from, wire.from, wire.local, -1, wire.local});
        // This child has already been selected. A later pop resumes after
        // it.
        levels[depth - 1].tried_sources.setBit(wire.jump);
        enter({wire.from, wire.to, wire.local, wire.jump, wire.dst,
               wire.joint, wire.joint2});
    }

    levels.resize(depth);
}

// Reset the routing counters for a fresh statistics interval.
// Called by RouteDesign::routeDesign(), with calls in arena_test.cpp.
void RouteDesign::RouteStats::clear()
{
    *this = RouteStats{};
}

// Create a bounded backward Docking index backed by the router's shared connectivity cache.
// Called by RouteDesign::routeDesign(), RouteDesign::failRouting(), RouteDesign::driverMoving(),
// RouteDesign::repairTaskGapsImpl(), RouteDesign::tryCompleteMovingSourcePrefix(), auditMovingInputFailure(),
// moveTrunkSink(), traceFixedConnection() and traceMovingConnection(), with calls in 1.4_trace_docking_5x5.cpp,
// 3.3_endpoint_preemption_proof.cpp, 6.1_close_nearby_gap.cpp, moving_test.cpp, source_boundary_restarts.cpp,
// source_candidate_inputs.cpp and source_local_output.cpp.
BackwardResolveIndex RouteDesign::backwardDockingIndex(fpga::Coord center,
                                                       int radius)
{
    // Component-level routing can use the active model without a Tech-bound
    // router. Match the numeric repair helpers' current-device convention.
    auto &device = fpga ? *fpga : fpga::Device::current();
    if (!docking_resolved_arcs_complete)
    {
        // Build the numeric incoming-edge graph once. Per-task indexes below
        // are lightweight radius views and never rescan the device grid.
        fpga::Coord device_center{device.size_width / 2,
                                  device.size_height / 2};
        int device_radius = std::max(device.size_width, device.size_height);
        buildBackwardResolveIndex(device, device_center, device_radius, {},
                                  &docking_resolved_arcs);
        docking_resolved_arcs_complete = true;
    }

    // Moving nests input proofs inside its source search. Returning a borrowed
    // cache entry lets a nested proof overwrite the still-active outer window.
    // A fresh lightweight view owns its bounds and memoized lookups, while all
    // views share the once-built numeric connectivity (no grid scan or copy).
    BackwardResolveIndex index;
    index.center = center;
    index.radius = radius;
    index.shared_cache = &docking_resolved_arcs;
    return index;
}

namespace pnr::route_detail
{


// Read a boolean environment switch, treating an empty value or zero as disabled.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection(), RouteDesign::routeTaskBatch(),
// TaskCongestionDiagnostic::refresh() and traceMovingConnection().
bool envFlagEnabled(const char *name)
{
    const char *value = std::getenv(name);
    return value && value[0] != '\0' && std::string_view(value) != "0";
}

constexpr std::array failure_image_names{
    "routing_failure1.png", "routing_failure2.png", "routing_failure3.png"};

void clearFailureArtifacts()
{
    const std::filesystem::path directory = failureArtifactDirectory();
    std::error_code error;
    for (const char *name : failure_image_names)
        std::filesystem::remove(directory / name, error);
    for (const char *name : {"routing_failure.png", "routing_failure.txt",
                             "routing_failure_backward.txt", "routing_failure_packing.txt"})
        std::filesystem::remove(directory / name, error);
}
// Remove old failure images and reports from the run's artifact directory.
// Called by RouteDesign::routeDesign().
// Each artifact is a separate filesystem entry.

// Clamp a route depth to the available statistics buckets.
// Called by traceFixedConnection().
size_t statDepthBucket(int depth)
{
    if (depth < 0)
    {
        return 0;
    }

    size_t bucket = static_cast<size_t>(depth);
    return std::min(bucket, RouteDesign::RouteStats::max_depth - 1);
}

// Format the depth buckets as a bracketed list in index order.
// Called by RouteDesign::routeDesign().
// Each bucket's numeric count must be formatted in index order.
std::string
statArray(const std::array<size_t, RouteDesign::RouteStats::max_depth> &values)
{
    std::ostringstream out;
    out << '[';
    for (size_t i = 0; i < values.size(); ++i)
    {
        if (i != 0)
        {
            out << ',';
        }

        out << values[i];
    }

    out << ']';
    return out.str();
}

// Format a node mask for routing diagnostics.
// Called by RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(),
// RouteDesign::routePlacedConnection(), dumpFullRoutingState(), dumpRouteTileCandidates(),
// dumpTaskLastHopOptions(), logTargetTileEntryTable() and routeTileCandidates().
std::string maskString(NodeMask value)
{
    return value.str();
}

// Return the display name for a routing stage.
// Called by RouteDesign::routeDesign().
const char *routeStageName(size_t stage)
{
    static constexpr const char *names[] = {
        "Clock routing",  "Const routing",   "Basic routing",
        "Moving Trunks", "Fanouts routing", "Moving destinations"};
    PNR_ASSERT(stage < ROUTE_STAGE_COUNT, "invalid routing stage {}", stage);
    return names[stage];
}

// A verbose report has its own clock so one long, blocking search is sampled
// even when no scheduler callback or stage transition runs.
class RouteSearchStageReport
{
  public:
    // Install the current search-stage report and start its periodic reporter when requested.
    // Called by RouteDesign::routeDesign().
    explicit RouteSearchStageReport(bool verbose) : previous(current)
    {
        if (verbose)
            reporter = std::jthread(
                [this](std::stop_token stop) { monitor(stop); });
        current = this;
    }

    // Finish the stage report and restore the previous reporter.
    // Called on scope exit in RouteDesign::routeDesign().
    ~RouteSearchStageReport()
    {
        finish();
        current = previous;
    }

    // Close the previous reporting interval and take the baseline for the new stage.
    // Called by RouteDesign::routeDesign() and RouteSearchStageReport::finish().
    void enter(std::string_view name)
    {
        std::lock_guard lock(mutex);
        if (name == stage)
            return;

        const auto now = Clock::now();
        const auto totals = routeSearchCounts();
        if (!stage.empty())
            print("stage-end", totals, now);
        stage = name;
        stage_start = last_report = totals;
        last_report_time = now;
    }

    // Sample all search counters when a progress window stalls or the watchdog expires.
    // Called by RouteDesign::routeStageSearchCancelled().
    void reportWatchdog(std::string_view event = "watchdog")
    {
        std::lock_guard lock(mutex);
        if (!stage.empty())
            print(event, routeSearchCounts(), Clock::now());
    }

    // Stop the reporting thread and close the last stage interval.
    // Called by RouteDesign::failRouting(), RouteDesign::routeDesign() and RouteSearchStageReport::~RouteSearchStageReport().
    void finish()
    {
        if (reporter.joinable())
        {
            reporter.request_stop();
            reporter.join();
        }

        enter({});
    }

    inline static thread_local RouteSearchStageReport *current = nullptr;

  private:
    using Clock = std::chrono::steady_clock;

    // Report search activity periodically until the stage reporter is stopped.
    // Called by RouteSearchStageReport::RouteSearchStageReport().
    // Each reporting interval waits for new activity or a stop request.
    void monitor(std::stop_token stop)
    {
        std::unique_lock lock(mutex);
        const auto period = std::chrono::seconds(5);
        auto deadline = Clock::now() + period;
        while (!stop.stop_requested())
        {
            interval.wait_until(lock, stop, deadline, [] { return false; });
            if (!stop.stop_requested() && !stage.empty())
                print("periodic", routeSearchCounts(), Clock::now());
            deadline = std::max(deadline + period, Clock::now());
        }

    }

    void print(std::string_view event, const RouteSearchCounts &totals,
               Clock::time_point now)
    {
        std::string line = std::format(
            "ROUT_SEARCH_STATS stage=\"{}\" event={} interval_s={:.3f}",
            stage, event,
            std::chrono::duration<double>(now - last_report_time).count());
        for (size_t i = 0; i < totals.size(); ++i)
            line += std::format(" {}(interval={},stage={},global={})", route_search_engine_names[i],
                                totals[i] - last_report[i],
                                totals[i] - stage_start[i], totals[i]);
        std::println(stdout, "\n{}", line);
        std::fflush(stdout);
        last_report = totals;
        last_report_time = now;
    }
    // Print per-engine search counts for the specified stage interval.
    // Called by RouteSearchStageReport::enter(), RouteSearchStageReport::monitor() and RouteSearchStageReport::reportWatchdog().
    // Each engine has its own name and counter deltas to report.

    RouteSearchStageReport *previous;
    std::string_view stage;
    RouteSearchCounts stage_start{}, last_report{};
    Clock::time_point last_report_time{};
    std::mutex mutex;
    std::condition_variable_any interval;
    std::jthread reporter;
};

using rtl::routeSourceEndpoint;


struct RouteSearchReport
{
    bool start_expanded = false;
    bool start_accepted = false;
    bool exhausted = false;
    NodeMask root_tried{};
    std::vector<NodeMask> tried_levels;

    // Identify an expanded start node whose search was rejected or exhausted.
    // Called by extendPartialRoute().
    bool firstNodeBlocked() const
    {
        return start_expanded && (!start_accepted || exhausted);
    }

};

// Convert the interval between two clock readings to seconds.
// Called by RouteDesign::routeDesign().
double elapsedSeconds(std::chrono::steady_clock::time_point start,
                      std::chrono::steady_clock::time_point end)
{
    return std::chrono::duration<double>(end - start).count();
}

// Read whether periodic routing heartbeat messages are enabled.
// Called by RouteDesign::routeDesign().
bool routeHeartbeatEnabled()
{
    const char *value = std::getenv("SCALEPNR_ROUTE_HEARTBEAT");
    return !value || !*value || std::string(value) != "0";
}

// Read the heartbeat interval in seconds, using the default for an invalid setting.
// Called by RouteDesign::routeDesign().
int routeHeartbeatSeconds()
{
    const char *value = std::getenv("SCALEPNR_ROUTE_HEARTBEAT_SEC");
    if (!value || !*value)
    {
        return 60;
    }

    char *end = nullptr;
    long seconds = std::strtol(value, &end, 10);
    if (end == value || seconds <= 0 || seconds > 3600)
    {
        return 60;
    }

    return static_cast<int>(seconds);
}

// Check whether the named routing diagnostic variable is set and nonempty.
// Called by RouteDesign::performMovingRelocation(), RouteDesign::routeTaskDebugMatches() and routeTileCandidates().
bool routeDebugEnabled(const char *env_name)
{
    const char *value = std::getenv(env_name);
    return value && *value;
}

// Read the maximum number of route debug lines to emit.
// No in-tree callers.
int routeDebugLineLimit()
{
    const char *value = std::getenv("SCALEPNR_DEBUG_ROUTE_LINES");
    if (!value || !*value)
    {
        return 2000;
    }

    char *end = nullptr;
    long limit = std::strtol(value, &end, 10);
    if (end == value || limit <= 0 || limit > 100000)
    {
        return 2000;
    }

    return static_cast<int>(limit);
}


// Map a placed port to its candidate endpoint nodes in a routing Tile.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::preemptTakeoff(), RouteDesign::routeInputSourceTry(),
// RouteDesign::routeOutTry(), RouteDesign::routePlacedConnection(), anyFreeRoutableOutputCandidate(),
// anyRoutableOutputCandidate(), auditMovingInputFailure(), dumpRouteTileCandidates(),
// fixedInputHasUsablePredecessor(), movingConnectedPrefixSize(), routeTileCandidates(), routeTileInputNodes()
// and traceMovingConnection().
NodeMask routeTileEndpointNodes(const Tile &route_tile, rtl::Inst &inst,
                                const std::string &port, bool output)
{
    if (!inst.tile.peer || !inst.cell_ref.peer || !route_tile.cb_type)
    {
        return {};
    }

    Coord endpoint_cb_coord =
        inst.tile->cb_coord.x >= 0 && inst.tile->cb_coord.y >= 0
            ? inst.tile->cb_coord
            : inst.tile->coord;
    bool canonical_cb = endpoint_cb_coord.x == route_tile.coord.x &&
                        endpoint_cb_coord.y == route_tile.coord.y;
    if (!canonical_cb && !isIoBuffer(inst, Tech::current().buffers_ports))
    {
        return {};
    }

    fpga::TilePinNameType dir =
        output ? fpga::TILE_PIN_OUTPUT : fpga::TILE_PIN_INPUT;
    NodeMask endpoint_nodes{};
    if (canonical_cb && inst.tile->tile_type &&
        !inst.tile->tile_type->name.empty())
    {
        endpoint_nodes = inst.tile->getPinNodesForRouteType(
            inst.cell_ref->type, port, inst.pos, dir,
            inst.tile->tile_type->name, Coord{});
    }

    bool supported = output
                         ? supportsOutputLocalNodes(route_tile, endpoint_nodes)
                         : supportsLocalNodes(route_tile, endpoint_nodes);
    if (endpoint_nodes != NodeMask{} && supported)
    {
        return endpoint_nodes;
    }

    if (route_tile.tile_type && !route_tile.tile_type->name.empty())
    {
        Coord route_delta = route_tile.coord - inst.tile->coord;
        endpoint_nodes = inst.tile->getPinNodesForRouteType(
            inst.cell_ref->type, port, inst.pos, dir,
            route_tile.tile_type->name, route_delta);
    }

    if (endpoint_nodes == NodeMask{})
    {
        Coord route_delta =
            route_tile.cb_coord.x >= 0 && route_tile.cb_coord.y >= 0
                ? route_tile.cb_coord - inst.tile->coord
                : route_tile.coord - inst.tile->coord;
        endpoint_nodes = inst.tile->getPinNodesForRouteType(
            inst.cell_ref->type, port, inst.pos, dir, route_tile.cb_type->name,
            route_delta);
    }

    supported = output ? supportsOutputLocalNodes(route_tile, endpoint_nodes)
                       : supportsLocalNodes(route_tile, endpoint_nodes);
    if (endpoint_nodes != NodeMask{} && supported)
    {
        return endpoint_nodes;
    }

    // Exact route refs restrict unrelated candidates. The raw local belongs to
    // the one physical crossbar selected by the resource tile's cb_coord.
    if (!canonical_cb)
    {
        return {};
    }

    endpoint_nodes =
        output
            ? inst.tile->getOutputPinNodes(inst.cell_ref->type, port, inst.pos)
            : inst.tile->getPinNodes(inst.cell_ref->type, port, inst.pos);
    supported = output ? supportsOutputLocalNodes(route_tile, endpoint_nodes)
                       : supportsLocalNodes(route_tile, endpoint_nodes);
    if (endpoint_nodes != NodeMask{} && supported)
    {
        return endpoint_nodes;
    }

    return supported ? endpoint_nodes : NodeMask{};
}

// Resolve the input nodes for a placed sink on this routing Tile.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::routeDistributedLocalTask(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection(),
// RouteDesign::tryCompleteMovingSourcePrefix(), attachSharedDestinationLocalFanout(),
// auditMovingInputFailure(), dumpContinuationOptionsLog(), dumpTargetCandidateSummaryLog(),
// dumpTaskLastHopOptions(), extendPartialRoute(), logTargetTileEntryTable(), moveTrunkSink(),
// reuseCompletedMovedInput() and traceMovingConnection().
NodeMask routeTileInputNodes(const Tile &route_tile, rtl::Inst &inst,
                             const std::string &port)
{
    if (!inst.tile.peer || !inst.cell_ref.peer)
    {
        return {};
    }

    return routeTileEndpointNodes(route_tile, inst, port, false);
}

// Compare the net, endpoint instances and port identity of two routing tasks.
// Called by RouteDesign::enqueueRouteTask(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(),
// appendUniqueRouteTask(), deduplicateRouteTasks() and sameVisualizationRouteTask().
bool sameRouteTask(const RouteDesign::RouteTask &left,
                   const RouteDesign::RouteTask &right)
{
    return left.net == right.net && left.from == right.from &&
           left.to == right.to && left.from_port == right.from_port &&
           left.to_port == right.to_port && left.net_name == right.net_name;
}

// Moving may retarget endpoint objects while preserving the physical route.
// Called by RouteDesign::failRouting() and RouteDesign::rememberFailureVisualizationPath().
//
// Diagnostic selection therefore uses stable net/route identity as fallback.
bool sameVisualizationRouteTask(const RouteDesign::RouteTask &left,
                                const RouteDesign::RouteTask &right)
{
    return sameRouteTask(left, right) ||
           (left.net == right.net && left.net_name == right.net_name);
}

// Hash the identifying fields used to distinguish queued route tasks.
// Called by RouteDesign::routeDesign() and deduplicateRouteTasks().
size_t routeTaskHash(const RouteDesign::RouteTask &task)
{
    size_t value = std::hash<const void *>{}(task.net);
    auto combine = [&](size_t part)
    { value ^= part + 0x9e3779b97f4a7c15ULL + (value << 6) + (value >> 2); };
    combine(std::hash<const void *>{}(task.from));
    combine(std::hash<const void *>{}(task.to));
    combine(std::hash<std::string>{}(task.from_port));
    combine(std::hash<std::string>{}(task.to_port));
    combine(std::hash<std::string>{}(task.net_name));
    return value;
}

// Merge retry and Fanout progress when two queue entries describe the same task.
// Called by RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(), appendUniqueRouteTask() and deduplicateRouteTasks().
void mergeRouteTaskState(RouteDesign::RouteTask &old,
                         const RouteDesign::RouteTask &task)
{
    if (!task.fanout)
    {
        old.fanout = false;
    }

    old.attempt = std::max(old.attempt, task.attempt);
    old.fanout_branch_offset =
        std::max(old.fanout_branch_offset, task.fanout_branch_offset);
    old.fanout_branch_attempt =
        std::max(old.fanout_branch_attempt, task.fanout_branch_attempt);
    old.no_progress_passes =
        std::max(old.no_progress_passes, task.no_progress_passes);
    if (old.search.levels.empty())
    {
        old.search = task.search;
    }

    else if (old.search.target.x == task.search.target.x &&
             old.search.target.y == task.search.target.y &&
             old.search.target_pos == task.search.target_pos)
    {
        for (size_t i = 0;
             i < old.search.levels.size() && i < task.search.levels.size(); ++i)
        {
            if (!(old.search.levels[i].incoming ==
                  task.search.levels[i].incoming))
                break;
            old.search.levels[i].tried_sources |=
                task.search.levels[i].tried_sources;
        }

    }

    old.endpoints_prepared = old.endpoints_prepared && task.endpoints_prepared;
    if (task.failure_coord.x >= 0 && task.failure_coord.y >= 0 &&
        task.failure_sequence >= old.failure_sequence)
    {
        old.failure_coord = task.failure_coord;
        old.failure_sequence = task.failure_sequence;
        old.failure_node_type = task.failure_node_type;
        old.failure_node = task.failure_node;
    }

    // A route invalidated later in the same pass must survive deferred queue
    // compaction and run again on the next pass.
    old.remove_after_pass = false;
}

// Rebuild large scheduler queues in insertion order with expected O(n) identity lookup; focus rotation otherwise performs quadratic duplicate scans.
// Called by RouteDesign::retireCompletedMovingTasks() and RouteDesign::routeDesign().
// Duplicate tasks carry retry state that must be merged with their individual queue entries.
void deduplicateRouteTasks(std::vector<RouteDesign::RouteTask> &tasks)
{
    std::vector<RouteDesign::RouteTask> unique;
    unique.reserve(tasks.size());
    std::unordered_map<size_t, std::vector<size_t>> buckets;
    buckets.reserve(tasks.size());
    for (const RouteDesign::RouteTask &task : tasks)
    {
        std::vector<size_t> &candidates = buckets[routeTaskHash(task)];
        auto old =
            std::find_if(candidates.begin(), candidates.end(), [&](size_t index)
                         { return sameRouteTask(unique[index], task); });
        if (old != candidates.end())
        {
            mergeRouteTaskState(unique[*old], task);
            continue;
        }

        candidates.push_back(unique.size());
        unique.push_back(task);
    }

    tasks = std::move(unique);
}

// Format one visualized numeric node with the exact CBType name used by the renderer, retaining a numeric fallback when no annotation is available.
// Called by visualizationRouteTrace().
std::string visualizationNodeName(fpga::Device &device, Coord coord,
                                  fpga::CBNodeNameType type, int node)
{
    const char *kind = type == fpga::CB_NODE_LOCAL   ? "LOCAL"
                       : type == fpga::CB_NODE_JOINT ? "JOINT"
                       : type == fpga::CB_NODE_SRC   ? "SRC"
                                                     : "DST";
    std::string name;
    if (Tile *tile = device.getTile(coord.x, coord.y))
    {
        name = nodeDebugName(*tile, type, node);
    }

    if (name.empty())
    {
        name = std::format("{}[{}]", kind, node);
    }

    return std::format("{}({},{})/{}", kind, coord.x, coord.y, name);
}

// Reproduce drawPhysicalRoute's node order as text so a highlighted failure line can be located precisely in the generated 5x5 visualization.
// Called by RouteDesign::failRouting().
std::string visualizationRouteTrace(fpga::Device &device,
                                    const std::vector<Wire> &route)
{
    std::vector<std::string> nodes;
    auto append = [&](Coord coord, fpga::CBNodeNameType type, int node)
    {
        if (node < 0)
        {
            return;
        }

        std::string value = visualizationNodeName(device, coord, type, node);
        if (nodes.empty() || nodes.back() != value)
        {
            nodes.push_back(std::move(value));
        }

    };

    for (const Wire &fragment : route)
    {
        if (fragment.type == Wire::WIRE_TILE_PIN)
        {
            append(fragment.from, fpga::CB_NODE_LOCAL, fragment.local);
            continue;
        }

        if (fragment.type == Wire::WIRE_ROUTE_EDGE)
        {
            append(fragment.from,
                   static_cast<fpga::CBNodeNameType>(fragment.from_node_type),
                   fragment.from_node);
            append(fragment.to,
                   static_cast<fpga::CBNodeNameType>(fragment.to_node_type),
                   fragment.to_node);
            continue;
        }

        if (fragment.type != Wire::WIRE_CROSSBAR)
        {
            continue;
        }

        append(fragment.from,
               fragment.pos == 0 ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST,
               fragment.local);
        append(fragment.from, fpga::CB_NODE_JOINT, fragment.joint2);
        append(fragment.from, fpga::CB_NODE_JOINT, fragment.joint);
        append(fragment.from, fpga::CB_NODE_SRC, fragment.jump);
        if (fragment.jump >= 0)
        {
            append(fragment.to, fpga::CB_NODE_DST, fragment.dst);
        }

    }

    std::ostringstream trace;
    for (size_t index = 0; index < nodes.size(); ++index)
    {
        if (index != 0)
        {
            trace << " -> ";
        }

        trace << nodes[index];
    }

    return trace.str();
}

// Select a named physical connection for the requested Crossbar arc.
// Called by concreteSrcWireName().
const fpga::CBConnName *
selectConcreteConn(const fpga::CBType *type, fpga::CBNodeNameType from_type,
                   int from_value, fpga::CBNodeNameType to_type, int to_value,
                   const std::string &preferred_from = {},
                   const std::string &preferred_to = {})
{
    if (!type)
    {
        return nullptr;
    }

    const std::vector<fpga::CBConnName> *conns =
        pnr::Docking::connNames(*(type), from_type, from_value, to_type, to_value);
    if (!conns || conns->empty())
    {
        return nullptr;
    }

    auto matches =
        [&](const fpga::CBConnName &conn, bool match_from, bool match_to)
    {
        return (!match_from || conn.from == preferred_from) &&
               (!match_to || conn.to == preferred_to);
    };

    if (!preferred_from.empty() && !preferred_to.empty())
    {
        for (const fpga::CBConnName &conn : *conns)
        {
            if (matches(conn, true, true))
            {
                return &conn;
            }

        }

        return nullptr;
    }

    if (!preferred_from.empty())
    {
        for (const fpga::CBConnName &conn : *conns)
        {
            if (matches(conn, true, false))
            {
                return &conn;
            }

        }

        return nullptr;
    }

    if (!preferred_to.empty())
    {
        for (const fpga::CBConnName &conn : *conns)
        {
            if (matches(conn, false, true))
            {
                return &conn;
            }

        }

        return nullptr;
    }

    return &conns->front();
}


// Reserve the free DST, SRC and bridge JOINTs used by a concrete jump.
// Called by hasRoutableExitFromDst() and logDockingBackwardState().
bool leaseConcreteJump(CBState &cb, int dst, int src, int joint = -1,
                       int joint2 = -1)
{
    if (cb.dst_busy.nodes.testBit(dst) || cb.src_busy.nodes.testBit(src) ||
        (joint >= 0 && cb.joint_busy.nodes.testBit(joint)) ||
        (joint2 >= 0 && cb.joint_busy.nodes.testBit(joint2)))
    {
        return false;
    }

    cb.dst_busy.nodes.setBit(dst);
    cb.src_busy.nodes.setBit(src);
    if (joint >= 0)
    {
        cb.joint_busy.nodes.setBit(joint);
    }

    if (joint2 >= 0)
    {
        cb.joint_busy.nodes.setBit(joint2);
    }

    return true;
}

// Lease a branch from an existing DST through the requested SRC and JOINTs.
// No in-tree callers.
bool leaseConcreteFork(CBState &cb, int dst, int src, int joint = -1,
                       int joint2 = -1)
{
    return pnr::leaseExistingDestinationFork(cb, dst, src, joint, joint2);
}

enum class ConcreteBusyReason
{
    none,
    dst,
    dst_missing,
    src,
    local,
    joint,
    src_deadend,
};

// Identify the blocking resource for a concrete DST-to-SRC jump.
// No in-tree callers.
ConcreteBusyReason concreteJumpBusyReason(const CBState &cb, int dst, int src,
                                          int joint = -1)
{
    if (cb.src_deadend.nodes.testBit(src))
    {
        return ConcreteBusyReason::src_deadend;
    }

    if (cb.dst_busy.nodes.testBit(dst))
    {
        return ConcreteBusyReason::dst;
    }

    if (cb.src_busy.nodes.testBit(src))
    {
        return ConcreteBusyReason::src;
    }

    if (joint >= 0 && cb.joint_busy.nodes.testBit(joint))
    {
        return ConcreteBusyReason::joint;
    }

    return ConcreteBusyReason::none;
}

// Identify the blocking resource for an output exit.
// Called by brutalLocalExitFailure().
ConcreteBusyReason concreteOutBusyReason(const CBState &cb, int src,
                                         int joint = -1)
{
    if (cb.src_deadend.nodes.testBit(src))
    {
        return ConcreteBusyReason::src_deadend;
    }

    if (cb.src_busy.nodes.testBit(src))
    {
        return ConcreteBusyReason::src;
    }

    if (joint >= 0 && cb.joint_busy.nodes.testBit(joint))
    {
        return ConcreteBusyReason::joint;
    }

    return ConcreteBusyReason::none;
}

// Identify the missing or occupied resource that prevents a fork from an existing DST.
// No in-tree callers.
ConcreteBusyReason concreteForkBusyReason(const CBState &cb, int dst, int src,
                                          int joint = -1, int joint2 = -1)
{
    if (!cb.dst_busy.nodes.testBit(dst))
    {
        return ConcreteBusyReason::dst_missing;
    }

    if (cb.src_deadend.nodes.testBit(src))
    {
        return ConcreteBusyReason::src_deadend;
    }

    if (cb.src_busy.nodes.testBit(src))
    {
        return ConcreteBusyReason::src;
    }

    if ((joint >= 0 && cb.joint_busy.nodes.testBit(joint)) ||
        (joint2 >= 0 && cb.joint_busy.nodes.testBit(joint2)))
    {
        return ConcreteBusyReason::joint;
    }

    return ConcreteBusyReason::none;
}

// Identify the occupied resource that prevents entrance to the input LOCAL.
// No in-tree callers.
ConcreteBusyReason concreteInBusyReason(const CBState &cb, int dst, int local)
{
    if (cb.dst_busy.nodes.testBit(dst))
    {
        return ConcreteBusyReason::dst;
    }

    if (cb.local_busy.nodes.testBit(local))
    {
        return ConcreteBusyReason::local;
    }

    return ConcreteBusyReason::none;
}

// Resolve the physical SRC wire name for a direct or bridged exit.
// Called by brutalLocalExitFailure().
std::string concreteSrcWireName(const Tile &tile,
                                fpga::CBNodeNameType from_type, int from_value,
                                int src_node, int joint,
                                const std::string &incoming_wire);

// Return the diagnostic label for a concrete lease rejection.
// Called by brutalLocalExitFailure().
const char *busyReasonName(ConcreteBusyReason reason)
{
    switch (reason)
    {
    case ConcreteBusyReason::none:
        return "none";
    case ConcreteBusyReason::dst:
        return "dst_busy";
    case ConcreteBusyReason::dst_missing:
        return "dst_missing";
    case ConcreteBusyReason::src:
        return "src_busy";
    case ConcreteBusyReason::local:
        return "local_busy";
    case ConcreteBusyReason::joint:
        return "joint_busy";
    case ConcreteBusyReason::src_deadend:
        return "src_deadend";
    }

    return "unknown";
}

// Return a printable hierarchical name for a diagnostic net.
// Called by brutalLocalExitFailure().
std::string netDebugName(rtl::Net *net)
{
    return net ? net->makeName(FULL_NAME_LIMIT) : std::string{};
}

// Report the failed local exit when detailed routing diagnostics are enabled.
// No in-tree callers.
void brutalLocalExitFailure(Tile &tile, const std::vector<uint16_t> *src_nodes,
                            int local, const Coord &target_coord,
                            rtl::Net *current_net,
                            RouteDesign::RouteStats *stats)
{
    if (!std::getenv("SCALEPNR_ROUTE_BRUTAL_DEBUG"))
    {
        return;
    }

    PNR_LOG1("ROUT",
             "BRUTAL local-exit failure: net='{}', tile='{}', coord=({},{}), "
             "local={} '{}', target=({},{}), src_count={}",
             netDebugName(current_net), tile.makeName(), tile.coord.x,
             tile.coord.y, local,
             nodeDebugName(tile, fpga::CB_NODE_LOCAL, local), target_coord.x,
             target_coord.y, src_nodes ? src_nodes->size() : 0);
    PNR_LOG1("ROUT",
             "BRUTAL tile masks: src={}, dst={}, local={}, src_deadend={}",
             tile.cb.src_busy.nodes.str(), tile.cb.dst_busy.nodes.str(),
             tile.cb.local_busy.nodes.str(), tile.cb.src_deadend.nodes.str());
    if (stats)
    {
        PNR_LOG1("ROUT",
                 "BRUTAL stats: edge_trials={}, edge_ok={}, "
                 "reject(name={},busy={},busy_dst={},busy_src={},busy_local={},"
                 "target={},deadend={},src_deadend={}), no_src={}, failed={}",
                 stats->edge_trials, stats->edge_accepted,
                 stats->edge_rejected_no_name, stats->edge_rejected_busy,
                 stats->edge_rejected_busy_dst, stats->edge_rejected_busy_src,
                 stats->edge_rejected_busy_local,
                 stats->edge_rejected_no_target, stats->edge_rejected_deadend,
                 stats->edge_rejected_src_deadend, stats->no_src_nodes,
                 stats->failed);
    }

    if (src_nodes)
    {
        for (uint16_t src_node : *src_nodes)
        {
            ConcreteBusyReason reason =
                concreteOutBusyReason(tile.cb, src_node);
            rtl::Net *src_owner =
                fpga::findNetByNode(tile, fpga::CB_NODE_SRC, src_node, false);
            rtl::Net *transit_owner =
                fpga::findNetByNode(tile, fpga::CB_NODE_SRC, src_node, true);
            int joint = -1;
            std::string src_wire = concreteSrcWireName(
                tile, fpga::CB_NODE_LOCAL, local, src_node, joint, {});
            fpga::TileJumpTarget target =
                fpga::Device::current().resolveJump(tile, src_node);
            PNR_LOG1(
                "ROUT",
                "BRUTAL src candidate: src={} '{}', joint={}, reason={}, "
                "owner='{}', "
                "transit_owner='{}', concrete='{}', target=({},{}):{} '{}'",
                static_cast<int>(src_node),
                nodeDebugName(tile, fpga::CB_NODE_SRC, src_node), joint,
                busyReasonName(reason), netDebugName(src_owner),
                netDebugName(transit_owner), src_wire,
                target.tile ? target.tile->coord.x : -1,
                target.tile ? target.tile->coord.y : -1, target.dst_node,
                target.dst_wire);
        }

    }

}

// Records the resource pin after the router has selected the concrete LOCAL.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::tryCompleteMovingSourcePrefix(),
// attachSharedDestinationLocalFanout(), makeEndpointWire(), prependSourceEndpoint(), traceFixedConnection(),
// traceMovingConnection() and tryDirectResourceRoute(), with calls in Mesh.cpp.
void fillTilePinEndpoint(Wire &wire, rtl::Inst &inst, const std::string &port,
                         fpga::TilePinNameType dir);
// Adds the source resource-to-crossbar hop before the first crossbar fragment.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection() and traceMovingConnection().
void prependSourceEndpoint(std::vector<Wire> &route, rtl::Inst &from,
                           const std::string &from_port);
// Find a different driver for this LOCAL in the Tile's live route bindings.
// Called by RouteDesign::driverMoving(), RouteDesign::preemptTakeoff(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeOutTry(), RouteDesign::routePlacedConnection(),
// anyFreeRoutableOutputCandidate(), traceMovingConnection() and tryDirectResourceRoute(),
// with a call in 4.5_prepared_takeoff_local_ownership.cpp.
bool sourceLocalOwnedByDifferentEndpoint(Tile &route_tile, int local,
                                         rtl::Inst &from,
                                         const std::string &from_port,
                                         rtl::Net *net);

// Resolve the physical SRC wire name for a direct or bridged exit.
// Called by brutalLocalExitFailure().
std::string concreteSrcWireName(const Tile &tile,
                                fpga::CBNodeNameType from_type, int from_value,
                                int src_node, int joint,
                                const std::string &from_wire_name = {})
{
    if (!tile.cb_type)
    {
        return {};
    }

    if (joint >= 0)
    {
        std::string joint_name;
        if (const fpga::CBConnName *first =
                selectConcreteConn(tile.cb_type, from_type, from_value,
                                   fpga::CB_NODE_JOINT, joint, from_wire_name))
        {
            if (!from_wire_name.empty() && first->from != from_wire_name)
            {
                return {};
            }

            joint_name = first->to;
        }

        else if (!from_wire_name.empty())
        {
            return {};
        }

        if (const fpga::CBConnName *second =
                selectConcreteConn(tile.cb_type, fpga::CB_NODE_JOINT, joint,
                                   fpga::CB_NODE_SRC, src_node, joint_name))
        {
            return second->to;
        }

        if (const fpga::CBConnName *second =
                selectConcreteConn(tile.cb_type, fpga::CB_NODE_SRC, src_node,
                                   fpga::CB_NODE_JOINT, joint, {}, joint_name))
        {
            return second->from;
        }

    }

    if (const fpga::CBConnName *conn =
            selectConcreteConn(tile.cb_type, from_type, from_value,
                               fpga::CB_NODE_SRC, src_node, from_wire_name))
    {
        if (!from_wire_name.empty() && conn->from != from_wire_name)
        {
            return {};
        }

        return conn->to;
    }

    if (!from_wire_name.empty())
    {
        return {};
    }

    if (const std::string *src =
            tile.cb_type->nodeName(fpga::CB_NODE_SRC, src_node))
    {
        return *src;
    }

    return {};
}

// Check whether a DST has an available route through a physical exit.
// No in-tree callers.
bool hasRoutableExitFromDst(Tile &tile, int dst_node)
{
    if (!tile.cb_type || dst_node < 0)
    {
        return false;
    }

    tile.cb_type->ensureDerivedMasks();
    const std::vector<uint16_t> *src_nodes =
        pnr::Docking::srcNodes(*(tile.cb_type), fpga::CB_NODE_DST, dst_node);
    if (!src_nodes)
    {
        return false;
    }

    for (uint16_t src_node : *src_nodes)
    {
        if (tile.cb.src_deadend.nodes.testBit(src_node))
        {
            continue;
        }

        int joint = -1;
        if (!tile.cb_type->dst_src.get(dst_node).nodes.testBit(src_node))
        {
            NodeMask dst_to_joints =
                tile.cb_type->dst_joint.get(dst_node).nodes;
            NodeMask joints_to_src =
                tile.cb_type->src_joint.get(src_node).nodes;
            NodeMask intersect = dst_to_joints & joints_to_src;
            joint = intersect.firstSetBit();
            if (joint < 0)
            {
                dst_to_joints.for_each_set_bit(
                    [&](int index)
                    {
                        joint = (joints_to_src &
                                 tile.cb_type->joint_joint.get(index).nodes)
                                    .firstSetBit();
                        return joint >= 0;
                    });
            }

        }

        if (joint < 0 &&
            !tile.cb_type->dst_src.get(dst_node).nodes.testBit(src_node))
        {
            continue;
        }

        CBState test_cb = tile.cb;
        if (!leaseConcreteJump(test_cb, dst_node, src_node, joint))
        {
            continue;
        }

        fpga::TileJumpTarget target =
            fpga::Device::current().resolveJump(tile, src_node);
        if (target.tile && target.tile->cb_type && target.dst_node >= 0)
        {
            return true;
        }

    }

    return false;
}

// Collect distinct routing Tiles that can serve the placed endpoint.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::movingSourceNeedsRelocation(),
// RouteDesign::routeDistributedLocalTask(), RouteDesign::routeFanoutConnection(), RouteDesign::routeOutTry(),
// RouteDesign::routePlacedConnection(), RouteDesign::tryCompleteMovingSourcePrefix(),
// auditMovingInputFailure(), dumpRouteTileCandidates(), dumpTargetCandidateSummaryLog(), extendPartialRoute(),
// logTargetTileEntryTable(), moveTrunkSink(), reuseCompletedMovedInput() and traceMovingConnection().
std::vector<Tile *> routeTileCandidates(rtl::Inst &inst,
                                        const std::string &port, bool output,
                                        const Coord *preferred_target)
{
    std::vector<Tile *> candidates;
    constexpr size_t max_route_candidates = 64;
    auto add_candidate = [&](Tile *tile)
    {
        if (!tile)
        {
            return;
        }

        for (Tile *candidate : candidates)
        {
            if (candidate == tile)
            {
                return;
            }

        }

        candidates.push_back(tile);
    };

    if (!inst.tile.peer)
    {
        return candidates;
    }

    bool debug_candidates = false;
    if (routeDebugEnabled("SCALEPNR_DEBUG_ROUTE_CANDIDATES"))
    {
        debug_candidates =
            routeDebugMatches("SCALEPNR_DEBUG_ROUTE_CANDIDATES",
                              inst.makeName(FULL_NAME_LIMIT)) ||
            routeDebugMatches("SCALEPNR_DEBUG_ROUTE_CANDIDATES",
                              inst.cell_ref.peer ? inst.cell_ref->type
                                                 : std::string{}) ||
            routeDebugMatches("SCALEPNR_DEBUG_ROUTE_CANDIDATES", port);
    }

    constexpr int endpoint_search_radius = 6;
    fpga::Device &device = fpga::Device::current();
    auto try_offset = [&](int dx, int dy)
    {
        if (candidates.size() >= max_route_candidates)
        {
            return;
        }

        int distance = std::abs(dx) + std::abs(dy);
        if (distance > endpoint_search_radius)
        {
            return;
        }

        Coord coord = inst.tile->coord + Coord{dx, dy};
        Tile *tile_ptr = device.getTile(coord.x, coord.y);
        if (!tile_ptr)
        {
            return;
        }

        Tile *route_tile = device.routeTile(*tile_ptr);
        if (!route_tile)
        {
            return;
        }

        Tile &tile = *route_tile;
        // Endpoint route-type annotations decide which nearby route tile owns
        // the local node.
        NodeMask candidate_nodes =
            routeTileEndpointNodes(tile, inst, port, output);
        if (candidate_nodes == NodeMask{})
        {
            if (debug_candidates)
            {
                fpga::TilePinNameType dir =
                    output ? fpga::TILE_PIN_OUTPUT : fpga::TILE_PIN_INPUT;
                NodeMask tile_type_nodes =
                    tile.tile_type ? inst.tile->getPinNodesForRouteType(
                                         inst.cell_ref->type, port, inst.pos,
                                         dir, tile.tile_type->name,
                                         tile.coord - inst.tile->coord)
                                   : NodeMask{};
                Coord cb_delta = tile.cb_coord.x >= 0 && tile.cb_coord.y >= 0
                                     ? tile.cb_coord - inst.tile->coord
                                     : tile.coord - inst.tile->coord;
                NodeMask cb_type_nodes =
                    tile.cb_type ? inst.tile->getPinNodesForRouteType(
                                       inst.cell_ref->type, port, inst.pos, dir,
                                       tile.cb_type->name, cb_delta)
                                 : NodeMask{};
                PNR_LOG2(
                    "ROUT",
                    "routeTileCandidates reject empty: inst='{}' type='{}' "
                    "port='{}' output={} cand=({}, {}) name='{}' "
                    "tile_type='{}' "
                    "cb_type='{}' distance={} tile_type_nodes={} "
                    "cb_type_nodes={}",
                    inst.makeName(FULL_NAME_LIMIT),
                    inst.cell_ref.peer ? inst.cell_ref->type : std::string{},
                    port, output, tile.coord.x, tile.coord.y,
                    tileNameForDump(&tile),
                    tile.tile_type ? tile.tile_type->name : std::string{},
                    tile.cb_type ? tile.cb_type->name : std::string{}, distance,
                    maskString(tile_type_nodes), maskString(cb_type_nodes));
            }

            return;
        }

        if (!(output ? supportsOutputLocalNodes(tile, candidate_nodes)
                     : supportsLocalNodes(tile, candidate_nodes)))
        {
            if (debug_candidates)
            {
                PNR_LOG1("ROUT",
                         "routeTileCandidates reject unsupported: inst='{}' "
                         "type='{}' "
                         "port='{}' output={} cand=({}, {}) name='{}' "
                         "tile_type='{}' "
                         "cb_type='{}' nodes={}",
                         inst.makeName(FULL_NAME_LIMIT),
                         inst.cell_ref.peer ? inst.cell_ref->type
                                            : std::string{},
                         port, output, tile.coord.x, tile.coord.y,
                         tileNameForDump(&tile),
                         tile.tile_type ? tile.tile_type->name : std::string{},
                         tile.cb_type ? tile.cb_type->name : std::string{},
                         maskString(candidate_nodes));
            }

            return;
        }

        // Inputs must have an incoming jump or a dedicated LOCAL relay entry.
        // The complete route is proved later against current occupancy.
        if (!output &&
            !routeTileHasIncomingForLocalNodes(tile, candidate_nodes))
        {
            if (debug_candidates)
            {
                PNR_LOG1("ROUT",
                         "routeTileCandidates reject no-incoming: inst='{}' "
                         "type='{}' "
                         "port='{}' output={} cand=({}, {}) name='{}' "
                         "tile_type='{}' "
                         "cb_type='{}' nodes={} incoming_dsts={}",
                         inst.makeName(FULL_NAME_LIMIT),
                         inst.cell_ref.peer ? inst.cell_ref->type
                                            : std::string{},
                         port, output, tile.coord.x, tile.coord.y,
                         tileNameForDump(&tile),
                         tile.tile_type ? tile.tile_type->name : std::string{},
                         tile.cb_type ? tile.cb_type->name : std::string{},
                         maskString(candidate_nodes),
                         maskString(incomingDstMaskForRouteTile(tile)));
            }

            return;
        }

        if (debug_candidates)
        {
            PNR_LOG1(
                "ROUT",
                "routeTileCandidates accept: inst='{}' type='{}' port='{}' "
                "output={} cand=({}, {}) name='{}' tile_type='{}' cb_type='{}' "
                "nodes={} score={}",
                inst.makeName(FULL_NAME_LIMIT),
                inst.cell_ref.peer ? inst.cell_ref->type : std::string{}, port,
                output, tile.coord.x, tile.coord.y, tileNameForDump(&tile),
                tile.tile_type ? tile.tile_type->name : std::string{},
                tile.cb_type ? tile.cb_type->name : std::string{},
                maskString(candidate_nodes), distance * 4);
        }

        add_candidate(&tile);
    };

    constexpr int direction_order_offsets[8] = {0, -1, 1, -2, 2, -3, 3, 4};
    int base_direction = -1;
    if (preferred_target)
    {
        Coord delta = *preferred_target - inst.tile->coord;
        base_direction = directionIndexForDelta(delta.x, delta.y);
    }

    // A resource tile may own its crossbar endpoint directly. Directional
    // ordering applies only to the remaining nearby candidates.
    try_offset(0, 0);
    if (base_direction >= 0)
    {
        for (int order_offset : direction_order_offsets)
        {
            int direction = (base_direction + order_offset + 8) & 7;
            for (int distance = 1; distance <= endpoint_search_radius;
                 ++distance)
            {
                for (int dy = -distance; dy <= distance; ++dy)
                {
                    for (int dx = -distance; dx <= distance; ++dx)
                    {
                        if (std::abs(dx) + std::abs(dy) != distance)
                        {
                            continue;
                        }

                        if (!offsetMatchesDirection(dx, dy, direction))
                        {
                            continue;
                        }

                        try_offset(dx, dy);
                    }

                }

            }

        }

    }

    else
    {
        for (int distance = 1; distance <= endpoint_search_radius; ++distance)
        {
            for (int dy = -distance; dy <= distance; ++dy)
            {
                for (int dx = -distance; dx <= distance; ++dx)
                {
                    if (std::abs(dx) + std::abs(dy) != distance)
                    {
                        continue;
                    }

                    try_offset(dx, dy);
                }

            }

        }

    }

    if (candidates.empty() && inst.tile->full_name.empty() &&
        isConcreteRouteTile(*inst.tile))
    {
        add_candidate(&*inst.tile);
    }

    return candidates;
}

// Format the name of the net that owns a routing resource.
// Called by logTargetTileEntryTable().
std::string netOwnerName(rtl::Net *net)
{
    return net ? net->makeName(FULL_NAME_LIMIT) : std::string{};
}

// Describe the physical endpoints of a net binding in congestion output.
// Called by netNodeBindingSummary().
std::string netRouteBindingSummary(rtl::Net *net)
{
    // Include the physical route endpoints in congestion diagnostics.
    if (!net || net->routes.empty())
    {
        return {};
    }

    const rtl::NetRouteBinding &binding = net->routes.front();
    auto endpoint = [](rtl::Inst *inst, const std::string &port)
    {
        return std::format(
            "{}:{} type={} pos={} tile=({},{}) cb=({},{})",
            instNameForDump(inst), port,
            inst && inst->cell_ref.peer ? inst->cell_ref->type : std::string{},
            inst ? inst->pos : -1,
            inst && inst->tile.peer ? inst->tile->coord.x : -1,
            inst && inst->tile.peer ? inst->tile->coord.y : -1,
            inst && inst->tile.peer ? inst->tile->cb_coord.x : -1,
            inst && inst->tile.peer ? inst->tile->cb_coord.y : -1);
    };

    return endpoint(binding.from, binding.from_port) + " -> " +
           endpoint(binding.to, binding.to_port);
}

// Identify the binding whose fragments claim the specified Crossbar node.
// Called by logTargetTileEntryTable().
std::string netNodeBindingSummary(rtl::Net *net, const Tile &tile,
                                  fpga::CBNodeNameType type, int node)
{
    // Find the exact branch binding that owns one leased crossbar node.
    if (!net || node < 0)
    {
        return {};
    }

    for (rtl::NetRouteBinding &binding : net->routes)
    {
        std::vector<Wire> *route = fpga::routeBindingStorage(binding);
        if (!route)
        {
            continue;
        }

        bool owns = std::any_of(route->begin(), route->end(),
                                [&](const Wire &wire)
                                {
                                    if (wire.type != Wire::WIRE_CROSSBAR ||
                                        !sameCoord(wire.from, tile.coord))
                                    {
                                        return false;
                                    }

                                    if (type == fpga::CB_NODE_JOINT)
                                    {
                                        return wire.joint == node ||
                                               wire.joint2 == node;
                                    }

                                    if (type == fpga::CB_NODE_SRC)
                                    {
                                        return wire.jump == node;
                                    }

                                    return type == fpga::CB_NODE_DST &&
                                           wire.local == node &&
                                           wire.pos != ROUTE_POS_SOURCE;
                                });
        if (!owns)
        {
            continue;
        }

        rtl::Net single_binding_net;
        single_binding_net.routes.push_back(binding);
        return netRouteBindingSummary(&single_binding_net);
    }

    return netRouteBindingSummary(net);
}

// Report the mapped terminal paths and owners at each candidate Tile.
// Called by RouteDesign::routeDesign() and dumpBasicUnfinishedDiagnosticsLog().
void logTargetTileEntryTable(const RouteDesign::RouteTask &task,
                             const char *context)
{
    if (!task.to || !task.to->tile.peer || !task.to->cell_ref.peer)
    {
        PNR_LOG1("ROUT",
                 "routeDesign {} target table skipped: missing destination "
                 "placement for net='{}'",
                 context, task.net_name);
        return;
    }

    std::vector<Tile *> to_tiles =
        routeTileCandidates(*task.to, task.to_port, false);
    for (Tile *tile : to_tiles)
    {
        if (!tile || !tile->cb_type)
        {
            continue;
        }

        NodeMask pin_nodes = routeTileInputNodes(*tile, *task.to, task.to_port);
        if (pin_nodes == NodeMask{})
        {
            continue;
        }

        PNR_LOG1("ROUT",
                 "routeDesign {} target tile: net='{}', target='{}'/'{}', "
                 "tile=({},{}), tile_name='{}', tile_type='{}', cb_type='{}'",
                 context, task.net_name, task.to->makeName(FULL_NAME_LIMIT),
                 task.to_port, tile->coord.x, tile->coord.y,
                 tileNameForDump(tile),
                 tile->tile_type ? tile->tile_type->name : std::string{},
                 tile->cb_type->name);
        PNR_LOG1(
            "ROUT",
            "routeDesign {} target tile state masks: leased_src={}, "
            "leased_dst={}, leased_joint={}, leased_local={}, pin_leased={}, "
            "src_deadend={}, routed_nets={}",
            context, maskString(tile->cb.src_busy.nodes),
            maskString(tile->cb.dst_busy.nodes), maskString(tile->cb.joint_busy.nodes),
            maskString(tile->cb.local_busy.nodes),
            maskString(tile->pin_state.leased_nodes),
            maskString(tile->cb.src_deadend.nodes), tile->routedNets.size());
        size_t routed_index = 0;
        for (const Ref<rtl::Net> &routed_ref : tile->routedNets)
        {
            if (routed_ref.peer)
            {
                PNR_LOG1("ROUT", "routeDesign {} target routed_net[{}]='{}'",
                         context, routed_index,
                         routed_ref.peer->makeName(FULL_NAME_LIMIT));
            }

            ++routed_index;
        }

        pin_nodes.for_each_set_bit(
            [&](int pin)
            {
                PNR_LOG1("ROUT",
                         "routeDesign {} entry table for local={} '{}' on "
                         "tile=({},{})",
                         context, pin,
                         nodeDebugName(*tile, fpga::CB_NODE_LOCAL, pin),
                         tile->coord.x, tile->coord.y);
                tile->cb_type->ensureDerivedMasks();
                NodeMask dst_candidates =
                    tile->cb_type->dsts_reaching_local.get(pin).nodes;
                PNR_LOG1("ROUT",
                         "routeDesign {} entry resource masks: local={}, "
                         "dsts_reaching_local={}, local_input_nodes={}, "
                         "valid_dst_nodes={}",
                         context, pin, maskString(dst_candidates),
                         maskString(tile->cb_type->local_input_nodes),
                         maskString(tile->cb_type->valid_dst_nodes));
                PNR_LOG1(
                    "ROUT",
                    "routeDesign {} entry table columns: "
                    "dst,dst_name,joint,joint_name,lease_ok,dst_leased,joint_"
                    "leased,"
                    "local_leased,dst_owner,dst_transit,joint_owner,joint_"
                    "binding,"
                    "joint_transit,local_owner,local_transit,joint2,joint2_"
                    "name,"
                    "joint2_leased,joint2_owner,joint2_binding,physical_dst",
                    context);
                dst_candidates.for_each_set_bit(
                    [&](int dst)
                    {
                        // Keep both joints: dropping the second reports blocked
                        // paths as free.
                        for (const auto entry : localInputPaths(*tile->cb_type, pin, dst))
                        {
                            const int joint = entry.joint;
                            const int joint2 = entry.joint2;
                            const bool physical_dst =
                                tile->incoming_dst_nodes == NodeMask{} ||
                                tile->incoming_dst_nodes.testBit(dst);
                            bool lease_ok = physical_dst &&
                                            !tile->isPinNodeLeased(pin) &&
                                            canUseLocalInput(tile->cb, dst, pin, entry);
                            bool dst_leased =
                                (tile->cb.dst_busy.nodes & (NodeMask{0, 1} << dst)) !=
                                NodeMask{};
                            bool joint_leased =
                                joint >= 0 &&
                                (tile->cb.joint_busy.nodes &
                                 (NodeMask{0, 1} << joint)) != NodeMask{};
                            bool local_leased =
                                tile->isPinNodeLeased(pin) ||
                                (tile->cb.local_busy.nodes &
                                 (NodeMask{0, 1} << pin)) != NodeMask{};
                            rtl::Net *dst_owner = fpga::findNetByNode(
                                *tile, fpga::CB_NODE_DST, dst, false);
                            rtl::Net *dst_transit = fpga::findNetByNode(
                                *tile, fpga::CB_NODE_DST, dst, true);
                            rtl::Net *joint_owner =
                                joint >= 0
                                    ? fpga::findNetByNode(*tile,
                                                          fpga::CB_NODE_JOINT,
                                                          joint, false)
                                    : nullptr;
                            rtl::Net *joint_transit =
                                joint >= 0
                                    ? fpga::findNetByNode(*tile,
                                                          fpga::CB_NODE_JOINT,
                                                          joint, true)
                                    : nullptr;
                            rtl::Net *local_owner = fpga::findNetByNode(
                                *tile, fpga::CB_NODE_LOCAL, pin, false);
                            rtl::Net *local_transit = fpga::findNetByNode(
                                *tile, fpga::CB_NODE_LOCAL, pin, true);
                            rtl::Net *joint2_owner =
                                joint2 >= 0
                                    ? fpga::findNetByNode(*tile,
                                                          fpga::CB_NODE_JOINT,
                                                          joint2, false)
                                    : nullptr;
                            PNR_LOG1(
                                "ROUT",
                                "routeDesign {} entry row: "
                                "{},'{}',{},'{}',{},{},{},{},'{}','{}','{}','{}"
                                "','{}','{}','{}',"
                                "{},'{}',{},'{}','{}',{}",
                                context, dst,
                                nodeDebugName(*tile, fpga::CB_NODE_DST, dst),
                                joint,
                                joint >= 0
                                    ? nodeDebugName(
                                          *tile, fpga::CB_NODE_JOINT, joint)
                                    : std::string{"direct"},
                                lease_ok, dst_leased, joint_leased,
                                local_leased, netOwnerName(dst_owner),
                                netOwnerName(dst_transit),
                                netOwnerName(joint_owner),
                                netNodeBindingSummary(joint_owner, *tile,
                                                      fpga::CB_NODE_JOINT,
                                                      joint),
                                netOwnerName(joint_transit),
                                netOwnerName(local_owner),
                                netOwnerName(local_transit), joint2,
                                joint2 >= 0
                                    ? nodeDebugName(
                                          *tile, fpga::CB_NODE_JOINT, joint2)
                                    : std::string{},
                                joint2 >= 0 &&
                                    tile->cb.joint_busy.nodes.testBit(joint2),
                                netOwnerName(joint2_owner),
                                netNodeBindingSummary(joint2_owner, *tile,
                                                      fpga::CB_NODE_JOINT,
                                                      joint2),
                                physical_dst);
                        }

                        return false;
                    });
                return false;
            });
    }

}

// Report the exact backward ingress and incoming physical hops of a Tile.
// No in-tree callers.
//
// Retained as a diagnostic entry point.
void logDockingBackwardState(const RouteDesign::RouteTask &task,
                             Tile &forward_tile, int forward_dst,
                             Tile &target_tile, NodeMask pin_nodes, int radius)
{
    if (!forward_tile.cb_type || !target_tile.cb_type ||
        pin_nodes == NodeMask{})
    {
        return;
    }

    static std::unordered_set<std::string> reported_routes;
    std::string report_key =
        std::format("{}:{}:{}:{}:{}:{}", task.net_name, forward_tile.coord.x,
                    forward_tile.coord.y, forward_dst, target_tile.coord.x,
                    target_tile.coord.y);
    if (!reported_routes.insert(std::move(report_key)).second)
    {
        return;
    }

    struct IncomingOption
    {
        Tile *tile = nullptr;
        int dst = -1;
        int src = -1;
        int joint = -1;
        int joint2 = -1;
        bool lease_ok = false;
    };

    struct TargetEntry
    {
        int local = -1;
        int dst = -1;
        int joint = -1;
        int joint2 = -1;
        bool lease_ok = false;
        std::vector<IncomingOption> incoming;
    };

    target_tile.cb_type->ensureDerivedMasks();
    std::vector<TargetEntry> entries;
    NodeMask target_dsts;
    pin_nodes.for_each_set_bit(
        [&](int local)
        {
            NodeMask dsts =
                target_tile.cb_type->dsts_reaching_local.get(local).nodes;
            dsts.for_each_set_bit(
                [&](int dst)
                {
                    for (const auto candidate : localInputPaths(*target_tile.cb_type, local, dst))
                    {
                        const bool lease_ok =
                            canUseLocalInput(target_tile.cb, dst, local, candidate);
                        entries.push_back(TargetEntry{local,
                                                      dst,
                                                      candidate.joint,
                                                      candidate.joint2,
                                                      lease_ok,
                                                      {}});
                        target_dsts |= NodeMask{0, 1} << dst;
                    }

                    return false;
                });
            return false;
        });

    fpga::Device &device = fpga::Device::current();
    for (int y = target_tile.coord.y - radius;
         y <= target_tile.coord.y + radius; ++y)
    {
        for (int x = target_tile.coord.x - radius;
             x <= target_tile.coord.x + radius; ++x)
        {
            Tile *previous = device.getTile(x, y);
            if (!previous || !previous->cb_type)
            {
                continue;
            }

            Coord previous_route_coord =
                previous->cb_coord.x >= 0 && previous->cb_coord.y >= 0
                    ? previous->cb_coord
                    : previous->coord;
            if (!sameCoord(previous_route_coord, previous->coord))
            {
                continue;
            }

            previous->cb_type->ensureDerivedMasks();
            for (const auto &[src_key, mappings] :
                 previous->cb_type->dst_by_src.values)
            {
                if (mappings.empty())
                {
                    continue;
                }

                int src = src_key;
                std::vector<fpga::TileJumpTarget> targets =
                    device.resolveJumpTargets(*previous, src);
                for (const fpga::TileJumpTarget &target : targets)
                {
                    if (target.tile != &target_tile || target.dst_node < 0 ||
                        (target_dsts & (NodeMask{0, 1} << target.dst_node)) ==
                            NodeMask{})
                    {
                        continue;
                    }

                    NodeMask previous_dsts =
                        previous->cb_type->dsts_reaching_src.get(src).nodes;
                    previous_dsts.for_each_set_bit(
                        [&](int previous_dst)
                        {
                            int joint = -1;
                            int joint2 = -1;
                            if (!previous->cb_type->canJump(
                                    previous_dst, src, src, joint, &joint2))
                            {
                                return false;
                            }

                            CBState test_cb = previous->cb;
                            bool lease_ok = leaseConcreteJump(
                                test_cb, previous_dst, src, joint, joint2);
                            for (TargetEntry &entry : entries)
                            {
                                if (entry.dst != target.dst_node)
                                {
                                    continue;
                                }

                                auto duplicate =
                                    [&](const IncomingOption &option)
                                {
                                    return option.tile == previous &&
                                           option.dst == previous_dst &&
                                           option.src == src &&
                                           option.joint == joint &&
                                           option.joint2 == joint2;
                                };

                                if (std::find_if(entry.incoming.begin(),
                                                 entry.incoming.end(),
                                                 duplicate) ==
                                    entry.incoming.end())
                                {
                                    entry.incoming.push_back(IncomingOption{
                                        previous, previous_dst, src, joint,
                                        joint2, lease_ok});
                                }

                            }

                            return false;
                        });
                }

            }

        }

    }

    bool has_free_reachable = std::any_of(
        entries.begin(), entries.end(),
        [](const TargetEntry &entry)
        {
            return entry.lease_ok &&
                   std::any_of(entry.incoming.begin(), entry.incoming.end(),
                               [](const IncomingOption &option)
                               { return option.lease_ok; });
        });

    PNR_LOG1(
        "ROUT",
        "docking backward state: net='{}', anchor=({},{}) dst={} '{}', "
        "target=({},{}) pin_nodes={}, radius={}, entries={}, free_reachable={}",
        task.net_name, forward_tile.coord.x, forward_tile.coord.y, forward_dst,
        nodeDebugName(forward_tile, fpga::CB_NODE_DST, forward_dst),
        target_tile.coord.x, target_tile.coord.y,
        maskBitsForDump(pin_nodes, CB_MAX_NODES), radius, entries.size(),
        has_free_reachable);
    PNR_LOG1(
        "ROUT",
        "docking backward anchor state: src={}, dst={}, joint={}, local={}, "
        "src_deadend={}",
        maskBitsForDump(forward_tile.cb.src_busy.nodes, CB_MAX_NODES),
        maskBitsForDump(forward_tile.cb.dst_busy.nodes, CB_MAX_NODES),
        maskBitsForDump(forward_tile.cb.joint_busy.nodes, CB_MAX_NODES),
        maskBitsForDump(forward_tile.cb.local_busy.nodes, CB_MAX_NODES),
        maskBitsForDump(forward_tile.cb.src_deadend.nodes, CB_MAX_NODES));
    PNR_LOG1(
        "ROUT",
        "docking backward target state: src={}, dst={}, joint={}, local={}, "
        "pin_leased={}, src_deadend={}",
        maskBitsForDump(target_tile.cb.src_busy.nodes, CB_MAX_NODES),
        maskBitsForDump(target_tile.cb.dst_busy.nodes, CB_MAX_NODES),
        maskBitsForDump(target_tile.cb.joint_busy.nodes, CB_MAX_NODES),
        maskBitsForDump(target_tile.cb.local_busy.nodes, CB_MAX_NODES),
        maskBitsForDump(target_tile.pin_state.leased_nodes, CB_MAX_NODES),
        maskBitsForDump(target_tile.cb.src_deadend.nodes, CB_MAX_NODES));

    size_t free_unreachable = 0;
    size_t free_reachable = 0;
    size_t blocked_reachable = 0;
    for (size_t entry_index = 0; entry_index < entries.size(); ++entry_index)
    {
        TargetEntry &entry = entries[entry_index];
        bool incoming_available = std::any_of(
            entry.incoming.begin(), entry.incoming.end(),
            [](const IncomingOption &option) { return option.lease_ok; });
        bool dst_leased = (target_tile.cb.dst_busy.nodes &
                           (NodeMask{0, 1} << entry.dst)) != NodeMask{};
        bool joint_leased =
            entry.joint >= 0 && (target_tile.cb.joint_busy.nodes &
                                 (NodeMask{0, 1} << entry.joint)) != NodeMask{};
        bool joint2_leased = entry.joint2 >= 0 &&
                             (target_tile.cb.joint_busy.nodes &
                              (NodeMask{0, 1} << entry.joint2)) != NodeMask{};
        bool local_leased = target_tile.isPinNodeLeased(entry.local) ||
                            (target_tile.cb.local_busy.nodes &
                             (NodeMask{0, 1} << entry.local)) != NodeMask{};
        const char *classification = "BLOCKED_UNREACHABLE";
        if (entry.lease_ok && incoming_available)
        {
            classification = "FREE_REACHABLE";
            ++free_reachable;
        }

        else if (entry.lease_ok)
        {
            classification = "FREE_UNREACHABLE";
            ++free_unreachable;
        }

        else if (!entry.incoming.empty())
        {
            classification = "BLOCKED_REACHABLE";
            ++blocked_reachable;
        }

        PNR_LOG1(
            "ROUT",
            "docking backward entry[{}]: class={}, local={} '{}', dst={} '{}', "
            "joint={} '{}', joint2={} '{}', terminal_free={}, incoming={}, "
            "incoming_free={}, "
            "leased(dst={},joint={},joint2={},local={}), "
            "owners(dst='{}',dst_transit='{}',joint='{}',joint_transit='{}',"
            "joint2="
            "'{}',joint2_transit='{}',local='{}')",
            entry_index, classification, entry.local,
            nodeDebugName(target_tile, fpga::CB_NODE_LOCAL, entry.local),
            entry.dst,
            nodeDebugName(target_tile, fpga::CB_NODE_DST, entry.dst),
            entry.joint,
            entry.joint >= 0
                ? nodeDebugName(target_tile, fpga::CB_NODE_JOINT, entry.joint)
                : std::string{"direct"},
            entry.joint2,
            entry.joint2 >= 0
                ? nodeDebugName(target_tile, fpga::CB_NODE_JOINT,
                                  entry.joint2)
                : std::string{},
            entry.lease_ok, entry.incoming.size(), incoming_available,
            dst_leased, joint_leased, joint2_leased,
            local_leased,
            nodeOwnerForDump(&target_tile, fpga::CB_NODE_DST, entry.dst, false),
            nodeOwnerForDump(&target_tile, fpga::CB_NODE_DST, entry.dst, true),
            nodeOwnerForDump(&target_tile, fpga::CB_NODE_JOINT, entry.joint,
                             false),
            nodeOwnerForDump(&target_tile, fpga::CB_NODE_JOINT, entry.joint,
                             true),
            nodeOwnerForDump(&target_tile, fpga::CB_NODE_JOINT, entry.joint2,
                             false),
            nodeOwnerForDump(&target_tile, fpga::CB_NODE_JOINT, entry.joint2,
                             true),
            nodeOwnerForDump(&target_tile, fpga::CB_NODE_LOCAL, entry.local,
                             false));

        for (size_t incoming_index = 0; incoming_index < entry.incoming.size();
             ++incoming_index)
        {
            const IncomingOption &incoming = entry.incoming[incoming_index];
            Tile &previous = *incoming.tile;
            bool previous_dst_leased =
                (previous.cb.dst_busy.nodes & (NodeMask{0, 1} << incoming.dst)) !=
                NodeMask{};
            bool previous_src_leased =
                (previous.cb.src_busy.nodes & (NodeMask{0, 1} << incoming.src)) !=
                NodeMask{};
            bool previous_joint_leased =
                incoming.joint >= 0 &&
                (previous.cb.joint_busy.nodes & (NodeMask{0, 1} << incoming.joint)) !=
                    NodeMask{};
            bool previous_joint2_leased =
                incoming.joint2 >= 0 &&
                (previous.cb.joint_busy.nodes &
                 (NodeMask{0, 1} << incoming.joint2)) != NodeMask{};
            PNR_LOG1("ROUT",
                     "docking backward entry[{}] incoming[{}]: prev=({},{}) "
                     "tile='{}' "
                     "cb='{}', dst={} '{}', src={} '{}', joint={} '{}', "
                     "joint2={} '{}', "
                     "path_free={}, leased(dst={},src={},joint={},joint2={}), "
                     "deadend={}, "
                     "owners(dst='{}',dst_transit='{}',src='{}',src_transit='{}"
                     "',joint='{}"
                     "',joint_transit='{}',joint2='{}',joint2_transit='{}')",
                     entry_index, incoming_index, previous.coord.x,
                     previous.coord.y, tileNameForDump(&previous),
                     previous.cb_type ? previous.cb_type->name : std::string{},
                     incoming.dst,
                     nodeDebugName(previous, fpga::CB_NODE_DST, incoming.dst),
                     incoming.src,
                     nodeDebugName(previous, fpga::CB_NODE_SRC, incoming.src),
                     incoming.joint,
                     incoming.joint >= 0
                         ? nodeDebugName(previous, fpga::CB_NODE_JOINT,
                                           incoming.joint)
                         : std::string{"direct"},
                     incoming.joint2,
                     incoming.joint2 >= 0
                         ? nodeDebugName(previous, fpga::CB_NODE_JOINT,
                                           incoming.joint2)
                         : std::string{},
                     incoming.lease_ok, previous_dst_leased,
                     previous_src_leased, previous_joint_leased,
                     previous_joint2_leased,
                     (previous.cb.src_deadend.nodes &
                      (NodeMask{0, 1} << incoming.src)) != NodeMask{},
                     nodeOwnerForDump(&previous, fpga::CB_NODE_DST,
                                      incoming.dst, false),
                     nodeOwnerForDump(&previous, fpga::CB_NODE_DST,
                                      incoming.dst, true),
                     nodeOwnerForDump(&previous, fpga::CB_NODE_SRC,
                                      incoming.src, false),
                     nodeOwnerForDump(&previous, fpga::CB_NODE_SRC,
                                      incoming.src, true),
                     nodeOwnerForDump(&previous, fpga::CB_NODE_JOINT,
                                      incoming.joint, false),
                     nodeOwnerForDump(&previous, fpga::CB_NODE_JOINT,
                                      incoming.joint, true),
                     nodeOwnerForDump(&previous, fpga::CB_NODE_JOINT,
                                      incoming.joint2, false),
                     nodeOwnerForDump(&previous, fpga::CB_NODE_JOINT,
                                      incoming.joint2, true));
        }

    }

    PNR_LOG1(
        "ROUT",
        "docking backward summary: net='{}', free_reachable={}, "
        "free_unreachable={}, blocked_reachable={}, "
        "entries={}",
        task.net_name, free_reachable, free_unreachable, blocked_reachable,
        entries.size());
}

// Format a mask-only docking attempt as the exact DST/JOINT/SRC node sequence.
// Called by logDockingAttemptPaths().
std::string dockingAttemptPath(const DockingBackwardAttempt &attempt)
{
    std::string path;
    std::string last_node;
    auto append =
        [&](Tile *tile, fpga::CBNodeNameType type, int node, const Coord &coord)
    {
        const char *kind = type == fpga::CB_NODE_LOCAL ? "LOCAL"
                           : type == fpga::CB_NODE_DST ? "DST"
                           : type == fpga::CB_NODE_SRC ? "SRC"
                                                       : "JOINT";
        std::string name =
            tile ? nodeDebugName(*tile, type, node) : std::string{};
        if (name.empty())
        {
            name = "NODE";
        }

        std::string current =
            std::format("{}_{}({},{}).{}", name, kind, coord.x, coord.y, node);
        if (current == last_node)
        {
            return;
        }

        if (!path.empty())
        {
            path += "->";
        }

        path += current;
        last_node = std::move(current);
    };

    for (const Wire &fragment : attempt.fragments)
    {
        Tile *source =
            fpga::Device::current().getTile(fragment.from.x, fragment.from.y);
        Tile *target =
            fpga::Device::current().getTile(fragment.to.x, fragment.to.y);
        if (fragment.type == Wire::WIRE_TILE_PIN)
        {
            append(source, fpga::CB_NODE_LOCAL, fragment.local, fragment.from);
            continue;
        }

        append(source, fpga::CB_NODE_DST, fragment.local, fragment.from);
        if (fragment.joint2 >= 0)
        {
            append(source, fpga::CB_NODE_JOINT, fragment.joint2, fragment.from);
        }

        if (fragment.joint >= 0)
        {
            append(source, fpga::CB_NODE_JOINT, fragment.joint, fragment.from);
        }

        if (fragment.jump >= 0)
        {
            append(source, fpga::CB_NODE_SRC, fragment.jump, fragment.from);
            append(target, fpga::CB_NODE_DST, fragment.dst, fragment.to);
        }

    }

    return path;
}

// Emit every backward branch retained by a focused docking probe.
// Called by RouteDesign::routeDesign().
// Each backward attempt has its own path and index to print.
void logDockingAttemptPaths(const std::string &net_name, Tile &target,
                            const DockingResult &result, const char *context)
{
    for (size_t index = 0; index < result.backward_attempts.size(); ++index)
    {
        const DockingBackwardAttempt &attempt = result.backward_attempts[index];
        PNR_LOG1(
            "ROUT",
            "routeDesign {} backward attempt[{}]: net='{}', target=({},{}), "
            "seed_dst={} '{}', result={}, fragments={}, path={}",
            context, index + 1, net_name, target.coord.x, target.coord.y,
            attempt.target_dst,
            nodeDebugName(target, fpga::CB_NODE_DST, attempt.target_dst),
            attempt.result, attempt.fragments.size(),
            dockingAttemptPath(attempt));
    }

}

// Trace fixed endpoints whose mapped inputs admit local search or full Grounding.
// Called by RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection() and
// extendPartialRoute(), with calls in Mesh.cpp and fanout_gap_replay.cpp.
bool traceFixedConnection(
    Tile &from, Tile &to, int from_pos, rtl::Inst &dst_inst,
    const std::string &to_port, std::vector<Wire> &wire, int iteration_limit,
    bool start_from_dst, const std::string &start_dst_wire, bool *complete,
    RouteDesign::RouteStats *stats, RouteDesign *router, rtl::Net *current_net,
    bool branch_from_existing, rtl::Inst *current_source,
    const std::string &current_source_port,
    const std::string &current_route_name, NodeMask pins,
    bool debug_attempt, RouteSearchReport *report, bool allow_takeoff_preempt,
    bool allow_docking_terminal_preempt, const NodeMask *resume_sources,
    std::span<const Wire> retained_prefix,
    size_t *docking_budget)
{
    wire.clear();
    *complete = false;
    if (stats)
    {
        stats->exhausted_coord = {-1, -1};
        stats->exhausted_node = -1;
    }

    if (!from.cb_type || !to.cb_type || from_pos < 0 ||
        from_pos >= CB_MAX_NODES)
        return false;
    if (start_from_dst && !branch_from_existing &&
        from.cb.dst_busy.nodes.testBit(from_pos))
        return false;

    const auto reserved_joints =
        fpga::packedInputJointReservations(to, &dst_inst, to_port);
    pins &= ~to.pin_state.leased_nodes;
    if (pins == NodeMask{} ||
        !targetPinsMayHaveUnreservedEntry(to, pins, reserved_joints))
        return false;
    if (stats)
        ++stats->route_searches;

    const auto type = start_from_dst ? fpga::CB_NODE_DST : fpga::CB_NODE_LOCAL;
    const bool allow_partial = router && !router->complete_routes_only;
    const bool io_endpoint = isIOBEndpoint(dst_inst);
    constexpr int radius = fpga::FULL_SEARCH_RADIUS;
    // Share one allowance across the bounded Grounding calls of this attempt.
    size_t local_docking_budget = full_search_states_per_hop * dockingHopLimit(radius);
    size_t &docking_expansions = docking_budget ? *docking_budget
                                                : local_docking_budget;
    const RouteDesign::RouteTask task{.from = current_source,
                                      .to = &dst_inst,
                                      .net = current_net,
                                      .from_port = current_source_port,
                                      .to_port = to_port,
                                      .net_name = current_route_name,
                                      .fanout = branch_from_existing};
    const bool can_preempt = router && current_net &&
                             router->route_preemption_enabled &&
                             (!router->fanout_stage || router->fanout_preemption_enabled);
    fpga::Tile *target_tiles[] = {&to};
    auto make_pin = [&](Tile &tile, int pin)
    {
        Wire terminal;
        terminal.from = terminal.to = tile.coord;
        terminal.local = pin;
        fillTilePinEndpoint(terminal, dst_inst, to_port, fpga::TILE_PIN_INPUT);
        return terminal;
    };

    auto append_docking_path = [&](std::vector<Wire> &prefix,
                                   std::vector<Wire> &suffix)
    {
        if (prefix.empty() && suffix.front().from == from.coord &&
            start_from_dst && branch_from_existing &&
            from.cb.dst_busy.nodes.testBit(from_pos))
        {
            suffix.front().pos = ROUTE_POS_FORK;
            suffix.front().owns_dst = false;
        }

        fillTilePinEndpoint(suffix.back(), dst_inst, to_port, fpga::TILE_PIN_INPUT);
        prefix.insert(prefix.end(), std::make_move_iterator(suffix.begin()),
                      std::make_move_iterator(suffix.end()));
    };
    auto add_typed_source_pin = [&](std::vector<Wire> &path)
    {
        if (start_from_dst || !current_source || path.empty() ||
            path.front().type != Wire::WIRE_ROUTE_EDGE)
            return;
        Wire source;
        source.from = source.to = from.coord;
        source.local = from_pos;
        fillTilePinEndpoint(source, *current_source, current_source_port,
                            fpga::TILE_PIN_OUTPUT);
        path.insert(path.begin(), std::move(source));
    };

    struct BlockedEndpoint
    {
        std::vector<Wire> route;
        bool takeoff;
        GroundingTerminalPath entry;
        int pin = -1;
    };

    std::vector<BlockedEndpoint> blocked_paths;
    auto remember_blocked_path = [&](const std::vector<Wire> &prefix,
                                     std::vector<Wire> &suffix,
                                     bool takeoff,
                                     int pin, GroundingTerminalPath entry)
    {
        if (suffix.empty())
            return;
        auto &candidate = blocked_paths.emplace_back(
            BlockedEndpoint{prefix, takeoff, entry, pin});
        append_docking_path(candidate.route, suffix);
        add_typed_source_pin(candidate.route);
    };

    const std::function<bool()> stop_trace = [router] { return router->routeStageSearchCancelled(); };
    Docking docking;
    docking.search_cancel = router ? &stop_trace : nullptr;
    docking.terminal_tiles = target_tiles;
    docking.sink = [&](Tile &arrival, int dst, bool owns_dst,
                       std::vector<Wire> &terminal)
    {
        if (&arrival != &to)
            return false;
        if (pins.for_each_set_bit([&](int pin)
        {
            if (to.isPinNodeLeased(pin) ||
                !canUseLocalInput(to.cb, dst, pin, {}, owns_dst))
                return false;
            const auto entry = localSearch(*to.cb_type, LocalSearchDirection::input,
                pin, dst, reserved_joints | to.cb.joint_busy.nodes | to.cb.joint_dst_deadend.nodes);
            if (!entry)
                return false;

            Wire path;
            path.from = path.to = to.coord;
            path.local = dst;
            path.joint = entry->joint;
            path.joint2 = entry->joint2;
            path.pos = owns_dst ? ROUTE_POS_FORK : ROUTE_POS_TRANSIT;
            path.owns_dst = !owns_dst;
            if (const auto *name = to.cb_type->nodeName(fpga::CB_NODE_DST, dst))
                path.from_wire_name = *name;
            terminal = {path, make_pin(to, pin)};
            return true;
        }))
            return true;

        if (!owns_dst && to.cb.dst_busy.nodes.testBit(dst))
            return false;
        const NodeMask relays = to.cb_type->dst_local.get(dst).nodes &
            ~(to.cb.local_busy.nodes | to.pin_state.leased_nodes);
        return forEachSearchNode(*to.cb_type, CB_NODE_LOCAL, relays, [&](int relay)
        {
            if (!docking.local_terminal(to, relay, terminal))
                return false;
            Wire edge;
            edge.type = Wire::WIRE_ROUTE_EDGE;
            edge.from = edge.to = to.coord;
            edge.from_node_type = CB_NODE_DST;
            edge.from_node = dst;
            edge.to_node_type = CB_NODE_LOCAL;
            edge.to_node = relay;
            terminal.insert(terminal.begin(), edge);
            return true;
        });
    };
    // Check same-Crossbar Grounding directly and through one available LOCAL.
    // Called by Docking::tryTerminal() before the fixed-window search.
    // Each pin and LOCAL relay can have different leases and a different physical path.

    docking.approach = [&](Tile &arrival, fpga::CBNodeNameType type, int node,
                           std::vector<Wire> &prefix)
    {
        using Result = Docking::ApproachResult;
        const bool source_local = type == fpga::CB_NODE_LOCAL &&
                                  prefix.empty() && &arrival == &from &&
                                  !start_from_dst && node == from_pos;
        if (!source_local && type != fpga::CB_NODE_DST)
            return Result::continue_trace;
        const bool use_io_docking = io_endpoint && !source_local;
        if (!withinSearchWindow(arrival.coord, to.coord, fpga::FULL_SEARCH_START_RADIUS) ||
            (router && router->routeStageSearchCancelled()))
            return Result::continue_trace;

        const auto failure = source_local ? Result::continue_trace : Result::failed;
        auto *congestion = RouteCongestionTrace::current;
        if (congestion)
            congestion->stream() << "FIXED_DOCKING_BEGIN from=(" << arrival.coord.x << ','
                << arrival.coord.y << ") node=" << int(type) << ':' << node
                << " goal=(" << to.coord.x << ',' << to.coord.y << ") radius="
                << radius << " driver_probe=" << source_local
                << " states_left=" << docking_expansions << '\n';
        if (docking_expansions == 0)
            return failure;

        const auto *name = arrival.cb_type->nodeName(type, node);
        const std::string arrival_wire = name ? *name : start_dst_wire;
        BackwardResolveIndex index;
        if (router)
            index = router->backwardDockingIndex(to.coord, radius);
        const bool takeoff = prefix.empty() && &arrival == &from &&
                              node == from_pos &&
                              (source_local || (start_from_dst && branch_from_existing));
        const bool check_takeoff = !use_io_docking && can_preempt && allow_takeoff_preempt && takeoff;
        DockingResult path = dockGrounding(arrival, node, arrival_wire, to, pins,
            dockingHopLimit(radius), radius,
            debug_attempt, reserved_joints, router ? &index : nullptr,
            source_local, check_takeoff, &docking_expansions);
        if (congestion)
            congestion->stream() << "FIXED_DOCKING_END connected=" << path.success
                << " states_left=" << docking_expansions << '\n';
        if (!path.success)
        {
            if (check_takeoff)
                for (auto &bridge : path.blocked_bridges)
                {
                    DockingResult candidate;
                    if (materializeDockingBridge(bridge, candidate))
                        remember_blocked_path(prefix, candidate.fragments,
                                              true, -1, {});
                }

            if (can_preempt && allow_docking_terminal_preempt &&
                path.blocked_terminal_reachable)
                remember_blocked_path(prefix, path.blocked_terminal_fragments,
                                      false, path.blocked_pin,
                                      {path.blocked_dst, path.blocked_joint,
                                       path.blocked_joint2});
            return failure;
        }

        if (path.fragments.empty())
            return failure;
        append_docking_path(prefix, path.fragments);
        return Result::connected;
    };
    // Ground a placed connection and end the forward root at its first eligible DST.
    // Called by TraceRouteForward::finishApproach() for eligible anchors.

    docking.local_terminal = [&](Tile &tile, int local, std::vector<Wire> &terminal)
    {
        if (&tile != &to)
            return false;
        if (pins.testBit(local))
        {
            terminal.push_back(make_pin(tile, local));
            return true;
        }

        // A reached LOCAL can ground an adjacent input even after the
        // shared backward Docking allowance has been spent.
        const int pin = (tile.cb_type->local_local.get(local).nodes & pins &
                         ~(tile.cb.local_busy.nodes | tile.pin_state.leased_nodes)).firstSetBit();
        if (pin < 0 || inputLocalReserved(tile, local))
            return false;
        auto &edge = terminal.emplace_back();
        edge.type = Wire::WIRE_ROUTE_EDGE;
        edge.from = edge.to = tile.coord;
        edge.from_node_type = edge.to_node_type = fpga::CB_NODE_LOCAL;
        edge.from_node = local;
        edge.to_node = pin;
        terminal.push_back(make_pin(tile, pin));
        return true;
    };

    std::vector<Wire> partial;
    TraceRouteForward trace;
    trace.docking = &docking;
    trace.max_expansions = fixed_trace_budget;
    trace.max_hops = allow_partial
        ? static_cast<size_t>(std::max(1, suffixDepthBeforeDocking(
              dockingWindowDistance(from.coord, to.coord), radius,
              std::max(1, router->route_suffix_depth_limit))))
        : fixed_trace_budget;
    trace.partial_prefix = allow_partial ? &partial : nullptr;
    if (resume_sources)
        trace.root_exclusions = *resume_sources;
    RouteDiagnostic diagnostic;
    if (RouteCongestionTrace::current || debug_attempt ||
        routeDebugMatches("SCALEPNR_DEBUG_ROUTE_NET", current_route_name))
    {
        diagnostic.decisions = RouteCongestionTrace::current
            ? &RouteCongestionTrace::current->stream() : &std::cout;
        trace.diagnostic = &diagnostic;
    }

    const auto trace_with_prefix_visits = [&](const auto &self, std::span<const Wire> prefix) -> bool
    {
        const auto departure = std::ranges::find_if(prefix, [](const Wire &fragment)
        {
            return fragment.from != fragment.to &&
                   (fragment.type == Wire::WIRE_CROSSBAR || fragment.type == Wire::WIRE_ROUTE_EDGE);
        });
        if (departure == prefix.end())
        {
            // The trace counts the current anchor and all new physical entrances.
            trace.run(&from, type, from_pos, to.coord,
                      start_from_dst ? std::max<size_t>(1, retained_prefix.size()) : 0);
            return true;
        }

        const auto at = departure->from;
        auto *tile = Device::current().getTile(at.x, at.y);
        if (!tile)
            return false;
        const RouteTileVisit visit{tile};
        return visit.accepted && self(self, prefix.subspan(departure - prefix.begin() + 1));
    };
    // Count the retained departures once and keep their visits active while tracing the suffix.
    // Called by traceFixedConnection() and recursively for each retained physical jump.
    if (!trace_with_prefix_visits(trace_with_prefix_visits, retained_prefix))
        return false;
    if (stats)
    {
        stats->search_pops += trace.expanded;
        stats->edge_trials += trace.edge_checks;
        if (trace.expanded > 0)
            stats->edge_accepted += trace.expanded - 1;
        stats->src_deadend_marks += trace.failed_states;
    }
    if (report)
    {
        report->start_expanded |= trace.expanded != 0;
        // A retained root that fails its own Grounding cannot extend this suffix.
        report->start_accepted |= trace.success || trace.expanded > 1;
        report->exhausted = !trace.success && !trace.budget_exhausted &&
                            !trace.timed_out && !trace.grounding_failed;
        report->root_tried |= trace.root_tried;
    }

    // Use only endpoint paths already proved by bounded Grounding on arrival.
    if (!trace.success && !trace.cancelled && !trace.budget_exhausted && !trace.timed_out &&
        !blocked_paths.empty() && !router->routeStageSearchCancelled())
    {
        const NodeMask incoming = incomingDstMaskForRouteTile(to);
        for (auto &candidate : blocked_paths)
        {
            auto cut = [&](std::vector<fpga::RouteCutNode> *released)
            {
                if (candidate.takeoff)
                {
                    const auto first = std::find_if(candidate.route.begin(),
                        candidate.route.end(), [](const Wire &wire)
                        { return wire.type == Wire::WIRE_CROSSBAR; });
                    return first != candidate.route.end() &&
                           RouteDesign::preemptTakeoff(router, *first, task,
                                                      true, released);
                }
                return router->preemptGroundingTerminal(
                           to, candidate.pin, incoming, reserved_joints,
                           task, candidate.entry, released, true, candidate.route).dst >= 0;
            };
            std::vector<fpga::RouteCutNode> released;
            if (!cut(&released) || !commitPreparedRouteWithPreemption(
                    candidate.route, released, [&] { return cut(nullptr); }))
                continue;

            wire = std::move(candidate.route);
            *complete = true;
            if (stats)
                ++stats->completed_by_depth[statDepthBucket(routeCrossbarFragments(&wire))];
            return true;
        }

    }

    if (!trace.success && partial.empty())
    {
        if (stats && trace.exhausted_hop.depth != 0)
        {
            stats->exhausted_coord = trace.exhausted_hop.coord;
            stats->exhausted_type = trace.exhausted_hop.type;
            stats->exhausted_node = trace.exhausted_hop.node;
        }

        else if (stats && trace.partial_dst >= 0)
        {
            stats->exhausted_coord = trace.partial_landing;
            stats->exhausted_type = CB_NODE_DST;
            stats->exhausted_node = trace.partial_dst;
        }

        return false;
    }

    wire = trace.success ? std::move(trace.fragments) : std::move(partial);
    if (wire.empty())
        return false;
    if (!trace.success)
    {
        wire.back().landing_unrouted = true;
        if (wire.back().type == Wire::WIRE_ROUTE_EDGE)
            wire.back().owns_dst = false;
        if (report)
            report->tried_levels.push_back(report->root_tried);
    }

    // A typed first LOCAL edge needs its output pin to establish the endpoint.
    add_typed_source_pin(wire);

    size_t failed_fragment = 0;
    if (!commitPreparedRoute(wire, &failed_fragment))
    {
        if (diagnostic.decisions && failed_fragment < wire.size())
        {
            const auto &fragment = wire[failed_fragment];
            *diagnostic.decisions << "FORWARD_LEASE_REJECTED fragment="
                << failed_fragment << " from=(" << fragment.from.x << ','
                << fragment.from.y << ") to=(" << fragment.to.x << ','
                << fragment.to.y << ") type=" << fragment.type
                << " local=" << fragment.local << " jump=" << fragment.jump
                << " dst=" << fragment.dst << " owns_dst=" << fragment.owns_dst
                << '\n';
        }

        wire.clear();
        return false;
    }

    *complete = trace.success;
    if (stats)
    {
        auto &by_depth = *complete ? stats->completed_by_depth : stats->partial_by_depth;
        ++by_depth[statDepthBucket(routeCrossbarFragments(&wire))];
    }

    (void)iteration_limit;
    return true;
}
// Route a fixed connection with the shared forward trace, including any retained Tile visits.
// Called by routePlacedConnection(), extendPartialRoute() and routeFanoutConnection().
// Also called by Mesh::fixedTrace(), fanout_gap_replay.cpp, 2.4_trace_forward_docking_5x5.cpp
// and 3.2_grounding_via_local_relay.cpp.

// Records the resource pin after the router has selected the concrete LOCAL.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::tryCompleteMovingSourcePrefix(),
// attachSharedDestinationLocalFanout(), makeEndpointWire(), prependSourceEndpoint(), traceFixedConnection(),
// traceMovingConnection() and tryDirectResourceRoute(), with calls in Mesh.cpp.
void fillTilePinEndpoint(Wire &wire, rtl::Inst &inst, const std::string &port,
                         fpga::TilePinNameType dir)
{
    wire.type = Wire::WIRE_TILE_PIN;
    wire.pos = inst.pos;
    wire.setEndpoint({
        .resource = inst.tile.peer ? inst.tile->coord : Coord{},
        .resource_node = inst.tile.peer && inst.cell_ref.peer
            ? inst.tile->getResourceNodeNum(inst.cell_ref->type, port, inst.pos,
                                            dir, wire.local)
            : -1,
        .pin_dir = dir,
        .cell_type = inst.cell_ref.peer ? inst.cell_ref->type : std::string{},
        .port = port,
    });
}

// Adds the source resource-to-crossbar hop before the first crossbar fragment.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection() and traceMovingConnection().
//
// Routing stores crossbar fragments first, so export needs this explicit endpoint fragment.
void prependSourceEndpoint(std::vector<Wire> &route, rtl::Inst &from,
                           const std::string &from_port)
{
    if (route.empty() ||
        (route.front().type == Wire::WIRE_TILE_PIN &&
         route.front().endpoint().pin_dir == fpga::TILE_PIN_OUTPUT) ||
        !from.tile.peer)
    {
        return;
    }

    Wire source;
    source.from = route.front().from;
    source.to = route.front().from;
    source.local = route.front().local;
    fillTilePinEndpoint(source, from, from_port, fpga::TILE_PIN_OUTPUT);
    route.insert(route.begin(), std::move(source));
}


// Collect the physical nets incident on an instance, including distributed constant routes.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::movingInputTasks(), allIncidentRoutesComplete(), collectIncompleteIncidentRouteTasks() and
// moveTrunkSink().
std::vector<rtl::Net *>
incidentRouteNets(const std::unordered_set<rtl::Inst *> &endpoints,
                  rtl::Net *extra_net)
{
    // Include the physical net for global constants: their logical -1/-2 alias
    // does not name the distributed route that owns the retained binding.
    std::vector<rtl::Net *> nets;
    std::unordered_set<rtl::Net *> seen;
    auto append = [&](rtl::Net *net)
    {
        if (net && seen.insert(net).second)
        {
            nets.push_back(net);
        }

    };

    append(extra_net);
    for (rtl::Inst *endpoint : endpoints)
    {
        if (!endpoint)
        {
            continue;
        }

        for (rtl::Conn &conn : endpoint->conns)
        {
            if (conn.port_ref.peer)
            {
                append(
                    findNetByDesignator(*endpoint, conn.port_ref->designator));
            }

            if (!conn.port_ref.peer ||
                conn.port_ref->type != rtl::Port::PORT_IN)
            {
                continue;
            }

            rtl::Conn *driver = conn.follow();
            if (!driver || !driver->port_ref.peer ||
                !driver->port_ref->is_global || !driver->inst_ref.peer ||
                !driver->inst_ref->cell_ref.peer ||
                !driver->inst_ref->cell_ref->module_ref.peer)
            {
                continue;
            }

            const int constant = driver->port_ref->designator;
            if (constant != -1 && constant != -2)
                continue;
            rtl::Module *module = driver->inst_ref->cell_ref->module_ref.peer;
            append(findIndexedDistributedConstantNet(*module, constant == -2));
        }

    }

    return nets;
}




// Count incomplete physical bindings without changing ownership or queues.
// Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
// Completion depends on the actual fragment storage of each binding in each net.
//
// This separates scheduler task counts from the route state they represent.
size_t countIncompleteRouteBindings(const rtl::Design &design)
{
    size_t count = 0;
    for (const auto &module_ref : design.modules)
    {
        for (const auto &net_ref : module_ref.nets)
        {
            if (net_ref.void_net || net_ref.distributed_source ||
                !net_ref.routeCanBePreempted())
            {
                continue;
            }

            for (const rtl::NetRouteBinding &binding : net_ref.routes)
            {
                if (netBindingIsVoid(net_ref, binding))
                {
                    continue;
                }

                if (!binding.owner ||
                    binding.route_index >= binding.owner->wires.size() ||
                    !routeIsComplete(binding.owner->wires[binding.route_index]))
                {
                    ++count;
                }

            }

        }

    }

    return count;
}

// Audit every physical binding when all stage queues become empty.
// Called by RouteDesign::routeDesign().
//
// Moving can invalidate a non-focused sibling after its task was removed from the queue.
size_t collectIncompleteRouteTasks(rtl::Design &design,
                                   std::vector<RouteDesign::RouteTask> &tasks)
{
    size_t added = 0;
    for (auto &module_ref : design.modules)
    {
        for (auto &net_ref : module_ref.nets)
        {
            rtl::Net &net = net_ref;
            if (net.void_net || net.distributed_source ||
                !net.routeCanBePreempted())
            {
                continue;
            }

            for (size_t binding_index = 0; binding_index < net.routes.size();)
            {
                const rtl::NetRouteBinding &binding = net.routes[binding_index];
                if (netBindingIsVoid(net, binding))
                {
                    ++binding_index;
                    continue;
                }

                bool has_route =
                    binding.owner &&
                    binding.route_index < binding.owner->wires.size();
                bool complete =
                    has_route &&
                    routeIsComplete(binding.owner->wires[binding.route_index]);
                bool has_complete_twin = false;
                if (!has_route)
                {
                    for (size_t twin_index = 0; twin_index < net.routes.size();
                         ++twin_index)
                    {
                        if (twin_index == binding_index)
                        {
                            continue;
                        }

                        const rtl::NetRouteBinding &twin =
                            net.routes[twin_index];
                        if (twin.route_name != binding.route_name ||
                            twin.from != binding.from ||
                            twin.to != binding.to ||
                            twin.from_port != binding.from_port ||
                            twin.to_port != binding.to_port || !twin.owner ||
                            twin.route_index >= twin.owner->wires.size() ||
                            !routeIsComplete(
                                twin.owner->wires[twin.route_index]))
                        {
                            continue;
                        }

                        has_complete_twin = true;
                        break;
                    }

                }

                if (pnr::discardOwnerlessDuplicateBinding(has_route,
                                                          has_complete_twin))
                {
                    net.eraseRouteBinding(binding_index);
                    if (RouteCongestionTrace::current)
                        RouteCongestionTrace::current->changed();
                    continue;
                }

                if (!pnr::incidentBindingNeedsRouting(false, has_route,
                                                      complete))
                {
                    ++binding_index;
                    continue;
                }

                bool fanout =
                    !net.distributed_source && binding.from &&
                    pnr::incidentBindingIsFanout(hasOtherCompleteSourceBinding(
                        *binding.from, binding.from_port, &binding));
                RouteDesign::RouteTask task{.from = binding.from,
                                            .to = binding.to,
                                            .net = &net,
                                            .from_port = binding.from_port,
                                            .to_port = binding.to_port,
                                            .net_name = binding.route_name,
                                            .fanout = fanout};
                if (appendUniqueRouteTask(tasks, task))
                {
                    ++added;
                }

                ++binding_index;
            }

        }

    }

    return added;
}


// Recover the original source endpoint feeding a generated passthrough.
// Called by RouteDesign::driverMoving(), RouteDesign::performMovingRelocation(), RouteDesign::routeTaskOrFail() and completeFanoutSeedBindings().
// The passthrough's input must be identified from its connected ports.
bool passthroughInputSourceEndpoint(rtl::Inst &inst, rtl::Inst *&source_inst,
                                    std::string &source_port)
{
    // A generated source passthrough is fed by the real source pin through a
    // void net.
    if (!inst.cell_ref.peer)
    {
        return false;
    }

    auto kind = inst.cell_ref->attributes.find("scalepnr_passthrough");
    if (kind == inst.cell_ref->attributes.end() || kind->second != "source")
    {
        return false;
    }

    for (rtl::Conn &conn : inst.conns)
    {
        if (!conn.port_ref.peer || conn.port_ref->type != rtl::Port::PORT_IN)
        {
            continue;
        }

        rtl::Conn *driver = conn.follow();
        if (!driver || !driver->inst_ref.peer || !driver->port_ref.peer)
        {
            continue;
        }

        source_inst = driver->inst_ref.peer;
        source_port = driver->port_ref->makeName();
        return true;
    }

    return false;
}

// Scale the iteration budget with the number of cells in this run.
// Called by RouteDesign::routeDesign().
int iterationLimitFromCells(int cells)
{
    return std::max(16, cells / 10);
}

// Increase the search depth with the attempt count up to the configured limit.
// Called by RouteDesign::routeNetTaskImpl().
int routeDepthLimitForAttempt(size_t attempt, int max_limit)
{
    return std::min(max_limit, 5 + static_cast<int>(attempt));
}


// Count eligible cells reachable from this bunch without counting a cell twice.
// Called by countDesignCells() and countReachableCells().
// Reachability follows live connection and bunch links and observes each instance's traversal mark.
int countReachableCells(rtl::Inst &inst, RegBunch *bunch, uint64_t mark)
{
    // Do not size a partial run's searches and passes from the whole RTL cone.
    if (inst.pnr_pending || inst.pnr_completed)
        return 0;
    if (inst.mark == mark)
    {
        return 0;
    }

    inst.mark = mark;

    int cells = inst.cell_ref.peer && inst.cell_ref->module_ref.peer &&
                        inst.cell_ref->module_ref->is_blackbox
                    ? 1
                    : 0;

    for (auto &conn : inst.conns)
    {
        if (!conn.port_ref.peer || conn.port_ref->type != rtl::Port::PORT_IN)
        {
            continue;
        }

        rtl::Conn *driver_conn = conn.follow();
        if (!driver_conn || !driver_conn->inst_ref.peer)
        {
            continue;
        }

        cells += countReachableCells(*driver_conn->inst_ref, nullptr, mark);
    }

    if (bunch)
    {
        for (auto &subbunch : bunch->sub_bunches)
        {
            if (subbunch.reg)
            {
                cells += countReachableCells(*subbunch.reg, &subbunch, mark);
            }

        }

    }

    return cells;
}

// Count the distinct active cells reachable from the design's register bunches.
// Called by RouteDesign::routeDesign().
// Different bunch roots can reach overlapping instance trees and share the same traversal mark.
int countDesignCells(std::list<Referable<RegBunch>> &bunch_list)
{
    uint64_t mark = rtl::Inst::genMark();
    int cells = 0;
    for (auto &bunch : bunch_list)
    {
        if (bunch.reg)
        {
            cells += countReachableCells(*bunch.reg, &bunch, mark);
        }

    }

    return cells;
}

// Clear Tile routing leases, pin state and routelist ownership before fresh routing.
// Called by RouteDesign::routeDesign().
// Each Tile owns its Crossbar, pin leases and route references.
void resetRoutingState()
{
    for (auto &tile : fpga::Device::current().tile_grid)
    {
        tile.cb = {};
        tile.cb.type = tile.cb_type;
        tile.pin_state = {};
        tile.clearRoutedNets();
    }

}

// Construct a route endpoint fragment using the placed instance and its physical pin.
// No in-tree callers.
Wire makeEndpointWire(rtl::Inst &from, const std::string &from_port,
                      rtl::Inst &to, const std::string &to_port)
{
    Wire wire;

    if (isIoBuffer(from, Tech::current().buffers_ports) && from.tile.peer)
    {
        wire.from = from.tile->coord;
        wire.to = from.tile->coord;
        wire.local =
            from.tile
                ->getOutputPinNodes(from.cell_ref->type, from_port, from.pos)
                .firstSetBit();
        if (wire.local < 0)
        {
            wire.local = from.pos;
        }

        fillTilePinEndpoint(wire, from, from_port, fpga::TILE_PIN_OUTPUT);
        return wire;
    }

    if (isIoBuffer(to, Tech::current().buffers_ports) && to.tile.peer)
    {
        wire.from = to.tile->coord;
        wire.to = to.tile->coord;
        wire.local = to.tile->getPinNodes(to.cell_ref->type, to_port, to.pos)
                         .firstSetBit();
        if (wire.local < 0)
        {
            wire.local = to.pos;
        }

        fillTilePinEndpoint(wire, to, to_port, fpga::TILE_PIN_INPUT);
        return wire;
    }

    if (to.tile.peer)
    {
        wire.from = to.tile->coord;
        wire.to = to.tile->coord;
        wire.local = to.tile->getPinNodes(to.cell_ref->type, to_port, to.pos)
                         .firstSetBit();
        fillTilePinEndpoint(wire, to, to_port, fpga::TILE_PIN_INPUT);
        return wire;
    }

    if (from.tile.peer)
    {
        wire.from = from.tile->coord;
        wire.to = from.tile->coord;
        wire.local =
            from.tile
                ->getOutputPinNodes(from.cell_ref->type, from_port, from.pos)
                .firstSetBit();
        fillTilePinEndpoint(wire, from, from_port, fpga::TILE_PIN_OUTPUT);
        return wire;
    }

    wire.from = Coord{-1, -1};
    wire.to = Coord{-1, -1};
    wire.setEndpoint({.port = to_port.empty() ? from_port : to_port});
    return wire;
}

// Test candidate routing Tiles for an available exit from the placed output.
// Called by RouteDesign::sinkMoving() and RouteDesign::routePlacedConnection().
// Each candidate Tile has its own endpoint mapping and exit connectivity.
bool anyRoutableOutputCandidate(const std::vector<Tile *> &route_tiles,
                                rtl::Inst &inst, const std::string &port,
                                NodeMask output_nodes)
{
    for (Tile *tile : route_tiles)
    {
        if (!tile)
        {
            continue;
        }

        NodeMask route_nodes = routeTileEndpointNodes(*tile, inst, port, true);
        bool same_coord = inst.tile.peer &&
                          inst.tile->coord.x == tile->coord.x &&
                          inst.tile->coord.y == tile->coord.y;
        route_nodes = pnr::mappedOutputCandidateNodes(
            route_nodes, output_nodes, same_coord,
            supportsOutputLocalNodes(*tile, output_nodes));
        bool has_routable = route_nodes.for_each_set_bit(
            [&](int local) { return isRoutableOutputLocal(*tile, local); });
        if (has_routable)
        {
            return true;
        }

    }

    return false;
}

// Check mapped outputs for a free physical Takeoff from this placement.
// Called by RouteDesign::movingSourceNeedsRelocation().
// Each routing Tile supplies its own mapping and output ownership.
bool anyFreeRoutableOutputCandidate(const std::vector<Tile *> &route_tiles,
                                    rtl::Inst &inst, const std::string &port,
                                    NodeMask output_nodes, rtl::Net *net)
{
    for (Tile *tile : route_tiles)
    {
        if (!tile)
        {
            continue;
        }

        NodeMask route_nodes = routeTileEndpointNodes(*tile, inst, port, true);
        bool same_coord = inst.tile.peer &&
                          inst.tile->coord.x == tile->coord.x &&
                          inst.tile->coord.y == tile->coord.y;
        route_nodes = pnr::mappedOutputCandidateNodes(
            route_nodes, output_nodes, same_coord,
            supportsOutputLocalNodes(*tile, output_nodes));
        bool has_free_takeoff = route_nodes.for_each_set_bit(
            [&](int local)
            {
                return !sourceLocalOwnedByDifferentEndpoint(*tile, local, inst,
                                                            port, net) &&
                       localSearch(tile->cb, local);
            });
        if (has_free_takeoff)
        {
            return true;
        }

    }

    return false;
}

// Connect compatible same-Tile resources using their dedicated internal path.
// Called by RouteDesign::routePlacedConnection().
bool tryDirectResourceRoute(rtl::Inst &from, const std::string &from_port,
                            rtl::Inst &to, const std::string &to_port,
                            std::vector<Wire> &wire, rtl::Net *net)
{
    if (!from.tile.peer || !to.tile.peer || from.tile.peer != to.tile.peer)
    {
        return false;
    }

    // Only an explicitly tile-internal endpoint may omit crossbar routing.
    // Ordinary same-tile nets must lease a real path through the routing graph.
    if (!net || !netEndpointIsVoid(*net, &to, to_port))
    {
        return false;
    }

    NodeMask output_nodes =
        from.tile->getOutputPinNodes(from.cell_ref->type, from_port, from.pos);
    NodeMask input_nodes =
        to.tile->getPinNodes(to.cell_ref->type, to_port, to.pos);
    if (output_nodes == NodeMask{})
    {
        return false;
    }

    int output_node = output_nodes.firstSetBit();
    if (sourceLocalOwnedByDifferentEndpoint(*from.tile, output_node, from,
                                            from_port, net))
    {
        return false;
    }

    int input_node = -1;
    if (input_nodes == NodeMask{} && from.tile.peer == to.tile.peer)
    {
        // Same-tile packed shapes may expose only the driven output node in the
        // tile map.
        input_nodes = NodeMask{0, 1} << output_node;
    }

    if (input_nodes == NodeMask{})
    {
        return false;
    }

    bool input_ok = input_nodes.for_each_set_bit(
        [&](int local)
        {
            if (to.tile->isPinNodeLeased(local))
            {
                return false;
            }

            input_node = local;
            return true;
        });
    if (!input_ok || input_node < 0 || !to.tile->leasePinNode(input_node))
    {
        return false;
    }

    wire.clear();
    Wire source;
    source.from = from.tile->coord;
    source.to = from.tile->coord;
    source.local = output_node;
    fillTilePinEndpoint(source, from, from_port, fpga::TILE_PIN_OUTPUT);
    wire.push_back(source);

    Wire sink;
    sink.from = to.tile->coord;
    sink.to = to.tile->coord;
    sink.local = input_node;
    fillTilePinEndpoint(sink, to, to_port, fpga::TILE_PIN_INPUT);
    wire.push_back(sink);
    return true;
}

// Remove route fragments and release the corresponding physical leases.
// Called by RouteDesign::routeFanoutConnection() and rotateFanoutBranch().
void releaseRouteFragments(std::vector<Wire> &route)
{
    std::vector<Wire> removed = route;
    route.clear();
    fpga::releaseRouteLeases(removed);
}

} // namespace

// Atomically lease an already-materialized route for backward source routing
// or forward destination relocation, reporting the failed fragment if
// requested.

namespace pnr::route_detail
{

// Continue a retained prefix from its open endpoint toward the requested sink.
// Called by RouteDesign::routeFanoutConnection() and RouteDesign::routeNetTaskImpl().
bool extendPartialRoute(
    std::vector<Wire> &route, rtl::Inst &to, const std::string &to_port,
    int iteration_limit, bool &complete,
    RouteDesign::RouteStats *stats, RouteDesign *router,
    rtl::Net *current_net, rtl::Inst *current_source,
    const std::string &current_source_port,
    const std::string &current_route_name,
    bool *root_blocked, bool allow_docking_terminal_preempt,
    RouteSearchStack *search)
{
    complete = false;
    if (root_blocked)
    {
        *root_blocked = false;
    }

    Tile *from_tile = nullptr;
    int from_pos = -1;
    std::string from_dst_wire;
    if (!partialRouteEndpoint(route, from_tile, from_pos, from_dst_wire) ||
        !from_tile)
    {
        return false;
    }

    bool debug_continuation =
        routeDebugMatches("SCALEPNR_DEBUG_FANOUT_NET", current_route_name) ||
        routeDebugMatches("SCALEPNR_DEBUG_ROUTE_NET", current_route_name);
    if (debug_continuation)
    {
        PNR_LOG1(
            "ROUT",
            "forward continuation debug start: net='{}', tail_tile='{}' "
            "coord=({},{}) tail_node={} '{}' tail_wire='{}', route_size={}, "
            "to='{}'/'{}'",
            current_route_name, from_tile->makeName(), from_tile->coord.x,
            from_tile->coord.y, from_pos,
            nodeDebugName(*from_tile, fpga::CB_NODE_DST, from_pos),
            from_dst_wire, route.size(), to.makeName(FULL_NAME_LIMIT), to_port);
    }

    Coord preferred_target{};
    const Coord *preferred_target_ptr = nullptr;
    if (current_source && current_source->tile.peer)
    {
        preferred_target = current_source->tile->coord;
        preferred_target_ptr = &preferred_target;
    }

    std::vector<Tile *> to_route_tiles =
        routeTileCandidates(to, to_port, false, preferred_target_ptr);
    bool any_root_blocked = false;
    if (search)
        search->resume(route, to.tile->coord, to.pos);
    const NodeMask resume_sources = search && !search->levels.empty()
                                        ? search->levels.back().tried_sources
                                        : NodeMask{};
    bool reuse_arrival = !route.back().landing_unrouted;
    if (!reuse_arrival && route.back().shared && current_source &&
        from_tile->cb.dst_busy.nodes.testBit(from_pos))
    {
        // Popping a private Tile detaches this branch's arrival. The trunk
        // can still own the DST reached by the retained shared jump.
        const auto owners = fpga::findNetOwnersByNode(*from_tile, CB_NODE_DST,
                                                       from_pos);
        reuse_arrival = !owners.empty() &&
            std::all_of(owners.begin(), owners.end(), [&](const auto &owner)
            {
                const auto &binding = owner.net->routes[owner.binding_index];
                return rtl::sameRouteSource(current_source, current_source_port,
                                            binding.from, binding.from_port);
            });
    }

    NodeMask all_targets_tried{};
    auto try_continuation_to_target =
        [&](size_t target_index, std::vector<Wire> &continuation,
            bool &attempt_complete, RouteSearchReport &report)
    {
        Tile *to_route_tile = to_route_tiles[target_index];
        NodeMask pin_nodes =
            to_route_tile ? routeTileInputNodes(*to_route_tile, to, to_port)
                          : NodeMask{};
        bool result =
            to_route_tile &&
            route_detail::traceFixedConnection(
                *from_tile, *to_route_tile, from_pos, to, to_port, continuation,
                iteration_limit, true, from_dst_wire, &attempt_complete, stats,
                router, current_net, reuse_arrival,
                current_source, current_source_port,
                current_route_name, pin_nodes, false, &report,
                false, allow_docking_terminal_preempt,
                search && !search->levels.empty() ? &resume_sources : nullptr,
                route);
        all_targets_tried = target_index == 0
                                ? report.root_tried
                                : all_targets_tried & report.root_tried;
        if (debug_continuation)
        {
            PNR_LOG1(
                "ROUT",
                "forward continuation debug result: net='{}', target_index={}, "
                "to_tile='{}' coord=({},{}) pin_nodes={}, result={}, "
                "complete={}, continuation_size={}, root_blocked={}",
                current_route_name, target_index,
                to_route_tile ? to_route_tile->makeName() : std::string{},
                to_route_tile ? to_route_tile->coord.x : -1,
                to_route_tile ? to_route_tile->coord.y : -1, pin_nodes.str(),
                result, attempt_complete, continuation.size(),
                report.firstNodeBlocked());
        }

        return result;
    };

    for (size_t target_index = 0; target_index < to_route_tiles.size();
         ++target_index)
    {
        std::vector<Wire> continuation;
        bool attempt_complete = false;
        RouteSearchReport report;
        if (try_continuation_to_target(target_index, continuation,
                                       attempt_complete, report))
        {
            if (!continuation.empty())
                fpga::leaseRebuiltArrival(route.back(), continuation.front());
            if (attempt_complete)
            {
                route.insert(route.end(), continuation.begin(),
                             continuation.end());
                if (search)
                    search->clear();
                complete = true;
                if (root_blocked)
                {
                    *root_blocked =
                        any_root_blocked || report.firstNodeBlocked();
                }

                return true;
            }

            const size_t old_depth = search ? search->levels.size() : 0;
            route.insert(route.end(), continuation.begin(), continuation.end());
            if (search)
            {
                search->resume(route, to.tile->coord, to.pos);
                for (size_t i = 0; to_route_tiles.size() == 1 && old_depth &&
                                   i < report.tried_levels.size() &&
                                   old_depth - 1 + i < search->levels.size();
                     ++i)
                    search->levels[old_depth - 1 + i].tried_sources |=
                        report.tried_levels[i];
            }

            complete = false;
            if (root_blocked)
            {
                *root_blocked = any_root_blocked || report.firstNodeBlocked();
            }

            return true;
        }

        if (report.firstNodeBlocked())
        {
            any_root_blocked = true;
        }

    }

    if (root_blocked)
    {
        *root_blocked = any_root_blocked;
    }

    if (search && !search->levels.empty())
        search->levels.back().tried_sources |= all_targets_tried;
    return false;
}

// Collect the instance hierarchy for inspecting attached routes.
// Called by collectInstsWithRoutes().
// Each child points to a distinct nested instance hierarchy.
void collectInstsWithRoutes(rtl::Inst &inst, std::vector<rtl::Inst *> &insts)
{
    insts.push_back(&inst);
    for (auto &sub_inst : inst.insts)
    {
        collectInstsWithRoutes(sub_inst, insts);
    }

}

// Find a different driver for this LOCAL in the Tile's live route bindings.
// Called by RouteDesign::driverMoving(), RouteDesign::preemptTakeoff(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeOutTry(), RouteDesign::routePlacedConnection(),
// anyFreeRoutableOutputCandidate(), traceMovingConnection() and tryDirectResourceRoute(),
// with a call in 4.5_prepared_takeoff_local_ownership.cpp.
bool sourceLocalOwnedByDifferentEndpoint(Tile &route_tile, int local,
                                         rtl::Inst &from,
                                         const std::string &from_port,
                                         rtl::Net *net)
{
    if (local < 0 || !from.tile.peer || !from.cell_ref.peer)
    {
        return false;
    }

    const bool debug_endpoint = std::getenv("SCALEPNR_ENDPOINT_DEBUG") != nullptr;
    if (debug_endpoint)
    {
        NodeMask source_nodes = from.tile->getOutputPinNodes(
            from.cell_ref->type, from_port, from.pos);
        PNR_LOG1(
            "ROUT",
            "source conflict check net='{}' route_tile='{}' cb='{}' local={} "
            "source='{}' type='{}' port='{}' pos={} endpoint_nodes={}",
            net ? net->makeName(FULL_NAME_LIMIT) : std::string{},
            route_tile.makeName(),
            route_tile.cb_type ? route_tile.cb_type->name : std::string{},
            local, from.makeName(), from.cell_ref->type, from_port, from.pos,
            source_nodes.str());
    }

    // A prepared Takeoff records its driver in the published output endpoint.
    // The general LOCAL busy mask describes Grounding and relay occupancy.
    const auto conflicts = [&](rtl::NetRouteBinding &binding)
    {
        const auto *route = fpga::routeBindingStorage(binding);
        if (!route || route->empty())
            return false;

        const Wire &existing = route->front();
        const auto &endpoint = existing.endpoint();
        if (existing.type != Wire::WIRE_TILE_PIN ||
            endpoint.pin_dir != fpga::TILE_PIN_OUTPUT ||
            existing.local != local || existing.from != route_tile.coord ||
            samePhysicalSource(binding.from, binding.from_port, &from, from_port) ||
            sameSourceEndpoint(existing, from, from_port, local))
            return false;

        static int source_conflict_logs = 0;
        if (debug_endpoint && source_conflict_logs < 64)
        {
            ++source_conflict_logs;
            PNR_LOG1(
                "ROUT",
                "source local conflict: net='{}', tile='{}' ({},{}), "
                "local={}, new={}/{} pos={} resource=({},{}), existing_net='{}', "
                "existing={}/{} pos={} resource=({},{}), owner='{}'",
                net ? net->makeName(FULL_NAME_LIMIT) : std::string{},
                route_tile.makeName(), route_tile.coord.x, route_tile.coord.y,
                local, from.cell_ref->type, from_port, from.pos,
                from.tile->coord.x, from.tile->coord.y,
                binding.route_name, endpoint.cell_type, endpoint.port,
                existing.pos, endpoint.resource.x, endpoint.resource.y,
                binding.owner->makeName());
        }
        return true;
    };

    if (route_tile.routed_bindings_authoritative)
    {
        return std::ranges::any_of(route_tile.routed_bindings, [&](const auto &ref)
        {
            if (!ref.net)
                return false;
            const size_t index = ref.net->findRouteBindingById(ref.route_id);
            return index < ref.net->routes.size() && conflicts(ref.net->routes[index]);
        });
    }

    // Older callers can register a net without its individual bindings.
    return std::ranges::any_of(route_tile.routedNets, [&](const Ref<rtl::Net> &ref)
    {
        return ref.peer && std::ranges::any_of(ref.peer->routes, conflicts);
    });
}

// Read the net filter used by route-tree diagnostics.
// Called by logMalformedRouteTrees().
std::string routeTreeDebugFilter()
{
    const char *filter = std::getenv("SCALEPNR_ROUTE_TREE_DEBUG_NET");
    return filter ? std::string(filter) : std::string{};
}

// Check the net and its route bindings against the diagnostic filter.
// Called by logMalformedRouteTrees().
// A matching endpoint or route name can occur on any binding of this net.
bool routeTreeDebugMatches(const rtl::Net &net, const std::string &filter)
{
    if (filter.empty())
    {
        return true;
    }

    if (net.name.find(filter) != std::string::npos)
    {
        return true;
    }

    for (const rtl::NetRouteBinding &binding : net.routes)
    {
        if (binding.route_name.find(filter) != std::string::npos)
        {
            return true;
        }

    }

    return false;
}

// Format the list of route owners for a diagnostic record.
// Called by logMalformedRouteTrees().
// Each owner contributes a separate value to the ordered diagnostic text.
std::string routeTreeOwnerList(const std::vector<size_t> &owners)
{
    std::ostringstream out;
    out << '[';
    for (size_t i = 0; i < owners.size(); ++i)
    {
        if (i)
        {
            out << ',';
        }

        out << owners[i];
    }

    out << ']';
    return out.str();
}

// Inspect routed nets and report malformed source trees matching the filter.
// Called by RouteDesign::routeDesign().
void logMalformedRouteTrees(rtl::Design &design)
{
    const std::string filter = routeTreeDebugFilter();
    size_t malformed = 0;
    for (auto &module : design.modules)
    {
        for (auto &net : module.nets)
        {
            // Distributed constants intentionally have independent physical
            // roots per crossbar, so the ordinary single-root tree invariant is
            // inapplicable.
            if (net.distributed_source || net.routes.empty() ||
                !routeTreeDebugMatches(net, filter))
            {
                continue;
            }

            std::unordered_map<std::string, std::vector<size_t>> node_routes;
            std::unordered_map<std::string, std::vector<std::string>> children;
            std::vector<std::vector<std::string>> route_nodes;
            std::vector<size_t> binding_indices;
            bool self_repeat = false;
            bool duplicate_non_root = false;
            bool duplicate_source_takeoff = false;

            for (size_t binding_index = 0; binding_index < net.routes.size();
                 ++binding_index)
            {
                rtl::NetRouteBinding &binding = net.routes[binding_index];
                std::vector<Wire> *route = fpga::routeBindingStorage(binding);
                if (!route || route->empty() || !routeIsComplete(*route))
                {
                    continue;
                }

                std::vector<std::string> nodes = routeTreeNodes(*route);
                if (nodes.empty())
                {
                    continue;
                }

                std::unordered_set<std::string> seen_in_route;
                for (const std::string &node : nodes)
                {
                    if (!seen_in_route.insert(node).second)
                    {
                        self_repeat = true;
                    }

                    node_routes[node].push_back(binding_index);
                }

                for (size_t i = 0; i + 1 < nodes.size(); ++i)
                {
                    auto &outs = children[nodes[i]];
                    if (std::find(outs.begin(), outs.end(), nodes[i + 1]) ==
                        outs.end())
                    {
                        outs.push_back(nodes[i + 1]);
                    }

                }

                binding_indices.push_back(binding_index);
                route_nodes.push_back(std::move(nodes));
            }

            if (route_nodes.size() < 2 && !self_repeat)
            {
                continue;
            }

            std::string root = route_nodes.empty() || route_nodes[0].empty()
                                   ? std::string{}
                                   : route_nodes[0][0];
            for (const auto &[node, owners] : node_routes)
            {
                if (node != root && owners.size() > 1)
                {
                    duplicate_non_root = true;
                    break;
                }

            }

            if (!root.empty())
            {
                auto child_it = children.find(root);
                duplicate_source_takeoff =
                    child_it != children.end() && child_it->second.size() > 1;
            }

            if (!self_repeat && !duplicate_non_root &&
                !duplicate_source_takeoff)
            {
                continue;
            }

            ++malformed;
            PNR_LOG1("ROUT",
                     "routeTree malformed: net='{}', routes={}, root='{}', "
                     "self_repeat={}, duplicate_non_root={}, "
                     "duplicate_source_takeoff={}",
                     net.makeName(FULL_NAME_LIMIT), route_nodes.size(), root,
                     self_repeat, duplicate_non_root, duplicate_source_takeoff);
            for (size_t i = 0; i < route_nodes.size(); ++i)
            {
                rtl::NetRouteBinding &binding = net.routes[binding_indices[i]];
                PNR_LOG1(
                    "ROUT",
                    "routeTree route: net='{}', binding={}, route_name='{}', "
                    "from='{}' port='{}', to='{}' port='{}', nodes={}, "
                    "owner='{}', route_index={}",
                    net.makeName(FULL_NAME_LIMIT), binding_indices[i],
                    binding.route_name,
                    binding.from ? binding.from->makeName(FULL_NAME_LIMIT)
                                 : std::string{},
                    binding.from_port,
                    binding.to ? binding.to->makeName(FULL_NAME_LIMIT)
                               : std::string{},
                    binding.to_port, route_nodes[i].size(),
                    binding.owner ? binding.owner->makeName(FULL_NAME_LIMIT)
                                  : std::string{},
                    binding.route_index);
                if (route_nodes[i].size() >= 2)
                {
                    PNR_LOG1("ROUT",
                             "routeTree route ends: binding={}, first='{}', "
                             "second='{}', "
                             "last='{}'",
                             binding_indices[i], route_nodes[i][0],
                             route_nodes[i][1], route_nodes[i].back());
                }

            }

            for (const auto &[node, owners] : node_routes)
            {
                if (node == root || owners.size() <= 1)
                {
                    continue;
                }

                PNR_LOG1("ROUT",
                         "routeTree duplicate node: net='{}', node='{}', "
                         "bindings={}",
                         net.makeName(FULL_NAME_LIMIT), node,
                         routeTreeOwnerList(owners));
            }

            if (!root.empty())
            {
                auto child_it = children.find(root);
                if (child_it != children.end() && child_it->second.size() > 1)
                {
                    PNR_LOG1("ROUT",
                             "routeTree source takeoff: net='{}', root='{}', "
                             "children={}",
                             net.makeName(FULL_NAME_LIMIT), root,
                             child_it->second.size());
                    for (const std::string &child : child_it->second)
                    {
                        PNR_LOG1("ROUT",
                                 "routeTree source child: net='{}', root='{}', "
                                 "child='{}'",
                                 net.makeName(FULL_NAME_LIMIT), root, child);
                    }

                }

            }

        }

    }

    if (malformed || !filter.empty())
    {
        PNR_LOG1("ROUT", "routeTree diagnostics: malformed={}, filter='{}'",
                 malformed, filter);
    }

}

using LocalRouteNode = pnr::DockingLocalNode;

// Find one path inside a route tile from any declared distributed source to a requested local endpoint.
// Called by RouteDesign::routeDistributedLocalTask().
//
// Connectivity and occupancy are numeric masks only.
std::vector<LocalRouteNode> findDistributedLocalPath(
    Tile &tile, int target_local, rtl::Net &net, const NodeMask &root_nodes,
    size_t *root_count = nullptr,
    size_t *visited_count = nullptr)
{
    return pnr::searchDockingLocalPath(
        tile, target_local, root_nodes,
        [&](const LocalRouteNode &node)
        {
            return distributedLocalNodeAvailable(tile, node, net);
        },
        root_count, visited_count);
}

} // namespace

// Retain a bounded unleased physical attempt for terminal visualization.
// Called by RouteDesign::driverMoving() and RouteDesign::tryCompleteMovingSourcePrefix().
//
// A newer attempt for the same route replaces its predecessor.
void RouteDesign::rememberFailureVisualizationPath(RouteTask task,
                                                   std::vector<Wire> route)
{
    if (route.empty())
    {
        return;
    }

    constexpr size_t diagnostic_path_limit = 128;
    std::erase_if(failure_visualization_paths,
                  [&](const FailureVisualizationPath &path)
                  { return sameVisualizationRouteTask(path.task, task); });
    if (failure_visualization_paths.size() >= diagnostic_path_limit)
    {
        failure_visualization_paths.erase(failure_visualization_paths.begin());
    }

    failure_visualization_paths.push_back(
        FailureVisualizationPath{std::move(task), std::move(route)});
}

// Connect placed driver and sink ports through dedicated resources or the routing fabric.
// Called by RouteDesign::routeNetTaskImpl().
bool RouteDesign::routePlacedConnection(
    rtl::Inst &from, const std::string &from_port, rtl::Inst &to,
    const std::string &to_port, std::vector<Wire> &wire, bool &complete,
    size_t attempt, rtl::Net *net, const std::string &route_name)
{
    //    PNR_ASSERT(!from.tile.peer, "RouteDesign::tryOut, inst '%s' tile is
    //    not assigned", from.makeName()) PNR_ASSERT(!to.tile.peer,
    //    "RouteDesign::tryOut, inst '%s' tile is not assigned", to.makeName())
    complete = true;
    // Caller sets the bounded suffix depth before entering this route attempt.
    std::string trace_net =
        !route_name.empty()
            ? route_name
            : (net ? net->makeName(FULL_NAME_LIMIT) : std::string{});
    size_t searches_before = route_stats.route_searches;
    if (!from.tile.peer || !to.tile.peer)
    {
        complete = false;
        PNR_LOG1("ROUT",
                 "routePlacedConnection missing placement: net='{}', "
                 "from='{}' type='{}' "
                 "port='{}' placed={}, to='{}' type='{}' port='{}' placed={}",
                 trace_net, from.makeName(FULL_NAME_LIMIT),
                 from.cell_ref.peer ? from.cell_ref->type : std::string{},
                 from_port, from.tile.peer != nullptr,
                 to.makeName(FULL_NAME_LIMIT),
                 to.cell_ref.peer ? to.cell_ref->type : std::string{}, to_port,
                 to.tile.peer != nullptr);
        return false;
    }

    bool trace_route_net =
        routeDebugMatches("SCALEPNR_ROUTE_NET_TRACE", trace_net);
    auto candidates_start = std::chrono::steady_clock::now();
    Coord to_coord = to.tile->coord;
    Coord from_coord = from.tile->coord;
    std::vector<Tile *> from_route_tiles =
        routeTileCandidates(from, from_port, true, &to_coord);
    std::vector<Tile *> to_route_tiles =
        routeTileCandidates(to, to_port, false, &from_coord);
    route_stats.task_candidate_ns += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - candidates_start)
            .count());
    if (trace_route_net)
    {
        PNR_LOG1("ROUT",
                 "routePlacedConnection trace start: net='{}', "
                 "from='{}'/'{}' to='{}'/'{}', "
                 "from_tiles={}, to_tiles={}, attempt={}",
                 trace_net, from.makeName(FULL_NAME_LIMIT), from_port,
                 to.makeName(FULL_NAME_LIMIT), to_port, from_route_tiles.size(),
                 to_route_tiles.size(), attempt);
    }

    NodeMask output_nodes =
        from.tile->getOutputPinNodes(from.cell_ref->type, from_port, from.pos);
    if (from.tile.peer == to.tile.peer)
    {
        // Packed same-tile resources should be connected locally before trying
        // global routing.
        auto direct_start = std::chrono::steady_clock::now();
        if (tryDirectResourceRoute(from, from_port, to, to_port, wire, net))
        {
            route_stats.task_direct_ns += static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - direct_start)
                    .count());
            complete = true;
            return true;
        }

        route_stats.task_direct_ns += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - direct_start)
                .count());
    }

    auto check_output_local =
        [&](Tile &route_tile, int local, bool assert_on_invalid)
    {
        if (isRoutableOutputLocal(route_tile, local))
        {
            return true;
        }

        if (assert_on_invalid)
        {
            const std::string *name =
                route_tile.cb_type
                    ? route_tile.cb_type->nodeName(fpga::CB_NODE_LOCAL, local)
                    : nullptr;
            PNR_ASSERT(false,
                       "routePlacedConnection tried to start net '{}' from "
                       "non-endpoint or "
                       "non-routable "
                       "output local node {}{}{} in tile '{}' at ({},{}); "
                       "route starts must "
                       "use the mapped local output node for that source port",
                       net ? net->makeName() : std::string{}, local,
                       name ? " '" : "", name ? *name + "'" : std::string{},
                       route_tile.makeName(), route_tile.coord.x,
                       route_tile.coord.y);
        }

        return false;
    };

    auto try_output_nodes = [&](NodeMask nodes, bool assert_on_invalid)
    {
        for (Tile *from_route_tile : from_route_tiles)
        {
            if (!from_route_tile)
            {
                continue;
            }

            auto endpoint_start = std::chrono::steady_clock::now();
            NodeMask route_nodes =
                routeTileEndpointNodes(*from_route_tile, from, from_port, true);
            bool same_coord = from.tile->coord.x == from_route_tile->coord.x &&
                              from.tile->coord.y == from_route_tile->coord.y;
            if (route_nodes == NodeMask{} && same_coord &&
                supportsOutputLocalNodes(*from_route_tile, nodes))
            {
                route_nodes = nodes;
            }

            route_stats.task_endpoint_ns += static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - endpoint_start)
                    .count());
            bool routed = route_nodes.for_each_set_bit(
                [&](int local)
                {
                    for (Tile *to_route_tile : to_route_tiles)
                    {
                        wire.clear();
                        bool attempt_complete = false;
                        if (!to_route_tile ||
                            !check_output_local(*from_route_tile, local,
                                                assert_on_invalid))
                        {
                            continue;
                        }

                        if (sourceLocalOwnedByDifferentEndpoint(
                                *from_route_tile, local, from, from_port, net))
                        {
                            continue;
                        }

                        auto input_endpoint_start =
                            std::chrono::steady_clock::now();
                        NodeMask pin_nodes =
                            routeTileInputNodes(*to_route_tile, to, to_port);
                        route_stats.task_endpoint_ns += static_cast<uint64_t>(
                            std::chrono::duration_cast<
                                std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now() -
                                input_endpoint_start)
                                .count());
                        if (trace_route_net)
                        {
                            PNR_LOG1("ROUT",
                                     "routePlacedConnection trace try: net='{}', "
                                     "from_tile=({},{}) "
                                     "local={}, to_tile=({},{}) pin_nodes={}, "
                                     "depth_limit={}",
                                     trace_net, from_route_tile->coord.x,
                                     from_route_tile->coord.y, local,
                                     to_route_tile->coord.x,
                                     to_route_tile->coord.y,
                                     maskString(pin_nodes), iteration_limit);
                        }

                        auto trace_start =
                            std::chrono::steady_clock::now();
                        bool allow_preempt =
                            route_preemption_enabled &&
                            pnr::movingRouteMayPreempt(
                                moving_stage, moving_focus_inst != nullptr,
                                moving_trunks_stage);
                        bool candidate_routed =
                            route_detail::traceFixedConnection(
                            *from_route_tile, *to_route_tile, local, to,
                            to_port, wire, iteration_limit, false, {},
                            &attempt_complete, &route_stats, this, net, false,
                            &from, from_port, trace_net, pin_nodes, false,
                            nullptr, allow_preempt, allow_preempt);
                        route_stats.task_best_first_ns += static_cast<uint64_t>(
                            std::chrono::duration_cast<
                                std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now() -
                                trace_start)
                                .count());
                        if (trace_route_net)
                        {
                            PNR_LOG1("ROUT",
                                     "routePlacedConnection trace result: net='{}', "
                                     "routed={}, complete={}, "
                                     "wire_size={}, depth_limit={}",
                                     trace_net, candidate_routed,
                                     attempt_complete, wire.size(),
                                     iteration_limit);
                        }

                        if (candidate_routed)
                        {
                            prependSourceEndpoint(wire, from, from_port);
                            complete = attempt_complete;
                            return true;
                        }

                    }

                    return false;
                });
            if (routed)
            {
                return true;
            }

        }

        return false;
    };

    bool routed = try_output_nodes(output_nodes, false);
    if (!routed && !anyRoutableOutputCandidate(from_route_tiles, from,
                                               from_port, output_nodes))
    {
        routed =
            tryDirectResourceRoute(from, from_port, to, to_port, wire, net);
        if (routed)
        {
            complete = true;
        }

    }

    if (!routed && route_stats.route_searches == searches_before)
    {
        NodeMask input_nodes =
            to.tile.peer
                ? to.tile->getPinNodes(to.cell_ref->type, to_port, to.pos)
                : NodeMask{};
        if (trace_route_net ||
            envFlagEnabled("SCALEPNR_ROUTE_NO_SEARCH_DETAIL"))
        {
            PNR_LOG1(
                "ROUT",
                "routePlacedConnection no-search failure: net='{}', "
                "from='{}' type='{}' "
                "port='{}' tile=({},{})/{} output_nodes={}, "
                "from_route_tiles={}, "
                "to='{}' type='{}' port='{}' tile=({},{})/{} input_nodes={}, "
                "to_route_tiles={}, attempt={}",
                net ? net->makeName(FULL_NAME_LIMIT) : std::string{},
                from.makeName(FULL_NAME_LIMIT), from.cell_ref->type, from_port,
                from.tile.peer ? from.tile->coord.x : -1,
                from.tile.peer ? from.tile->coord.y : -1, from.pos,
                maskString(output_nodes), from_route_tiles.size(),
                to.makeName(FULL_NAME_LIMIT), to.cell_ref->type, to_port,
                to.tile.peer ? to.tile->coord.x : -1,
                to.tile.peer ? to.tile->coord.y : -1, to.pos,
                maskString(input_nodes), to_route_tiles.size(), attempt);
        }

    }

    return routed;
}

namespace pnr::route_detail
{
// One outer task invocation is a diagnostic work cycle; nested input proofs
// retain their own net identity in the trace without consuming another cycle.
// Used by ordinary routing, Fanouts, Moving, and blocking route repair.

TaskCongestionDiagnostic::TaskCongestionDiagnostic(RouteDesign &router,
                         const RouteDesign::RouteTask &task,
                         const char *operation,
                         bool sample_source_input)
    : router(router), task(task), operation(operation), previous(current),
      counted(router.watchdog_diagnostics.beginAttempt()),
      history(task.net, operation, task.net_name),
      timing(operation, task.net_name),
      sampled_source_input(sample_source_input)
{
    parent_attempt = router.active_failure_attempt;
    attempt = ++router.failure_attempt_sequence;
    router.active_failure_attempt = attempt;
    record_attempt = router.moving_stage || router.moving_trunks_stage ||
                     router.moving_focus_inst;
    started = std::chrono::steady_clock::now();
    cpu_started = std::clock();
    searches_before = router.route_stats.route_searches;
    pops_before = router.route_stats.search_pops;
    cuts_before = router.route_stats.preempt_success;
    engine_expansions_before = routeSearchCounts();
    if (record_attempt)
        router.rememberFailureDecision(
            std::format("BEGIN parent={} operation=\"{}\" net=\"{}\"",
                        parent_attempt, operation, task.net_name));
    current = this;
    RouteSearchBudget::report_active_task = reportActiveTasks;
    refresh();
}
// Record the attempt identity, CPU time and live engine counters at entry.
// Called by sinkMoving(), driverMoving(), repairCutRoute(), routeDistributedLocalTask(), routeFanoutConnection() and routeNetTaskImpl().

void TaskCongestionDiagnostic::refresh()
{
    const bool automatic = router.route_stage_deadline_enabled &&
                           router.route_deadline_diagnostics &&
                           std::chrono::steady_clock::now() < router.route_stage_deadline;
    const bool near_timeout = sourceTimeoutTraceEnabled(router);
    if (trace || (!automatic && !near_timeout && !sampled_source_input &&
                  !RouteCongestionTrace::matches(task.net_name)))
        return;
    if (!automatic && !near_timeout && !sampled_source_input &&
        envFlagEnabled("SCALEPNR_CONGESTION_FORWARD_ONLY") &&
        std::string_view(operation) != "Moving forward placement")
        return;
    std::vector<rtl::Net *> nets;
    if (router.tech)
    {
        for (rtl::Module &module : router.tech->design.modules)
            for (rtl::Net &net : module.nets)
                nets.push_back(&net);
    }

    for (const auto &[source, source_nets] : router.source_route_nets)
        nets.insert(nets.end(), source_nets.begin(), source_nets.end());
    if (task.net)
        nets.push_back(task.net);
    std::vector<rtl::Inst *> occupants;
    if (router.tech)
        collectInstsForDump(router.tech->design.top, occupants);
    trace = std::make_unique<RouteCongestionTrace>(
        task.net_name,
        router.route_progress_stage_name.empty()
            ? operation
            : router.route_progress_stage_name,
        std::move(nets),
        automatic || near_timeout || sampled_source_input ? &std::cout
                                                          : nullptr,
        std::move(occupants), router.route_deadline_diagnostics);
    timeout_trace = near_timeout;
    trace->stream()
        << "DIAGNOSTIC deadline_window="
        << router.route_deadline_diagnostics << " watchdog_detected="
        << router.watchdog_diagnostics.watchdog_detected
        << " near_source_timeout=" << near_timeout
        << " sampled_source_input=" << sampled_source_input
        << " deadline_remaining_us="
        << std::chrono::duration_cast<std::chrono::microseconds>(
               router.route_stage_deadline -
               std::chrono::steady_clock::now())
               .count()
        << " watchdog_attempts="
        << router.watchdog_diagnostics.watchdog_attempts
        << " full_cycle=" << counted << " operation=" << operation << '\n';
    trace->stream()
        << "TASK retry=" << task.attempt
        << " branch_retry=" << task.fanout_branch_attempt
        << " branch_offset=" << task.fanout_branch_offset << " driver="
        << std::quoted(task.from ? task.from->makeName(FULL_NAME_LIMIT)
                                 : "")
        << " port=" << std::quoted(task.from_port) << " sink="
        << std::quoted(task.to ? task.to->makeName(FULL_NAME_LIMIT) : "")
        << " port=" << std::quoted(task.to_port) << '\n';
    if (near_timeout || sampled_source_input)
        definition();
    state("BEFORE");
    // Placement and routing can use different Tiles. Capture both even if
    // the active search never reaches either endpoint during this window.
    if (router.route_deadline_diagnostics)
    {
        for (bool output : {true, false})
        {
            auto *inst = output ? task.from : task.to;
            if (!inst || !inst->tile.peer)
                continue;
            Tile *resource = inst->tile.peer;
            trace->blocked(*resource, "deadline_endpoint", {});
            const auto reason = output ? "deadline_takeoff_crossbar"
                                       : "deadline_grounding_crossbar";
            Tile *canonical = Device::current().routeTile(*resource);
            if (canonical && canonical != resource)
                trace->blocked(*canonical, reason, {});
            const auto &port = output ? task.from_port : task.to_port;
            for (Tile *candidate : routeTileCandidates(*inst, port, output))
                if (candidate != resource && candidate != canonical)
                    trace->blocked(*candidate, reason, {});
        }
    }

}
// Start the selected congestion trace and capture the physical endpoints of a deadline attempt.
// Called by RouteDesign::routeStageSearchCancelled() and TaskCongestionDiagnostic::TaskCongestionDiagnostic().

// Test whether source-input diagnostics are active for this attempt.
// No in-tree callers.
bool TaskCongestionDiagnostic::tracingSourceInput() const
{
    return trace && (timeout_trace || sampled_source_input);
}

// Convert a task's process CPU clock readings to milliseconds.
// Called by TaskCongestionDiagnostic::reportActiveTasks() and its destructor.
static double attemptCpuMilliseconds(std::clock_t start, std::clock_t finish)
{
    if (start == std::clock_t(-1) || finish == std::clock_t(-1))
        return -1.0;
    return (static_cast<double>(finish) - start) * 1000.0 / CLOCKS_PER_SEC;
}

void TaskCongestionDiagnostic::reportActiveTasks(std::string_view event)
{
    if (!current)
        PNR_LOG("ROUT", "{}_TASK active=false\n", event);

    const auto now = std::chrono::steady_clock::now();
    const auto cpu_now = std::clock();
    const auto engine_expansions = routeSearchCounts();
    for (auto *scope = current; scope; scope = scope->previous)
    {
        const auto &task = scope->task;
        const auto *route = findBoundRoute(task.net, task.from, task.to,
                                           task.from_port, task.to_port,
                                           task.net_name);
        const bool has_fragments = route && !route->empty();
        auto summary = std::format(
                "{}_TASK attempt={} parent={} operation='{}' net='{}' "
                "elapsed_ms={} process_cpu_ms={:.1f} from='{}'/'{}' to='{}'/'{}' fragments={} "
                "landing={} complete={} searches={} pops={} cuts={}",
                event, scope->attempt, scope->parent_attempt, scope->operation,
                task.net_name,
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    now - scope->started).count(),
                attemptCpuMilliseconds(scope->cpu_started, cpu_now),
                instNameForDump(task.from), task.from_port,
                instNameForDump(task.to), task.to_port,
                route ? route->size() : 0,
                has_fragments ? coordForDump(route->back().to) : "none",
                has_fragments && routeIsComplete(*route),
                scope->router.route_stats.route_searches - scope->searches_before,
                scope->router.route_stats.search_pops - scope->pops_before,
                scope->router.route_stats.preempt_success - scope->cuts_before);
        for (size_t i = 0; i < engine_expansions.size(); ++i)
            summary += std::format(" {}_expanded={}", route_search_engine_names[i],
                                   engine_expansions[i] - scope->engine_expansions_before[i]);
        PNR_LOG("ROUT", "{}\n", summary);
        scope->router.rememberFailureDecision(std::move(summary));
    }

}
// Record the active connection's CPU time and search expansions before unwinding.
// Called by RouteDesign::routeStageSearchCancelled() and BlockingRouteRepair's net budget reporter.
// Each nested connection has its own starting clock and independent deltas for each engine.

// Record the completed task's CPU time, close its trace and hand watchdog accounting to its repair scope.
// Called on scope exit in RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::repairCutRoute(), RouteDesign::routeDistributedLocalTask(),
// RouteDesign::routeFanoutConnection() and RouteDesign::routeNetTaskImpl().
//
// Used when TaskCongestionDiagnostic leaves scope in routing and Moving.
TaskCongestionDiagnostic::~TaskCongestionDiagnostic()
{
    if (record_attempt)
        router.rememberFailureDecision(std::format(
            "END parent={} operation=\"{}\" net=\"{}\" elapsed_ms={} "
            "process_cpu_ms={:.1f} searches={} pops={} cuts={} stage_failed={}",
            parent_attempt, operation, task.net_name,
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - started)
                .count(),
            attemptCpuMilliseconds(cpu_started, std::clock()),
            router.route_stats.route_searches - searches_before,
            router.route_stats.search_pops - pops_before,
            router.route_stats.preempt_success - cuts_before,
            router.route_stage_failed));
    router.active_failure_attempt = parent_attempt;
    if (trace)
        state("AFTER");
    if (router.watchdog_diagnostics.depth == 1 && router.active_route_repair)
    {
        router.active_route_repair->watchdog_attempt = counted;
    }

    else
        router.finishWatchdogAttempt(task, counted);

    current = previous;
    if (!current)
        RouteSearchBudget::report_active_task = nullptr;
}

// Write the net and endpoints that define the current diagnostic task.
// Called by TaskCongestionDiagnostic::refresh().
void TaskCongestionDiagnostic::definition()
{
    auto &out = trace->stream();
    out << "TASK_DEFINITION net="
        << std::quoted(task.net ? task.net->name : "")
        << " net_distributed=" << (task.net && task.net->distributed_source)
        << " source_key="
        << std::quoted(sourceRouteKey(task.from, task.from_port)) << '\n';
    for (bool output : {true, false})
    {
        rtl::Inst *inst = output ? task.from : task.to;
        const std::string &port = output ? task.from_port : task.to_port;
        if (!inst || !inst->cell_ref.peer)
            continue;
        out << "TASK_ENDPOINT output=" << output
            << " inst=" << std::quoted(instNameForDump(inst))
            << " type=" << std::quoted(instTypeForDump(inst))
            << " port=" << std::quoted(port) << " resource="
            << (inst->tile.peer ? coordForDump(inst->tile->coord) : "none")
            << " pos=" << inst->pos << " fixed=" << inst->outline.fixed
            << " pending=" << inst->pnr_pending
            << " completed=" << inst->pnr_completed << '\n';
        dumpRouteTileCandidates(out, inst, port, output);
        for (rtl::Conn &conn : inst->conns)
        {
            if (!conn.port_ref.peer)
                continue;
            rtl::Conn *driver = conn.port_ref->type == rtl::Port::PORT_IN
                                    ? conn.follow()
                                    : nullptr;
            out << "TASK_CONN inst=" << std::quoted(instNameForDump(inst))
                << " port=" << std::quoted(conn.port_ref->makeName())
                << " designator=" << conn.port_ref->designator
                << " input=" << (conn.port_ref->type == rtl::Port::PORT_IN)
                << " clocked="
                << (router.tech &&
                    router.tech->check_clocked(inst->cell_ref->type,
                                               conn.port_ref->name))
                << " driver="
                << std::quoted(
                       driver ? instNameForDump(driver->inst_ref.peer) : "")
                << " driver_port="
                << std::quoted(driver && driver->port_ref.peer
                                   ? driver->port_ref->makeName()
                                   : "");
            if (!output && conn.port_ref->makeName() == task.to_port)
            {
                const auto physical =
                    routeSourceEndpoint(task.from, task.from_port);
                out << " task_driver_matches="
                    << (driver && driver->port_ref.peer &&
                        samePhysicalSource(driver->inst_ref.peer,
                                           driver->port_ref->makeName(),
                                           task.from, task.from_port))
                    << " task_net_matches="
                    << (findNetByDesignator(
                            *inst, conn.port_ref->designator) == task.net)
                    << " canonical_driver="
                    << std::quoted(instNameForDump(physical.first))
                    << " canonical_port=" << std::quoted(physical.second);
            }

            out << '\n';
        }

        if (inst->tile.peer)
        {
            auto &resource = static_cast<Referable<Tile> &>(*inst->tile);
            out << "RESOURCE_CONTENTS coord="
                << coordForDump(resource.coord)
                << " instance_coordinates=probe_state "
                   "element_masks=live_packing\n";
            for (auto *peer : resource.getPeers())
            {
                rtl::Inst *occupant =
                    peer ? instFromTileRef(peer) : nullptr;
                if (occupant)
                    out << "RESOURCE_CELL inst="
                        << std::quoted(instNameForDump(occupant))
                        << " type="
                        << std::quoted(instTypeForDump(occupant))
                        << " pos=" << occupant->pos
                        << " fixed=" << occupant->outline.fixed << '\n';
            }

            for (int type = 0; type < fpga::ELEMENT_TYPE_COUNT; ++type)
                out << "RESOURCE_ELEMENT type="
                    << fpga::elementTypeName(
                           static_cast<fpga::ElementType>(type))
                    << " positions=" << resource.elements_pos[type]
                    << " free=" << resource.elements_free[type] << '\n';
        }

    }

}

// Record the state of this task's bound route at the requested phase.
// Called by TaskCongestionDiagnostic::refresh() and TaskCongestionDiagnostic::~TaskCongestionDiagnostic().
// Each fragment carries a different index, type and physical position to report.
void TaskCongestionDiagnostic::state(const char *phase)
{
    const auto *route =
        findBoundRoute(task.net, task.from, task.to, task.from_port,
                       task.to_port, task.net_name);
    auto &out = trace->stream();
    out << phase << " complete=" << (route && routeIsComplete(*route))
        << " fragments=" << (route ? route->size() : 0)
        << " retry=" << task.attempt
        << " branch_retry=" << task.fanout_branch_attempt
        << " branch_offset=" << task.fanout_branch_offset << '\n';
    if (route)
        for (size_t i = 0; i < route->size(); ++i)
        {
            const auto &w = (*route)[i];
            out << "PATH fragment=" << i << " type=" << w.type << " from=("
                << w.from.x << ',' << w.from.y << ") to=(" << w.to.x << ','
                << w.to.y << ") local=" << w.local << " src=" << w.jump
                << " dst=" << w.dst << " joint=" << w.joint
                << " joint2=" << w.joint2 << " shared=" << w.shared
                << " owns_dst=" << w.owns_dst
                << " owns_landing=" << w.owns_landing << '\n';
        }

}

} // namespace

// Prepare physical passthrough endpoints and move every affected source-tree binding and queued task together, preserving one Generic seed for rerouting.
// Called by RouteDesign::collectMovingSeedSources(), RouteDesign::collectMovingSourceTasks(),
// RouteDesign::moveInputSources(), RouteDesign::sinkMoving(), RouteDesign::moveUnfinishedTrunk(),
// RouteDesign::driverMoving(), RouteDesign::movingInputTasks(),
// RouteDesign::movingSourceTrunksComplete(), RouteDesign::normalizeMovingQueue(),
// RouteDesign::performMovingRelocation(), RouteDesign::prepareRouteTaskEndpoints(),
// RouteDesign::repairCutRoute(), RouteDesign::retireCompletedMovingTasks(), RouteDesign::routeDesign(),
// RouteDesign::routeNetTaskImpl(), RouteDesign::routeTaskBatch() and RouteDesign::routeTaskOrFail(), with calls
// in moving_completed_retirement.cpp.
bool RouteDesign::canonicalizeRouteTaskSource(RouteTask &task)
{
    std::pair<rtl::Inst *, std::string> endpoint{task.from, task.from_port};
    bool changed = pnr::resolveSourceRetarget(
        endpoint, source_endpoint_retargets, [](const auto &value)
        { return sourceRouteKey(value.first, value.second); });
    if (changed)
    {
        task.from = endpoint.first;
        task.from_port = endpoint.second;
    }

    return changed;
}

// Resolve the task's physical endpoints and prepare any required passthrough.
// Called by RouteDesign::prepareFanoutBatchTask() and RouteDesign::routeNetTaskImpl().
bool RouteDesign::prepareRouteTaskEndpoints(RouteTask &task,
                                            bool allow_new_source_passthrough)
{
    canonicalizeRouteTaskSource(task);
    const bool preserve_generic_seed =
        allow_new_source_passthrough && !task.fanout;
    rtl::Inst *original_from = task.from;
    rtl::Inst *original_to = task.to;
    rtl::Net *original_net = task.net;
    std::string original_from_port = task.from_port;
    std::string original_to_port = task.to_port;
    bool changed = fpga::preparePassthroughRouteEndpoints(
        task.from, task.from_port, task.to, task.to_port, task.net,
        allow_new_source_passthrough);
    bool source_changed =
        original_from != task.from || original_from_port != task.from_port;
    if (source_changed && original_from && original_net && task.from)
    {
        std::vector<RouteTask> requeued;
        unrouteSourceTree(*original_net, original_from, original_from_port,
                          &requeued, false);

        const std::string original_source_key =
            sourceRouteKey(original_from, original_from_port);
        const std::string replacement_source_key =
            sourceRouteKey(task.from, task.from_port);
        std::vector<rtl::Net *> affected_nets;
        auto indexed = source_route_nets.find(original_source_key);
        if (indexed != source_route_nets.end())
        {
            affected_nets = std::move(indexed->second);
            source_route_nets.erase(indexed);
        }

        if (std::find(affected_nets.begin(), affected_nets.end(),
                      original_net) == affected_nets.end())
        {
            affected_nets.push_back(original_net);
        }

        std::vector<rtl::Net *> &replacement_nets =
            source_route_nets[replacement_source_key];
        for (rtl::Net *affected_net : affected_nets)
        {
            if (!affected_net)
            {
                continue;
            }

            fpga::retargetNetRouteSourceBindings(*affected_net, original_from,
                                                 original_from_port, task.from,
                                                 task.from_port);
            if (std::find(replacement_nets.begin(), replacement_nets.end(),
                          affected_net) == replacement_nets.end())
            {
                replacement_nets.push_back(affected_net);
            }

        }

        source_endpoint_retargets[original_source_key] =
            std::pair<rtl::Inst *, std::string>{task.from, task.from_port};

        auto retarget_task_source = [&](RouteTask &queued)
        {
            if (queued.from == original_from &&
                queued.from_port == original_from_port)
            {
                queued.from = task.from;
                queued.from_port = task.from_port;
                queued.endpoints_prepared = false;
            }

        };

        bool current_requeued = false;
        bool requeued_has_generic = false;
        for (RouteTask &requeued_task : requeued)
        {
            retarget_task_source(requeued_task);
            requeued_has_generic =
                requeued_has_generic || !requeued_task.fanout;
            if (requeued_task.net_name == task.net_name &&
                requeued_task.to == original_to &&
                requeued_task.to_port == original_to_port)
            {
                task.fanout = pnr::retargetedCurrentTaskIsFanout(
                    preserve_generic_seed, true, requeued_task.fanout,
                    requeued_has_generic);
                current_requeued = true;
                continue;
            }

            requeued_task.fanout = pnr::retargetedSiblingTaskIsFanout(
                preserve_generic_seed, requeued_task.fanout);
            if (!routeWasCut(requeued_task))
                enqueueRouteTask(requeued_task, pending_route_todo);
        }

        if (!current_requeued)
        {
            task.fanout = pnr::retargetedCurrentTaskIsFanout(
                preserve_generic_seed, false, false, requeued_has_generic);
        }

    }

    if (task.to)
    {
        for (rtl::Conn &conn : task.to->conns)
        {
            if (!conn.port_ref.peer ||
                conn.port_ref->makeName() != task.to_port)
            {
                continue;
            }

            rtl::Net *current_net =
                findNetByDesignator(*task.to, conn.port_ref->designator);
            if (current_net)
            {
                task.net = current_net;
            }

            break;
        }

    }

    bool identity_changed =
        original_from != task.from || original_to != task.to ||
        original_from_port != task.from_port ||
        original_to_port != task.to_port || original_net != task.net;
    if (identity_changed && original_net && task.net)
    {
        fpga::retargetNetRouteBindings(
            *original_net, *task.net,
            source_changed ? task.from : original_from, original_to,
            source_changed ? task.from_port : original_from_port,
            original_to_port, task.from, task.to, task.from_port, task.to_port,
            task.net_name);
    }

    return changed || identity_changed;
}

// Route one task whose source is a database-declared local capability.
// Called by RouteDesign::routeConstantTasksImmediately() and RouteDesign::routeNetTaskImpl(), with calls in
// 10.1_const_competing_local_paths.cpp, 8.1_moving_source_find_place_preemption.cpp,
// 8.3_moving_trunks_move_grounding_preemption.cpp, 9.1_const_repair_during_preemption.cpp,
// grounding_preemption.cpp and partial_preemption.cpp.
//
// Const routing owns retries and bindings; ordinary routing never receives it.
bool RouteDesign::routeDistributedLocalTask(RouteTask &task)
{
    TaskCongestionDiagnostic diagnostic(*this, task, __func__);
    PNR_ASSERT(task.from && task.to && task.net && task.net->distributed_source,
               "distributed local route has invalid task identity");
    task.distributed_one = task.net->distributed_one;
    ++route_stats.task_attempts;
    bool debug_task = routeTaskDebugMatches(task);
    auto distributed_roots = [&](const Tile &tile) -> const NodeMask &
    {
        return task.distributed_one ? tile.cb_type->constant_one_nodes
                                    : tile.cb_type->constant_zero_nodes;
    };

    auto lookup_start = std::chrono::steady_clock::now();
    rtl::NetRouteBinding *existing_binding =
        findNetRouteBinding(*task.net, *task.from, *task.to, task.from_port,
                            task.to_port, task.net_name);
    std::vector<Wire> *existing =
        existing_binding ? fpga::routeBindingStorage(*existing_binding) : nullptr;
    if (existing && routeIsComplete(*existing))
    {
        route_stats.distributed_lookup_ns += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - lookup_start)
                .count());
        ++route_stats.already_complete;
        return true;
    }

    // A distributed source has no generic routed prefix to continue. Moving may
    // leave a shared-only remnant, so discard that binding and rebuild locally.
    if (existing && !existing->empty())
    {
        size_t binding_index =
            static_cast<size_t>(existing_binding - task.net->routes.data());
        PNR_ASSERT(fpga::unrouteNetRoute(*task.net, binding_index),
                   "failed to reset incomplete distributed route '{}'",
                   task.net_name);
        route_changed = true;
    }

    route_stats.distributed_lookup_ns += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - lookup_start)
            .count());
    if (!task.to->tile.peer || !task.to->cell_ref.peer)
    {
        if (debug_task)
        {
            PNR_LOG1(
                "ROUT",
                "distributed route debug: net='{}' has no placed sink or cell "
                "type, sink='{}'/'{}'",
                task.net_name, task.to->makeName(FULL_NAME_LIMIT),
                task.to_port);
        }

        ++route_stats.failed;
        return false;
    }

    Tile &resource_tile = *task.to->tile;
    Tile *direct_route_tile = fpga::Device::current().routeTile(resource_tile);
    Tile *route_tile = nullptr;
    NodeMask targets;
    int target = -1;
    bool pin_shared = false;
    std::vector<LocalRouteNode> path;
    size_t route_candidate_count = 0;
    auto endpoint_start = std::chrono::steady_clock::now();
    auto find_local_path =
        [&](Tile &candidate_tile, int candidate)
    {
        size_t roots = 0;
        size_t visited = 0;
        auto path_start = std::chrono::steady_clock::now();
        std::vector<LocalRouteNode> result =
            findDistributedLocalPath(candidate_tile, candidate, *task.net,
                                     distributed_roots(candidate_tile),
                                     &roots, &visited);
        route_stats.distributed_path_ns += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - path_start)
                .count());
        ++route_stats.distributed_path_calls;
        route_stats.distributed_path_roots += roots;
        route_stats.distributed_path_nodes += visited;
        return result;
    };

    auto try_route_tile = [&](Tile *candidate_tile)
    {
        if (!candidate_tile || !candidate_tile->cb_type ||
            distributed_roots(*candidate_tile) == NodeMask{})
        {
            return false;
        }

        ++route_candidate_count;
        NodeMask candidate_targets =
            routeTileInputNodes(*candidate_tile, *task.to, task.to_port);
        if (candidate_targets == NodeMask{} &&
            candidate_tile == direct_route_tile)
        {
            candidate_targets = resource_tile.getPinNodes(
                task.to->cell_ref->type, task.to_port, task.to->pos);
        }

        if (candidate_targets == NodeMask{})
        {
            return false;
        }

        if (!route_tile)
        {
            route_tile = candidate_tile;
            targets = candidate_targets;
        }

        int candidate_target = -1;
        bool candidate_shared = false;
        std::vector<LocalRouteNode> candidate_path;
        candidate_targets.for_each_set_bit(
            [&](int candidate)
            {
                bool pin_busy = candidate_tile->isPinNodeLeased(candidate);
                LocalRouteNode local{fpga::CB_NODE_LOCAL, candidate};
                if (pin_busy && !localRouteNodeOwnedByNet(*candidate_tile,
                                                          local, *task.net))
                {
                    return false;
                }

                std::vector<LocalRouteNode> local_path =
                    find_local_path(*candidate_tile, candidate);
                if (local_path.empty())
                {
                    return false;
                }

                candidate_target = candidate;
                candidate_shared = pin_busy;
                candidate_path = std::move(local_path);
                return true;
            });
        if (candidate_path.empty())
        {
            return false;
        }

        route_tile = candidate_tile;
        targets = candidate_targets;
        target = candidate_target;
        pin_shared = candidate_shared;
        path = std::move(candidate_path);
        return true;
    };

    // Distributed roots normally terminate inside the sink's canonical route
    // tile. Construct nearby endpoint candidates only when this direct numeric
    // endpoint is absent or blocked.
    if (!try_route_tile(direct_route_tile))
    {
        for (Tile *candidate_tile :
             routeTileCandidates(*task.to, task.to_port, false))
        {
            if (candidate_tile == direct_route_tile)
            {
                continue;
            }

            if (try_route_tile(candidate_tile))
            {
                break;
            }

        }

    }

    if (!route_tile)
    {
        route_stats.distributed_endpoint_ns += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - endpoint_start)
                .count());
        if (debug_task)
        {
            PNR_LOG1("ROUT",
                     "distributed route debug: net='{}' sink='{}'/'{}' "
                     "resource=({},{}) "
                     "has no route candidate with distributed source and input "
                     "nodes; "
                     "candidate_count={}",
                     task.net_name, task.to->makeName(FULL_NAME_LIMIT),
                     task.to_port, resource_tile.coord.x, resource_tile.coord.y,
                     route_candidate_count);
        }

        ++route_stats.failed;
        return false;
    }

    if (debug_task)
    {
        PNR_LOG1(
            "ROUT",
            "distributed route debug: net='{}' sink='{}' type='{}' port='{}' "
            "resource=({},{})/{} route=({},{}) cb='{}' roots={} targets={}",
            task.net_name, task.to->makeName(FULL_NAME_LIMIT),
            task.to->cell_ref->type, task.to_port, resource_tile.coord.x,
            resource_tile.coord.y, task.to->pos, route_tile->coord.x,
            route_tile->coord.y, route_tile->cb_type->name,
            distributed_roots(*route_tile).str(), targets.str());
    }

    route_stats.distributed_endpoint_ns += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - endpoint_start)
            .count());
    if (path.empty())
    {
        if (debug_task)
        {
            PNR_LOG1("ROUT",
                     "distributed route debug: net='{}' found no free numeric "
                     "local path from roots={} to targets={} in route tile "
                     "({},{}) cb='{}'",
                     task.net_name, distributed_roots(*route_tile).str(),
                     targets.str(), route_tile->coord.x, route_tile->coord.y,
                     route_tile->cb_type->name);
        }

        ++route_stats.failed;
        return false;
    }

    auto commit_start = std::chrono::steady_clock::now();
    std::vector<LocalRouteNode> newly_leased;
    std::vector<bool> shared(path.size(), false);
    for (size_t index = 1; index < path.size(); ++index)
    {
        const LocalRouteNode &node = path[index];
        NodeMask bit = NodeMask{0, 1} << node.value;
        NodeMask &state = leasedLocalRouteNodes(*route_tile, node.type);
        if ((state & bit) != NodeMask{})
        {
            if (!localRouteNodeOwnedByNet(*route_tile, node, *task.net))
            {
                for (const LocalRouteNode &leased : newly_leased)
                {
                    leasedLocalRouteNodes(*route_tile, leased.type) &=
                        ~(NodeMask{0, 1} << leased.value);
                }

                ++route_stats.failed;
                return false;
            }

            shared[index] = true;
            continue;
        }

        state |= bit;
        newly_leased.push_back(node);
    }

    if (!pin_shared && !route_tile->leasePinNode(target))
    {
        for (const LocalRouteNode &leased : newly_leased)
        {
            leasedLocalRouteNodes(*route_tile, leased.type) &=
                ~(NodeMask{0, 1} << leased.value);
        }

        ++route_stats.failed;
        return false;
    }

    std::vector<Wire> route;
    route.reserve(path.size());
    for (size_t index = 1; index < path.size(); ++index)
    {
        Wire edge;
        edge.type = Wire::WIRE_ROUTE_EDGE;
        edge.from = route_tile->coord;
        edge.to = route_tile->coord;
        edge.from_node_type = path[index - 1].type;
        edge.from_node = path[index - 1].value;
        edge.to_node_type = path[index].type;
        edge.to_node = path[index].value;
        edge.shared = shared[index];
        route.push_back(std::move(edge));
    }

    Wire pin;
    pin.type = Wire::WIRE_TILE_PIN;
    pin.from = route_tile->coord;
    pin.to = route_tile->coord;
    pin.local = target;
    pin.pos = task.to->pos;
    pin.setEndpoint({
        .resource = resource_tile.coord,
        .resource_node = resource_tile.getResourceNodeNum(
            task.to->cell_ref->type, task.to_port, task.to->pos,
            fpga::TILE_PIN_INPUT, target),
        .pin_dir = fpga::TILE_PIN_INPUT,
        .cell_type = task.to->cell_ref->type,
        .port = task.to_port,
    });
    route.push_back(std::move(pin));

    task.to->wires.push_back(std::move(route));
    size_t route_index = task.to->wires.size() - 1;
    auto attach_start = std::chrono::steady_clock::now();
    size_t binding_index = fpga::attachNetRoute(
        *task.net, *task.to, route_index, task.from, task.to, task.from_port,
        task.to_port, task.net_name);
    fpga::registerNetRouteTiles(*task.net, task.to->wires.back(),
                                binding_index);
    route_stats.task_attach_ns += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - attach_start)
            .count());
    route_stats.distributed_commit_ns += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - commit_start)
            .count());
    route_changed = true;
    route_progress = true;
    ++route_stats.completed;
    ++route_stats.new_completed;
    return true;
}

bool RouteDesign::routeConstantTasksImmediately(std::vector<RouteTask> &tasks,
                                                std::string *fail_reason)
{
    bool saved_moving_stage = moving_stage;
    bool saved_preemption = route_preemption_enabled;
    moving_stage = false;
    route_preemption_enabled = false;
    bool success = true;
    std::unordered_set<rtl::Net *> deferred;
    for (RouteTask &task : tasks)
    {
        if (!task.net || !task.net->distributed_source)
        {
            continue;
        }

        task.fanout = false;
        task.distributed_one = task.net->distributed_one;
        if (deferred.contains(task.net))
        {
            if (task.net->findRouteBinding(task.from, task.to, task.from_port, task.to_port,
                                           task.net_name).index >= task.net->routes.size())
                constant_repair_todo.push_back(task);
            continue;
        }
        if (!routeDistributedLocalTask(task))
        {
            if (task.net->findRouteBinding(task.from, task.to, task.from_port, task.to_port,
                                           task.net_name).index < task.net->routes.size())
            {
                unrouteFailedRepair(*task.net);
                deferred.insert(task.net);
                continue;
            }
            success = false;
            if (fail_reason)
            {
                *fail_reason =
                    "constant reroute failed for '" + task.net_name + "'";
            }

            break;
        }

    }

    route_preemption_enabled = saved_preemption;
    moving_stage = saved_moving_stage;
    if (success)
    {
        std::erase_if(tasks, [](const RouteTask &task)
                      { return task.net && task.net->distributed_source; });
    }

    return success;
}
// Reconnect displaced Const loads locally and queue released loads for a local retry.
// Called by sinkMoving() and moveInputSources(), with calls in the Const relocation regressions.

void RouteDesign::retryConstantRepairs()
{
    if (constant_repair_todo.empty())
        return;
    deduplicateRouteTasks(constant_repair_todo);
    for (RouteTask &task : constant_repair_todo)
    {
        if (routeStageSearchCancelled())
            failRouting(&task, "Const repair cancelled", fpga::CB_NODE_LOCAL, -1, true);
        if (!routeDistributedLocalTask(task))
            failRouting(&task, "Const repair could not reconnect the local root",
                        fpga::CB_NODE_LOCAL, -1, true);
    }
    PNR_LOG1("ROUT", "Const repair restarted {} local loads", constant_repair_todo.size());
    constant_repair_todo.clear();
}
// Rebuild released Const loads at the routing pass boundary.
// Called by routeDesign() and 9.1_const_repair_during_preemption.cpp.
// Each mapped input needs its own path and leases in its Crossbar.

// Preserve chronological failure evidence without affecting search or leases.
// Called by RouteDesign::driverMoving(), RouteDesign::rememberRouteTaskFailure() and
// RouteDesign::tryCompleteMovingSourcePrefix(), with calls in moving_test.cpp.
//
// Queue merges carry these fields to the eventual terminal diagnostic.
void RouteDesign::recordRouteTaskFailure(RouteTask &task, Coord coord,
                                         fpga::CBNodeNameType type, int node)
{
    task.failure_coord = coord;
    task.failure_node_type = type;
    task.failure_node = node;
    task.failure_sequence = ++failure_sequence;
}

// Record the numeric tile where a failed task most recently exhausted routing.
// Called by RouteDesign::repairCutRoute(), RouteDesign::repairTaskGapsImpl() and RouteDesign::routeNetTaskImpl().
//
// Search diagnostics take precedence over the committed partial-route tail.
void RouteDesign::rememberRouteTaskFailure(RouteTask &task,
                                           const std::vector<Wire> *route)
{
    auto valid = [&](fpga::Coord coord)
    {
        return fpga && coord.x >= 0 && coord.y >= 0 &&
               coord.x < fpga->size_width && coord.y < fpga->size_height;
    };

    if (valid(route_stats.exhausted_coord))
    {
        recordRouteTaskFailure(task, route_stats.exhausted_coord,
                               route_stats.exhausted_type,
                               route_stats.exhausted_node);
        return;
    }

    if (!route_stats.has_last_busy && route_stats.has_last_no_src &&
        valid(route_stats.last_no_src_coord))
    {
        recordRouteTaskFailure(task, route_stats.last_no_src_coord,
                               route_stats.last_no_src_type,
                               route_stats.last_no_src_local);
        return;
    }

    if (route_stats.has_last_busy && valid(route_stats.last_busy_coord))
    {
        recordRouteTaskFailure(task, route_stats.last_busy_coord,
                               fpga::CB_NODE_SRC, route_stats.last_busy_src);
        return;
    }

    if (route)
    {
        // A disconnected route's last PIN is not the repair frontier. Report
        // its first unresolved boundary instead of inventing a DST:-1 at the
        // sink.
        for (const auto &fragment : *route)
        {
            if (fragment.type == Wire::WIRE_GAP && valid(fragment.from))
            {
                recordRouteTaskFailure(
                    task, fragment.from,
                    static_cast<fpga::CBNodeNameType>(fragment.from_node_type),
                    fragment.from_node);
                return;
            }

        }

        for (auto fragment = route->rbegin(); fragment != route->rend();
             ++fragment)
        {
            if (valid(fragment->to))
            {
                recordRouteTaskFailure(task, fragment->to, fpga::CB_NODE_DST,
                                       fragment->dst);
                return;
            }

            if (valid(fragment->from))
            {
                recordRouteTaskFailure(task, fragment->from,
                                       fpga::CB_NODE_LOCAL, fragment->local);
                return;
            }

        }

    }

    if (task.to && task.to->tile.peer && valid(task.to->tile->coord))
    {
        recordRouteTaskFailure(task, task.to->tile->coord, fpga::CB_NODE_LOCAL,
                               -1);
    }

    else if (task.from && task.from->tile.peer && valid(task.from->tile->coord))
    {
        recordRouteTaskFailure(task, task.from->tile->coord,
                               fpga::CB_NODE_LOCAL, -1);
    }

}

// Recursive input routing can finish a binding still present in an outer queue.
// Called by RouteDesign::BlockingRouteRepair::finish(), RouteDesign::collectMovingSeedSources(),
// RouteDesign::firstUnfinishedTask(), RouteDesign::moveInputSources(), RouteDesign::sinkMoving(),
// RouteDesign::moveUnfinishedDestinationImpl(), RouteDesign::moveUnfinishedTrunk(),
// RouteDesign::driverMoving(), RouteDesign::performMovingRelocation(),
// RouteDesign::repairCutRoute(), RouteDesign::retireCompletedMovingTasks(), RouteDesign::routeDesign(),
// RouteDesign::routeNetTaskImpl(), RouteDesign::routeTaskBatch(), RouteDesign::routeTaskOrFail(),
// RouteDesign::unrouteSourceTree() and traceMovingConnection(), with calls in
// 10.1_const_competing_local_paths.cpp, 2.2_trace_forward.cpp, 4.2_docking_driver_preemption.cpp,
// 7.4_moving_destination_to_io.cpp, 7.6_unattempted_fanout_at_placed_sink.cpp,
// 8.1_moving_source_find_place_preemption.cpp, 8.2_moving_source_fix_inputs.cpp,
// 8.3_moving_trunks_move_grounding_preemption.cpp, 9.1_const_repair_during_preemption.cpp,
// destination_input_order.cpp, destination_output_island.cpp, destination_triangle.cpp, fanout_gap_replay.cpp,
// moving_completed_retirement.cpp, moving_incident_retry.cpp, moving_input_crossbar_replay.cpp,
// moving_local_gap_routing.cpp, moving_partial_routing.cpp, moving_preemption_cycle.cpp,
// moving_terminal_ownership.cpp, moving_test.cpp, numeric_transit_annotations.cpp, recursive_moving.cpp,
// source_candidate_inputs.cpp, source_exhausted_retry.cpp, source_input_frontier.cpp and
// source_local_input.cpp.
//
// Other sinks of the same net remain independent unfinished tasks.
bool RouteDesign::routeTaskIsComplete(const RouteTask &task) const
{
    if (!task.net || !task.from || !task.to)
        return false;
    if (netEndpointIsVoid(*task.net, task.to, task.to_port))
        return true;
    // Deferred copies can precede source legalization. Resolve only the
    // endpoint, not a copy of the task's potentially large retained tracing
    // state.
    std::pair<rtl::Inst *, std::string> endpoint{task.from, task.from_port};
    pnr::resolveSourceRetarget(
        endpoint, source_endpoint_retargets, [](const auto &value)
        { return sourceRouteKey(value.first, value.second); });
    const auto *route =
        findBoundRoute(task.net, endpoint.first, task.to, endpoint.second,
                       task.to_port, task.net_name);
    return route && routeIsComplete(*route);
}


// Route one net task and finish repairs for routes displaced by the attempt.
// Called by RouteDesign::moveInputSources(), RouteDesign::repairCutRoute(),
// RouteDesign::routeFanoutConnection() and RouteDesign::routeTaskOrFail(), with calls in
// 2.1_finish_to_local_also_preemption.cpp, 2.2_trace_forward.cpp, 2.4_trace_forward_docking_5x5.cpp,
// 3.3_endpoint_preemption_proof.cpp, 7.5_moving_preserves_deferred_fanout.cpp, arena_test.cpp,
// destination_output_island.cpp, destination_retained_shared_ce.cpp, destination_triangle.cpp,
// fanout_diagnostic_work.cpp, moving_preemption_cycle.cpp, moving_test.cpp, numeric_transit_annotations.cpp,
// recursive_moving.cpp and source_candidate_inputs.cpp.
bool RouteDesign::routeNetTask(RouteTask &task, int depth, MovingForwardProbe probe)
{
    BlockingRouteRepair repair(*this, task, moving_stage || moving_trunks_stage);
    return repair.finish(routeNetTaskImpl(task, depth, probe));
}

// Trace a placed connection or advance its source-connected prefix.
// Called by RouteDesign::routeNetTask().
bool RouteDesign::routeNetTaskImpl(RouteTask &task, int depth, MovingForwardProbe probe)
{
    if (route_stage_failed)
        return false;
    canonicalizeRouteTaskSource(task);
    if (routeTaskIsComplete(task))
    {
        task.search.clear();
        ++route_stats.already_complete;
        return true;
    }

    TaskCongestionDiagnostic diagnostic(*this, task, "routeNetTask");
    PNR_ASSERT(task.from && task.to,
               "routeNetTask got null endpoint for net '{}'", task.net_name);

    // Keep the focused Moving policy for the entire task, including ordinary
    // tracing after gap cleanup. Nested callers retain their existing focus.
    struct MovingFocusScope
    {
        rtl::Inst *&focus;
        rtl::Inst *saved;

        // Restore the enclosing Moving focus when leaving this attempt.
        // Called on scope exit in RouteDesign::routeNetTaskImpl().
        ~MovingFocusScope()
        {
            focus = saved;
        }

    } moving_focus_scope{moving_focus_inst, moving_focus_inst};

    if (moving_stage && !moving_focus_inst)
        moving_focus_inst = movingPlacementTarget(task.to);
    route_stats.has_last_busy = false;
    route_stats.has_last_no_src = false;
    route_stats.exhausted_coord = {-1, -1};
    route_stats.exhausted_node = -1;
    rememberRouteTaskFailure(task);
    indexSourceRoute(task.net, task.from, task.from_port);
    // A retained GAP belongs to the cut that created it. Moving can discard
    // a detached island and trace from the source-connected prefix.
    if (task.net)
    {
        const auto found = task.net->findRouteBinding(
            task.from, task.to, task.from_port, task.to_port, task.net_name);
        if (found.index < task.net->routes.size())
        {
            const auto *retained = fpga::routeBindingStorage(task.net->routes[found.index]);
            if (retained && fpga::hasRouteGaps(*retained))
            {
                if (repairKeepsSourceTree(task))
                    return repairTaskGaps(task, found.index);
                if (!moving_stage && !moving_trunks_stage &&
                    moving_input_cells.empty())
                    return false;
                const size_t keep =
                    movingConnectedPrefixSize(task.net->routes[found.index]);
                if (!keep ||
                    !fpga::truncateNetRoute(*task.net, found.index, keep))
                    return false;
                // Owner-aware truncation preserves sibling leases; detached
                // islands must not block the same input or become false
                // continuation anchors.
                fanout_branch_indexes.clear();
                task.search.clear();
                route_changed = route_progress = true;
            }

        }

    }

    if (task.net && task.net->distributed_source)
    {
        bool complete = routeDistributedLocalTask(task);
        if (!complete)
        {
            rememberRouteTaskFailure(task);
        }

        return complete;
    }

    auto passthrough_start = std::chrono::steady_clock::now();
    if (!task.endpoints_prepared)
    {
        if (prepareRouteTaskEndpoints(task, !task.fanout))
        {
            logRouteTaskDecision(
                "task.passthrough", task,
                "inserted or reused tile-local passthrough before routing");
        }

        // Placement and endpoint identity remain stable across bounded retries.
        // Moving creates fresh tasks after relocating or rehoming an endpoint.
        task.endpoints_prepared = true;
    }

    // Passthrough insertion may retarget the physical source endpoint.
    indexSourceRoute(task.net, task.from, task.from_port);
    route_stats.task_passthrough_ns += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - passthrough_start)
            .count());
    if (task.net && netEndpointIsVoid(*task.net, task.to, task.to_port))
    {
        ++route_stats.already_complete;
        return true;
    }

    if (task.fanout)
    {
        bool complete = routeFanoutTask(task, depth, probe);
        if (!complete)
        {
            std::vector<Wire> *route =
                findBoundRoute(task.net, task.from, task.to, task.from_port,
                               task.to_port, task.net_name);
            rememberRouteTaskFailure(task, route);
        }

        return complete;
    }

    ++route_stats.task_attempts;
    PNR_LOG3_(
        "ROUT", depth,
        "routeNetTask, net: '{}', from: '{}' port '{}', to: '{}' port '{}'",
        task.net_name, task.from->makeName(), task.from_port,
        task.to->makeName(), task.to_port);

    auto find_start = std::chrono::steady_clock::now();
    std::vector<Wire> *existing_route =
        findBoundRoute(task.net, task.from, task.to, task.from_port,
                       task.to_port, task.net_name);
    bool existing_complete = existing_route && routeIsComplete(*existing_route);
    route_stats.task_find_ns += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - find_start)
            .count());
    if (existing_complete)
    {
        if (task.net)
        {
            auto attach_start = std::chrono::steady_clock::now();
            size_t route_index = findRouteIndex(*task.to, existing_route);
            if (route_index != std::numeric_limits<size_t>::max())
            {
                size_t binding_index = fpga::attachNetRoute(
                    *task.net, *task.to, route_index, task.from, task.to,
                    task.from_port, task.to_port, task.net_name);
                fpga::registerNetRouteTiles(*task.net, *existing_route,
                                            binding_index);
            }

            route_stats.task_attach_ns += static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - attach_start)
                    .count());
        }

        ++route_stats.already_complete;
        return true;
    }

    if (route_recursion_budget <= 0)
    {
        rememberRouteTaskFailure(task, existing_route);
        return false;
    }

    bool route_complete = false;
    if (existing_route && !existing_route->empty())
    {
        ++route_stats.continuation_attempts;
        // A source-connected landing may already reach the moved input.
        // Check its local Grounding before tracing from the old tip.
        if (moving_trunks_stage && route_progress_stage == MOVING_TRUNKS_STAGE_INDEX &&
            probe != MovingForwardProbe::normal &&
            traceMovingConnection(*this, task, true, MovingForwardProbe::retained_landing_only))
            return true;

        size_t before_size = existing_route->size();
        bool root_blocked = false;
        int route_depth_limit =
            routeDepthLimitForAttempt(task.attempt, iteration_limit);
        auto route_start = std::chrono::steady_clock::now();
        // A retained continuation can preempt only its final Grounding.
        bool allow_preempt = route_preemption_enabled &&
                             pnr::movingRouteMayPreempt(
                                 moving_stage, moving_focus_inst != nullptr,
                                 moving_trunks_stage);
        bool continued = route_detail::extendPartialRoute(
            *existing_route, *task.to, task.to_port, route_depth_limit,
            route_complete, &route_stats, this, task.net, task.from,
            task.from_port, task.net_name, &root_blocked, allow_preempt);
        route_stats.task_route_ns += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - route_start)
                .count());
        if (continued)
        {
            if (task.net)
            {
                auto attach_start = std::chrono::steady_clock::now();
                size_t route_index = findRouteIndex(*task.to, existing_route);
                if (route_index != std::numeric_limits<size_t>::max())
                {
                    size_t binding_index = fpga::attachNetRoute(
                        *task.net, *task.to, route_index, task.from, task.to,
                        task.from_port, task.to_port, task.net_name);
                    fpga::registerNetRouteTilesFrom(*task.net, *existing_route,
                                                    before_size, binding_index);
                }

                route_stats.task_attach_ns += static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now() - attach_start)
                        .count());
            }

            route_changed = true;
            route_progress = route_progress || route_complete ||
                             existing_route->size() > before_size;
            if (!fanout_stage && !moving_stage &&
                existing_route->size() > before_size)
            {
                task.attempt = 0;
            }

            if (route_complete)
            {
                ++route_stats.completed;
                ++route_stats.cont_completed;
            }

            else if (existing_route->size() > before_size)
            {
                ++route_stats.partial_advanced;
                ++route_stats.cont_advanced;
            }

            else
            {
                ++route_stats.cont_no_advance;
            }

            // Commit at most one Generic suffix per scheduler turn. Letting a
            // long route claim several suffixes before its peers increases
            // displacement churn under congestion; failed attempts still retain
            // their retry budget.
            if (!route_complete && !fanout_stage && !moving_stage)
            {
                route_recursion_budget = 1;
            }

            --route_recursion_budget;
            if (route_complete)
            {
                return true;
            }

            rememberRouteTaskFailure(task, existing_route);
            return false;
        }

        if (!existing_route->empty())
        {
            ++route_stats.cont_no_advance;
            if (task.net)
            {
                size_t unrouted = 0;
                bool retry_after_backstep = false;
                bool has_parent_hop =
                    routeCrossbarFragments(existing_route) > 1;
                if (pnr::failedBasicRootNeedsBackstep(
                        inFanoutRoutingStage(), moving_stage, root_blocked))
                {
                    size_t route_index =
                        findRouteIndex(*task.to, existing_route);
                    size_t binding_index =
                        route_index != std::numeric_limits<size_t>::max()
                            ? findNetRouteBindingIndex(*task.net, *task.to,
                                                       route_index)
                            : std::numeric_limits<size_t>::max();
                    if (binding_index != std::numeric_limits<size_t>::max())
                    {
                        unrouted = (has_parent_hop
                            ? fpga::unrouteLastRouteStep(*task.net, binding_index)
                            : fpga::discardNetBranch(*task.net, binding_index)) ? 1 : 0;
                    }

                    retry_after_backstep = unrouted != 0;
                }

                else if (pnr::failedGenericContinuationKeepsPrefix(
                             fanout_stage, moving_stage))
                {
                    // The bounded search leases only a successful suffix. A
                    // failed speculative suffix therefore leaves every
                    // committed Generic hop intact; failed child edges were
                    // already recorded by the forward trace.
                    PNR_LOG3(
                        "ROUT",
                        "routeDesign Generic continuation failed: preserved "
                        "committed prefix '{}' after bounded failure, "
                        "root_blocked={}, remaining={}",
                        task.net_name, root_blocked, existing_route->size());
                }

                else if (pnr::failedMovingGenericKeepsPrefix(moving_stage,
                                                             task.fanout))
                {
                    // Relocation can promote a shared prefix to Generic even
                    // though another interrupted sibling reaches a useful fork.
                    // Exhaust the connected source tree with the Moving trace.
                    if (traceMovingConnection(*this, task, true, probe))
                        return true;
                    if (routeTaskDebugMatches(task))
                    {
                        PNR_LOG1(
                            "ROUT",
                            "routeDesign Moving continuation failed: preserved "
                            "Generic prefix '{}' after bounded failure, "
                            "remaining={}",
                            task.net_name, existing_route->size());
                    }

                    else
                    {
                        PNR_LOG3(
                            "ROUT",
                            "routeDesign Moving continuation failed: preserved "
                            "Generic prefix '{}' after bounded failure, "
                            "remaining={}",
                            task.net_name, existing_route->size());
                    }

                }

                else
                {
                    // Fanout and Moving failures invalidate only their unique
                    // branch; the already-routed external source tree remains
                    // authoritative.
                    size_t route_index =
                        findRouteIndex(*task.to, existing_route);
                    size_t binding_index =
                        route_index != std::numeric_limits<size_t>::max()
                            ? findNetRouteBindingIndex(*task.net, *task.to,
                                                       route_index)
                            : std::numeric_limits<size_t>::max();
                    if (binding_index != std::numeric_limits<size_t>::max())
                    {
                        bool removed = inFanoutRoutingStage() ? trimFailedFanout(task) :
                            fpga::unrouteNetBranch(*task.net, binding_index);
                        if (!removed && !inFanoutRoutingStage())
                        {
                            removed = fpga::discardNetBranch(*task.net,
                                                             binding_index);
                        }

                        unrouted = removed ? 1 : 0;
                    }

                    if (routeTaskDebugMatches(task))
                    {
                        PNR_LOG1("ROUT",
                                 "routeDesign {} continuation failed: unrouted "
                                 "branch '{}' for "
                                 "retry, removed={}",
                                 moving_stage ? "Moving" : "Fanout",
                                 task.net_name, unrouted);
                    }

                }

                route_changed = route_changed || unrouted != 0;
                // Continue this task only after one real Basic backstep. Every
                // other failed continuation gets one bounded search in this
                // scheduler pass.
                route_progress = route_progress || retry_after_backstep;
            }

            else
            {
                PNR_LOG3(
                    "ROUT",
                    "routeDesign continuation failed: kept partial route '{}'",
                    task.net_name);
            }

        }

        else
        {
            ++route_stats.failed;
            ++route_stats.cont_failed_empty;
        }

        ++task.attempt;
        --route_recursion_budget;
        rememberRouteTaskFailure(task, existing_route);
        return false;
    }

    ++route_stats.new_attempts;
    std::vector<Wire> wire;
    int saved_iteration_limit = iteration_limit;
    iteration_limit =
        routeDepthLimitForAttempt(task.attempt, saved_iteration_limit);
    route_iteration_budget = iteration_limit;
    auto route_start = std::chrono::steady_clock::now();
    bool routed =
        routePlacedConnection(*task.from, task.from_port, *task.to, task.to_port,
                              wire, route_complete, task.attempt, task.net,
                              task.net_name);
    iteration_limit = saved_iteration_limit;
    route_stats.task_route_ns += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - route_start)
            .count());
    if (routed)
    {
        if (!wire.empty())
        {
            task.to->wires.emplace_back(std::move(wire));
            if (task.net)
            {
                auto attach_start = std::chrono::steady_clock::now();
                size_t binding_index = fpga::attachNetRoute(
                    *task.net, *task.to, task.to->wires.size() - 1, task.from,
                    task.to, task.from_port, task.to_port, task.net_name);
                fpga::registerNetRouteTiles(*task.net, task.to->wires.back(),
                                            binding_index);
                route_stats.task_attach_ns += static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now() - attach_start)
                        .count());
            }

            else
            {
                warnLongRoute(task.net_name, task.to->wires.back());
                if (!task.net_name.empty())
                    task.to->unbound_route_names.emplace_back(
                        task.to->wires.size() - 1, task.net_name);
            }

            route_changed = true;
            route_progress = true;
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

        }

        else
        {
            ++route_stats.new_empty;
        }

        // Starting a Generic prefix is one forward commit; do not spend the
        // deadend-cleanup budget extending it again in the same pass.
        if (!route_complete && !fanout_stage && !moving_stage)
        {
            route_recursion_budget = 1;
        }

        --route_recursion_budget;
        if (route_complete)
        {
            return true;
        }

        rememberRouteTaskFailure(
            task, findBoundRoute(task.net, task.from, task.to, task.from_port,
                                 task.to_port, task.net_name));
        return false;
    }

    const auto fallback_probe = probe == MovingForwardProbe::before_endpoint_relocation
        ? MovingForwardProbe::after_placed_driver_probe : probe;
    if (traceMovingConnection(*this, task, true, fallback_probe))
        return true;

    if ((task.attempt & 63U) == 0U)
    {
        PNR_LOG3("ROUT",
                 "warning: failed limited route attempt for net '{}' from '{}' "
                 "port '{}' to '{}' port '{}'",
                 task.net_name, task.from->makeName(), task.from_port,
                 task.to->makeName(), task.to_port);
    }

    ++route_stats.failed;
    ++route_stats.new_failed;
    ++task.attempt;
    --route_recursion_budget;
    rememberRouteTaskFailure(task);
    return false;
}

// Queue a routing task while maintaining its source index and retry state.
// Called by RouteDesign::BlockingRouteRepair::finish(), RouteDesign::moveInputSources(),
// RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::prepareRouteTaskEndpoints(), RouteDesign::requeueNet(), RouteDesign::routeTaskOrFail() and
// RouteDesign::unrouteSourceTree(), with calls in routing_puzzle.cpp.
bool RouteDesign::enqueueRouteTask(const RouteTask &task,
                                   std::vector<RouteTask> &queue)
{
    if (RouteCongestionTrace::current)
        RouteCongestionTrace::current->changed();
    indexSourceRoute(task.net, task.from, task.from_port);
    if (&queue == &pending_route_todo)
    {
        // Preemption can invalidate thousands of source trees in one pass. Keep
        // this operation O(1); pass finalization merges duplicate task state
        // once.
        queue.push_back(task);
        return true;
    }

    auto same_task = [&](const RouteTask &old)
    { return sameRouteTask(old, task); };
    auto merge_task = [&](std::vector<RouteTask> &tasks)
    {
        for (RouteTask &old : tasks)
        {
            if (!same_task(old))
            {
                continue;
            }

            if (!task.fanout)
            {
                old.fanout = false;
            }

            old.attempt = std::max(old.attempt, task.attempt);
            old.fanout_branch_offset =
                std::max(old.fanout_branch_offset, task.fanout_branch_offset);
            old.fanout_branch_attempt =
                std::max(old.fanout_branch_attempt, task.fanout_branch_attempt);
            old.no_progress_passes =
                std::max(old.no_progress_passes, task.no_progress_passes);
            old.endpoints_prepared =
                old.endpoints_prepared && task.endpoints_prepared;
            if (task.failure_coord.x >= 0 && task.failure_coord.y >= 0 &&
                task.failure_sequence >= old.failure_sequence)
            {
                old.failure_coord = task.failure_coord;
                old.failure_sequence = task.failure_sequence;
                old.failure_node_type = task.failure_node_type;
                old.failure_node = task.failure_node;
            }

            old.remove_after_pass = false;
            return true;
        }

        return false;
    };

    if (!task.fanout && &queue != &fanout_route_todo)
    {
        std::erase_if(fanout_route_todo,
                      [&](const RouteTask &deferred)
                      {
                          return pnr::promoteGenericOutOfFanoutQueue(
                              task.fanout, same_task(deferred));
                      });
    }

    if (merge_task(route_todo) || merge_task(pending_route_todo) ||
        (task.fanout && merge_task(fanout_route_todo)) || merge_task(queue))
    {
        return false;
    }

    queue.push_back(task);
    return true;
}

size_t RouteDesign::movingFanoutWatchdogRemainingTasks() const
{
    using TaskKey = std::tuple<rtl::Net *, rtl::Inst *, rtl::Inst *, std::string,
                               std::string_view, std::string_view>;
    absl::flat_hash_set<TaskKey> sampled;
    sampled.reserve(route_todo.size());
    size_t remaining = 0;
    for (const auto *queue : {&route_todo, &pending_route_todo, &fanout_route_todo,
                              &moving_destination_todo, &moving_deferred_todo,
                              &repair_restart_todo, &constant_repair_todo})
    {
        for (const auto &task : *queue)
        {
            if (!task.net || task.remove_after_pass)
                continue;
            std::pair<rtl::Inst *, std::string> source{task.from, task.from_port};
            pnr::resolveSourceRetarget(source, source_endpoint_retargets, [](const auto &value)
            { return sourceRouteKey(value.first, value.second); });
            const auto inserted = sampled.emplace(task.net, source.first, task.to,
                                                   std::move(source.second), task.to_port,
                                                   task.net_name).second;
            if (inserted && !routeTaskIsComplete(task))
                ++remaining;
        }
    }
    return remaining;
}
// Count live Moving Fanout work across active, deferred and Repair queues.
// Called by RouteDesign::routeStageSearchCancelled() when the watchdog samples progress.
// Each queued binding needs a live route-completion check and a lookup of its identity.

// Check the routing deadline and report the active work in stalled Moving windows.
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
bool RouteDesign::routeStageSearchCancelled()
{
    if (route_stage_failed)
        return true;
    // A scoped input budget interrupts only the nested proof, not this stage.
    if (InputRepairBudget::stopped())
        return true;
    if (!route_stage_deadline_enabled)
        route_deadline_diagnostics = false;
    if (route_stage_watchdog_expired)
    {
        if (route_progress_remaining_tasks != 0)
            return true;
        route_stage_watchdog_expired = false;
    }

    auto now = std::chrono::steady_clock::now();
    if (route_stage_deadline_enabled && now < route_stage_deadline)
    {
        if (!route_deadline_diagnostics &&
            route_stage_deadline - now <= std::chrono::milliseconds(100))
        {
            route_deadline_diagnostics = true;
            PNR_LOG("ROUT",
                    "routeDesign deadline diagnostics: stage={}, remaining_us={}, "
                    "window_ms=100",
                    route_progress_stage_name,
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        route_stage_deadline - now)
                        .count());
        }
        if (route_deadline_diagnostics)
        {
            if (TaskCongestionDiagnostic::current)
                TaskCongestionDiagnostic::current->refresh();
            // Diagnostic output consumes wall time too.
            now = std::chrono::steady_clock::now();
        }
    }
    if (route_stage_deadline_enabled && now >= route_stage_deadline)
    {
        if (!route_stage_deadline_expired)
            TaskCongestionDiagnostic::reportActiveTasks("DEADLINE");
        route_stage_deadline_expired = true;
        return true;
    }

    if (sourceTimeoutTraceEnabled(*this, now) &&
        TaskCongestionDiagnostic::current)
        TaskCongestionDiagnostic::current->refresh();
    if (watchdog_diagnostics.watchdog_detected)
    {
        route_stage_watchdog_expired = watchdog_diagnostics.exhausted() &&
                                       route_progress_remaining_tasks != 0;
        return route_stage_watchdog_expired;
    }

    size_t remaining_tasks = route_progress_remaining_tasks;
    if (route_progress_stage == route_detail::MOVING_DESTINATIONS_STAGE_INDEX &&
        route_progress_watchdog.sampleDue(now))
    {
        remaining_tasks = movingFanoutWatchdogRemainingTasks();
        // A Repair restart can be off its queue while its current attempt runs.
        if (remaining_tasks == 0 && route_progress_remaining_tasks != 0 &&
            (debug_active_route_task_valid || TaskCongestionDiagnostic::current))
            remaining_tasks = 1;
    }
    const RouteProgressSample sample = route_progress_watchdog.observe(remaining_tasks, now);
    if (sample.sampled)
    {
        PNR_LOG1("ROUT",
                 "routeDesign progress window: stage={}, tasks={}->{}, "
                 "retired={}, required={}, low_progress_windows={}",
                 route_progress_stage_name, sample.start_tasks,
                 sample.remaining_tasks, sample.completed_tasks,
                 sample.required_tasks, sample.low_progress_windows);
        if (sample.low_progress_windows != 0 && !sample.watchdog_expired &&
            (moving_stage || moving_trunks_stage) && TaskCongestionDiagnostic::current)
        {
            TaskCongestionDiagnostic::reportActiveTasks("LOW_PROGRESS");
            if (auto *reporter = RouteSearchStageReport::current)
                reporter->reportWatchdog("low-progress");
        }
    }

    if (sample.watchdog_expired)
    {
        watchdog_diagnostics.detect(watchdog_attempt_limit);
        PNR_LOG("ROUT",
                "routeDesign watchdog detected: stage={}, "
                "watchdog_detected=1 watchdog_attempts={} remaining_tasks={}",
                route_progress_stage_name, watchdog_attempt_limit,
                sample.remaining_tasks);
        TaskCongestionDiagnostic::reportActiveTasks("WATCHDOG");
        if (auto *reporter = RouteSearchStageReport::current)
            reporter->reportWatchdog();
        route_stage_watchdog_expired = watchdog_diagnostics.exhausted() &&
                                       route_progress_remaining_tasks != 0;
        return route_stage_watchdog_expired;
    }

    return false;
}
// Check stage cancellation and sample live Moving Fanout queue progress.
// Called by the routing search, Repair and stage dispatch entry points.

// A stage transition starts a fresh watchdog; re-entering the same stage keeps its existing deficient-window history.
// Called by RouteDesign::routeDesign(), with calls in arena_test.cpp and moving_test.cpp.
void RouteDesign::resetRouteProgressWatchdog(size_t stage,
                                             std::string stage_name,
                                             size_t remaining_tasks,
                                             int window_seconds,
                                             unsigned low_progress_windows)
{
    // Resetting a timer in the same failed stage cannot resume its work queue.
    // Only the scheduler's explicit transition permits the next stage to run.
    if (stage != route_progress_stage)
    {
        route_stage_failed = false;
    }


    fpga::printRepairStatistics(std::cout, "before " + stage_name);
    route_progress_stage = stage;
    route_progress_stage_name = std::move(stage_name);
    route_progress_remaining_tasks = remaining_tasks;
    route_stage_watchdog_expired = false;
    watchdog_diagnostics = {};
    route_deadline_diagnostics = false;
    route_progress_watchdog.reset(
        remaining_tasks, std::chrono::steady_clock::now(),
        std::chrono::seconds(std::max(1, window_seconds)), 1,
        std::max(1U, low_progress_windows));
}

// Queue compaction supplies the exact outstanding count after each pass.
// Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign(), with calls in moving_test.cpp.
void RouteDesign::updateRouteProgressRemaining(size_t remaining_tasks)
{
    route_progress_remaining_tasks = remaining_tasks;
    routeStageSearchCancelled();
}

// Count a task completed or handed off before pass compaction removes it.
// Called by RouteDesign::routeDesign(), RouteDesign::routeTaskBatch() and RouteDesign::routeTaskOrFail().
void RouteDesign::noteRouteTaskRetired()
{
    if (route_progress_remaining_tasks != 0)
    {
        --route_progress_remaining_tasks;
    }

    routeStageSearchCancelled();
}

void RouteDesign::unrouteFailedRepair(rtl::Net &net, rtl::Inst *from,
                                     const std::string &from_port,
                                     std::vector<RouteTask> *restart)
{
    PNR_ASSERT(net.distributed_source || (from && !from_port.empty()),
               "ordinary Repair release needs a physical driver and port");
    fanout_branch_indexes.clear();
    route_changed = true;

    const auto released_cut = [&](const fpga::Tile::RoutedBinding &cut)
    {
        if (!cut.net)
            return false;
        if (net.distributed_source)
            return cut.net == &net;
        if (cut.net->distributed_source)
            return false;
        const size_t index = cut.net->findRouteBindingById(cut.route_id);
        if (index >= cut.net->routes.size())
            return false;
        const auto &binding = cut.net->routes[index];
        return samePhysicalSource(binding.from, binding.from_port, from, from_port);
    };

    // The ordinary scheduler takes over only the cuts whose routes this call releases.
    for (auto *scope = active_route_repair; scope; scope = scope->previous)
    {
        for (auto &cut : scope->cuts)
            if (released_cut(cut))
                cut.net = nullptr;
        for (auto &cut : scope->const_cuts)
            if (released_cut(cut.binding))
                cut.binding.net = nullptr;
    }

    if (!net.distributed_source)
    {
        // Each bus bit has its own source tree. A failed Repair releases only
        // that driver's Takeoff, retained islands, Grounding and Fanouts.
        const size_t queued = unrouteSourceTreeImpl(net, from, from_port, restart,
            /*fanout=*/false, /*include_empty_bindings=*/true, /*repair_cuts=*/false);
        PNR_LOG1("ROUT", "Repair unrouted source='{}' port='{}' net='{}' queued_tasks={}",
                 from->makeName(FULL_NAME_LIMIT), from_port, net.makeName(FULL_NAME_LIMIT), queued);
        return;
    }

    fpga::unrouteNet(net);
    const size_t before = constant_repair_todo.size();
    for (const auto &binding : net.routes)
    {
        if (netBindingIsVoid(net, binding) || !binding.from || !binding.to || binding.route_name.empty())
            continue;
        constant_repair_todo.push_back(RouteTask{
            .from = binding.from, .to = binding.to, .net = &net,
            .from_port = binding.from_port, .to_port = binding.to_port,
            .net_name = binding.route_name, .distributed_one = net.distributed_one});
    }
    PNR_LOG1("ROUT", "Repair unrouted net='{}' queued_tasks={}", net.makeName(FULL_NAME_LIMIT),
             constant_repair_todo.size() - before);
}
// Release a failed physical source tree or distributed Const net and queue its loads.
// Called by BlockingRouteRepair::constRepair(), queueRepairRestart() and routeConstantTasksImmediately(), with calls in 7.8_restore_takeoff_after_failed_repair.cpp and 7.9_pending_generic_before_sibling.cpp.

// Remove every routed branch that starts from the same physical source pin.
// Used in moving_test.cpp.
// Counts depend on the binding records associated with each candidate net.
//
// Logical aliases are indexed together, then rebuilt as one seed and fanouts.
size_t RouteDesign::sourceTreeRouteCount(rtl::Net &seed_net, rtl::Inst *from,
                                         const std::string &from_port) const
{
    if (!from || from_port.empty())
    {
        return 0;
    }

    size_t count = 0;
    auto indexed = source_route_nets.find(sourceRouteKey(from, from_port));
    if (indexed == source_route_nets.end())
    {
        for (const rtl::NetRouteBinding &binding : seed_net.routes)
        {
            count += samePhysicalSource(binding.from, binding.from_port, from,
                                        from_port);
        }

        return count;
    }

    for (const rtl::Net *net : indexed->second)
    {
        if (!net)
        {
            continue;
        }

        for (const rtl::NetRouteBinding &binding : net->routes)
        {
            count += samePhysicalSource(binding.from, binding.from_port, from,
                                        from_port);
        }

    }

    return count;
}


// Unroute a relocated source and queue its sinks while preserving active parent connections.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::prepareRouteTaskEndpoints() and moveTrunkSink(), with calls in grounding_preemption.cpp and
// moving_test.cpp.
// Each enclosing repair scope has a separate requester that may own the source already.
size_t RouteDesign::unrouteSourceTree(rtl::Net &seed_net, rtl::Inst *from,
                                      const std::string &from_port,
                                      std::vector<RouteTask> *tasks,
                                      bool fanout, bool include_empty_bindings,
                                      bool repair_cuts)
{
    if (!from || from_port.empty())
    {
        return 0;
    }

    // An inner repair must not rebuild a source tree already used by a
    // published requesting connection on the stack.
    if (active_route_repair)
        for (auto *outer = active_route_repair->previous; outer;
             outer = outer->previous)
            if (samePhysicalSource(from, from_port, outer->request.from,
                                   outer->request.from_port) &&
                routeTaskIsComplete(outer->request))
                return 0;

    return unrouteSourceTreeImpl(seed_net, from, from_port, tasks, fanout,
                                include_empty_bindings, repair_cuts);
}

// Release the driver's bindings across logical aliases and queue its sinks.
// Called by unrouteSourceTree() and unrouteFailedRepair().
size_t RouteDesign::unrouteSourceTreeImpl(rtl::Net &seed_net, rtl::Inst *from,
                                         const std::string &from_port,
                                         std::vector<RouteTask> *tasks, bool fanout,
                                         bool include_empty_bindings, bool repair_cuts)
{
    indexSourceRoute(&seed_net, from, from_port);
    auto indexed = source_route_nets.find(sourceRouteKey(from, from_port));
    PNR_ASSERT(indexed != source_route_nets.end(),
               "missing source-tree index for '{}'/'{}'", from->makeName(),
               from_port);
    std::vector<rtl::Net *> nets = indexed->second;
    if (nets.empty())
    {
        nets.push_back(&seed_net);
    }

    size_t unrouted = 0;
    bool generic_task_added = fanout;
    std::vector<fpga::NetRouteRef> source_routes;
    std::vector<RouteTask> source_tasks;
    for (rtl::Net *net : nets)
    {
        if (!net || net->distributed_source != seed_net.distributed_source)
        {
            continue;
        }

        std::vector<size_t> route_indices;
        std::vector<RouteTask> net_tasks;
        for (size_t route_index = 0; route_index < net->routes.size();
             ++route_index)
        {
            rtl::NetRouteBinding &binding = net->routes[route_index];
            bool source_matches = samePhysicalSource(
                binding.from, binding.from_port, from, from_port);
            if (!source_matches)
            {
                continue;
            }

            if (!binding.from || !binding.to || binding.route_name.empty())
            {
                continue;
            }

            std::vector<Wire> *route = fpga::routeBindingStorage(binding);
            bool owns_route = route && !route->empty();
            if (owns_route)
            {
                route_indices.push_back(route_index);
                source_routes.push_back(fpga::NetRouteRef{net, route_index});
            }

            // Basic already holds every empty sibling in its deferred Fanout
            // queue; only bindings that owned physical state need another
            // scheduler task.
            if (netBindingIsVoid(*net, binding) || (!include_empty_bindings && !owns_route))
            {
                continue;
            }

            net_tasks.push_back(RouteTask{.from = binding.from,
                                          .to = binding.to,
                                          .net = net,
                                          .from_port = binding.from_port,
                                          .to_port = binding.to_port,
                                          .net_name = binding.route_name,
                                          .fanout = true});
        }

        if (route_indices.empty() && net_tasks.empty())
        {
            continue;
        }

        bool removes_watched_route = false;
        std::string watched_path_before;
        for (size_t route_index : route_indices)
        {
            if (route_index >= net->routes.size())
            {
                continue;
            }

            rtl::NetRouteBinding &binding = net->routes[route_index];
            if (!routeDebugMatches("SCALEPNR_DEBUG_INVALIDATION_NET",
                                   binding.route_name))
            {
                continue;
            }

            removes_watched_route = true;
            if (std::vector<Wire> *route = fpga::routeBindingStorage(binding))
            {
                for (const std::string &node : routeTreeNodes(*route))
                {
                    if (!watched_path_before.empty())
                    {
                        watched_path_before += "->";
                    }

                    watched_path_before += node;
                }

            }

        }

        if (removes_watched_route)
        {
            PNR_LOG1(
                "ROUT",
                "routeDesign invalidation trace: unrouteSourceTree removing "
                "watched "
                "source='{}'/'{}', active_culprit='{}', "
                "culprit_from='{}'/'{}', "
                "culprit_to='{}'/'{}', fanout={}, routes={}, watched_path={}",
                from->makeName(FULL_NAME_LIMIT), from_port,
                debug_active_route_task_valid ? debug_active_route_task.net_name
                                              : std::string("<scheduler>"),
                debug_active_route_task_valid && debug_active_route_task.from
                    ? debug_active_route_task.from->makeName(FULL_NAME_LIMIT)
                    : std::string{},
                debug_active_route_task_valid
                    ? debug_active_route_task.from_port
                    : std::string{},
                debug_active_route_task_valid && debug_active_route_task.to
                    ? debug_active_route_task.to->makeName(FULL_NAME_LIMIT)
                    : std::string{},
                debug_active_route_task_valid ? debug_active_route_task.to_port
                                              : std::string{},
                fanout, route_indices.size(), watched_path_before);
        }

        source_tasks.insert(source_tasks.end(),
                            std::make_move_iterator(net_tasks.begin()),
                            std::make_move_iterator(net_tasks.end()));
    }

    // Release the complete indexed source tree in one operation. No branch from
    // this physical source remains to own a shared prefix.
    bool route_state_changed = fpga::unrouteSourceRouteTree(source_routes);
    if (route_state_changed && repair_cuts && canCutRoutes())
        for (const auto &cut : source_routes)
            rememberCutRoute(*cut.net, cut.binding_index);

    // Requeue bindings even when an earlier cleanup already emptied their
    // route.
    unrouted += pnr::enqueueInvalidatedSourceTreeTasks(
        source_tasks, generic_task_added, route_state_changed,
        [&](RouteTask &next_task)
        {
            if (tasks)
            {
                return appendUniqueRouteTask(*tasks, next_task);
            }

            return routeWasCut(next_task) ||
                   enqueueRouteTask(next_task, pending_route_todo);
        });
    return unrouted;
}


// Decide whether this task should emit deadline or net-filtered diagnostics.
// Called by RouteDesign::logRouteTaskDecision(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::routeDesign(), RouteDesign::routeDistributedLocalTask(),
// RouteDesign::routeNetTaskImpl() and RouteDesign::routeTaskBatch(), with calls in moving_test.cpp.
bool RouteDesign::routeTaskDebugMatches(const RouteTask &task) const
{
    if (route_deadline_diagnostics)
        return true;
    if (!routeDebugEnabled("SCALEPNR_DEBUG_TASK_NET"))
    {
        return false;
    }

    return routeDebugMatches("SCALEPNR_DEBUG_TASK_NET", task.net_name) ||
           routeDebugMatches("SCALEPNR_DEBUG_TASK_NET", task.from_port) ||
           routeDebugMatches("SCALEPNR_DEBUG_TASK_NET", task.to_port) ||
           (task.from &&
            routeDebugMatches("SCALEPNR_DEBUG_TASK_NET",
                              task.from->makeName(FULL_NAME_LIMIT))) ||
           (task.to && routeDebugMatches("SCALEPNR_DEBUG_TASK_NET",
                                         task.to->makeName(FULL_NAME_LIMIT)));
}

// Log the routing decision together with the task's seed and binding state.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::moveInputSources(),
// RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::prepareFanoutBatchTask(), RouteDesign::routeDesign(), RouteDesign::routeNetTaskImpl() and
// RouteDesign::routeTaskBatch().
void RouteDesign::logRouteTaskDecision(const char *phase, const RouteTask &task,
                                       const std::string &detail) const
{
    if (!routeTaskDebugMatches(task))
    {
        return;
    }

    const bool has_seed =
        task.from && hasCompleteSourceExitBinding(*task.from, task.from_port);
    const std::vector<Wire> *existing_route =
        findBoundRoute(task.net, task.from, task.to, task.from_port,
                       task.to_port, task.net_name);
    PNR_LOG1("ROUT",
             "routeDesign task debug: phase={}, net='{}', from='{}' type='{}' "
             "port='{}' tile=({},{})/{}, to='{}' type='{}' port='{}' "
             "tile=({},{})/{}, "
             "fanout={}, attempt={}, has_source_exit={}, "
             "route(size={},xbars={},complete={}), "
             "queues(basic={},fanout={},pending={},moving={}){}{}",
             phase ? phase : "", task.net_name,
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
             task.to ? task.to->pos : -1, task.fanout, task.attempt, has_seed,
             existing_route ? existing_route->size() : 0,
             routeCrossbarFragments(existing_route),
             existing_route && routeIsComplete(*existing_route),
             route_todo.size(), fanout_route_todo.size(),
             pending_route_todo.size(), moving_deferred_todo.size(),
             detail.empty() ? "" : ", detail=", detail);
}

// Walk the instance connections to collect the routing tasks for this run.
// Called by RouteDesign::collectRouteTasks() and RouteDesign::routeDesign(), with calls in multi_clock.cpp.
void RouteDesign::collectRouteTasks(rtl::Inst &inst, RegBunch *bunch)
{
    if (inst.pnr_pending)
        return;
    if (inst.mark == travers_mark)
    {
        return;
    }

    inst.mark = travers_mark;

    for (auto &conn : std::ranges::views::reverse(inst.conns))
    {
        rtl::Conn *curr = &conn;
        if (curr->port_ref->type != rtl::Port::PORT_IN)
        {
            continue;
        }

        if (tech->check_clocked(curr->inst_ref->cell_ref->type,
                                curr->port_ref->name))
        {
            continue;
        }

        curr = curr->follow();
        if (!curr || !curr->inst_ref->cell_ref->module_ref->is_blackbox ||
            curr->port_ref->is_global)
        {
            continue;
        }

        rtl::Inst *source_inst = curr->inst_ref.peer;
        if (source_inst && source_inst->pnr_pending)
            continue;
        std::string source_port_name = curr->port_ref->makeName();
        std::string source_key = sourceRouteKey(source_inst, source_port_name);
        rtl::Net *net = findNetByDesignator(inst, conn.port_ref->designator);
        std::string route_name = conn.makeNetName(nullptr, FULL_NAME_LIMIT);
        rtl::NetRouteBinding *completed_binding =
            net && source_inst
                ? findNetRouteBinding(*net, *source_inst, inst,
                                      source_port_name,
                                      conn.port_ref->makeName(), route_name)
                : nullptr;
        if (completed_binding)
        {
            const std::vector<Wire> *completed_route =
                fpga::routeBindingStorage(*completed_binding);
            if (completed_route && routeIsComplete(*completed_route))
            {
                indexSourceRoute(net, source_inst, source_port_name);
                source_route_marks.insert(source_key);
                collectRouteTasks(*curr->inst_ref.peer, nullptr);
                continue;
            }

        }

        if (net && net->designatorIsVoid(conn.port_ref->designator))
        {
            if (source_inst)
            {
                source_route_marks.insert(source_key);
            }

            collectRouteTasks(*curr->inst_ref.peer, nullptr);
            continue;
        }

        RouteTask task{.from = source_inst,
                       .to = &inst,
                       .net = net,
                       .from_port = source_port_name,
                       .to_port = conn.port_ref->makeName(),
                       .net_name = route_name,
                       .fanout = false};
        indexSourceRoute(net, source_inst, source_port_name);
        if (source_inst && source_route_marks.contains(source_key))
        {
            task.fanout = true;
            logRouteTaskDecision(
                "collect.defer_fanout", task,
                "source already marked before this task was collected");
            fanout_route_todo.push_back(std::move(task));
        }

        else
        {
            if (source_inst)
            {
                source_route_marks.insert(source_key);
            }

            logRouteTaskDecision("collect.seed_basic", task,
                                 "first task collected for this source");
            route_todo.push_back(std::move(task));
        }

        collectRouteTasks(*curr->inst_ref.peer, nullptr);
    }

    if (bunch)
    {
        for (auto &subbunch : bunch->sub_bunches)
        {
            collectRouteTasks(*subbunch.reg, &subbunch);
        }

    }

}

bool RouteDesign::routeTaskOrFail(RouteTask &task, std::string_view stage,
                                  int attempt_budget, bool hard_failure,
                                  bool allow_source_move, bool defer_soft_failure)
{
    if (route_stage_failed)
        return false;
    canonicalizeRouteTaskSource(task);
    if (routeTaskIsComplete(task))
    {
        task.search.clear();
        ++route_stats.already_complete;
        return true;
    }

    bool released_trunk = allow_source_move && hard_failure && moving_stage &&
                          !moving_trunks_stage && movingTrunkWasReleased(task);
    BlockingRouteRepair repair(*this, task, hard_failure);
    const auto moving_repair_queued = [&]
    {
        return (moving_stage || moving_trunks_stage) && repairRestartQueued(task);
    };
    // Detect when failed GAP Repair replaced this Moving task with a fresh retry.
    // Called only by routeTaskOrFail().

    struct FlagScope
    {
        bool &value;
        bool saved;

        // Restore the previous router flag on scope exit.
        // Called on scope exit in RouteDesign::routeTaskOrFail().
        ~FlagScope()
        {
            value = saved;
        }

    } scope{complete_routes_only, complete_routes_only};

    complete_routes_only = true;
    route_recursion_budget = std::max(1, attempt_budget);
    route_changed = false;
    route_progress = false;
    if (routeStageSearchCancelled())
    {
        // The enclosing source move owns this bounded input work and will
        // unroute and queue it. Do not throw before its deferral path can run.
        if (InputRepairBudget::stopped())
            return false;
        failRouting(&task,
                    std::string(stage) + ": cancelled before task completion",
                    fpga::CB_NODE_LOCAL, -1, hard_failure);
        return false;
    }

    bool task_complete = false;
    {
        FlagScope free_scope{route_preemption_enabled,
                             route_preemption_enabled};
        rtl::Inst *target = movingPlacementTarget(task.to);
        // Whole-task dispatch must not cut transit before the destination mover
        // can inspect free placements. Nested wire-only and source moves keep
        // their existing policy, and relocation below restores normal
        // preemption.
        const bool free_destination_probe =
            allow_source_move && hard_failure && moving_stage && !moving_trunks_stage &&
            target && target->tile.peer && !isIoBuffer(*target, Tech::current().buffers_ports);
        if (free_destination_probe)
            route_preemption_enabled = false;
        // Reserve work for either sink relocation or a released trunk's backward Takeoff.
        const auto placed_probe =
            free_destination_probe && (released_trunk ||
                                       !target->outline.fixed || target->pnr_completed ||
                                       target->pnr_reopened)
                ? MovingForwardProbe::before_endpoint_relocation
                : MovingForwardProbe::normal;
        for (;;)
        {
            const auto *before =
                findBoundRoute(task.net, task.from, task.to, task.from_port,
                               task.to_port, task.net_name);
            const size_t before_size = before ? before->size() : 0;
            const bool was_fanout = task.fanout;
            const int before_budget = route_recursion_budget;
            const auto before_backsteps = route_stats.backstep_success;
            if (routeNetTask(task, 0, placed_probe))
            {
                task_complete = true;
                break;
            }

            const auto *after =
                findBoundRoute(task.net, task.from, task.to, task.from_port,
                               task.to_port, task.net_name);
            const size_t after_size = after ? after->size() : 0;
            // A private backstep/branch discard is an internal DFS operation,
            // not exhaustion of this connection. Continue the SAME task while
            // fabric strictly shrinks and its original attempt budget still has
            // room. Moving can pop a known-exhausted private level without
            // spending a forward retry. A failed search without that progress
            // is not retried here.
            const bool popped_dead_level =
                moving_stage &&
                route_stats.backstep_success > before_backsteps &&
                route_recursion_budget == before_budget;
            if (moving_repair_queued() || !was_fanout || !task.fanout || before_size == 0 ||
                after_size >= before_size || route_recursion_budget <= 0 ||
                (route_recursion_budget >= before_budget &&
                 !popped_dead_level) ||
                routeStageSearchCancelled())
                break;
            PNR_LOG1("ROUT",
                     "Whole task resumes fanout backtracking: net='{}', "
                     "fragments={}->{}, budget_remaining={}",
                     task.net_name, before_size, after_size,
                     route_recursion_budget);
        }

    }

    // Search backward from Grounding for a released trunk, blocked Takeoff or fixed sink.
    // A Fanout can reopen a sink admitted by Outline and branch forward from its trunk.
    bool frozen_destination = false;
    bool blocked_takeoff = false;
    if (!task_complete && allow_source_move && hard_failure && moving_stage &&
        !moving_trunks_stage && !moving_repair_queued())
    {
        blocked_takeoff = !moving_focus_inst && movingSourceNeedsRelocation(task);
        rtl::Inst *target = movingPlacementTarget(task.to);
        const bool can_reopen_fanout = target && task.fanout &&
            (target->pnr_completed || target->pnr_reopened);
        frozen_destination = target && target->tile.peer &&
                             (((target->outline.fixed || target->pnr_completed) && !can_reopen_fanout) ||
                              isIoBuffer(*target, Tech::current().buffers_ports));
        if ((frozen_destination || released_trunk) && moving_focus_inst)
        {
            rtl::Inst *source = pnr::movingSourcePlacementTarget(
                task.from,
                [](rtl::Inst *endpoint) -> rtl::Inst *
                {
                    rtl::Inst *owner = nullptr;
                    std::string port;
                    return endpoint && passthroughInputSourceEndpoint(
                                           *endpoint, owner, port)
                               ? owner
                               : nullptr;
                });
            const bool focused_driver = moving_focus_inst == source;
            frozen_destination &= focused_driver;
            released_trunk &= focused_driver;
        }

    }

    if (!task_complete && allow_source_move && hard_failure && moving_stage &&
        (moving_trunks_stage || frozen_destination || blocked_takeoff || released_trunk) &&
        !moving_repair_queued() && !routeStageSearchCancelled())
    {
        bool retryable = false, source_moved = false;
        size_t prefixes_released = 0;
        std::string reason;
        route_recursion_budget = std::max(1, attempt_budget);
        task_complete = routeWithDriverMoving(
            task, nullptr, &reason, &prefixes_released, &source_moved,
            &retryable);
        if (task_complete)
        {
            PNR_ASSERT(routeTaskIsComplete(task),
                       "whole-task source routing returned an unfinished connection");
            task.search.clear();
            route_changed = route_progress = true;
            PNR_LOG1("ROUT", "Whole task source relocation completed: net='{}'",
                     task.net_name);
        }

        else
        {
            PNR_LOG1(
                "ROUT",
                "Whole task source relocation exhausted: net='{}', reason={}",
                task.net_name, reason);
        }

    }

    // Failed incident work can belong to a preempted victim, not just the
    // focused cell. Exhausting its wires does not exhaust its placements.
    // allow_source_move marks top-level routing; nested wire-only probes must
    // still never start another relocation inside an active candidate move.
    if (!task_complete && allow_source_move && hard_failure && moving_stage &&
        !moving_trunks_stage && !moving_repair_queued() && !routeStageSearchCancelled())
    {
        rtl::Inst *target = movingPlacementTarget(task.to);
        if (target && target->tile.peer && !isIoBuffer(*target, Tech::current().buffers_ports))
        {
            std::vector<RouteTask> affected;
            std::string reason;
            route_recursion_budget = std::max(1, attempt_budget);
            task_complete = routeWithSinkMoving(task, &affected, &reason, false);
            // Initial work discovered by the move still uses the scheduler.
            // Cut bindings are repaired by this requesting task.
            for (const RouteTask &replacement : affected)
                if (!routeWasCut(replacement))
                    enqueueRouteTask(replacement, pending_route_todo);
            PNR_LOG1(
                "ROUT",
                "Whole task destination relocation: net='{}', complete={}, "
                "affected={}, reason='{}'",
                task.net_name, task_complete, affected.size(), reason);

            // Once the sink scan exhausts, prove the same placed endpoints
            // forward or backward before rejecting the active connection.
            if (!task_complete && route_preemption_enabled &&
                !moving_repair_queued() && !routeStageSearchCancelled())
            {
                task_complete = traceMovingConnection(*this, task, true);
                if (!task_complete && !moving_repair_queued() && !routeStageSearchCancelled())
                    task_complete = routeWithDriverMoving(
                        task, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                        /*fixed_endpoints=*/true);
                PNR_LOG1("ROUT", "Whole task placed recovery: net='{}', complete={}",
                         task.net_name, task_complete);
            }
            if (task_complete)
            {
                const auto *finished =
                    findBoundRoute(task.net, task.from, task.to, task.from_port,
                                   task.to_port, task.net_name);
                PNR_ASSERT(finished && routeIsComplete(*finished),
                           "whole-task placed recovery or destination routing returned an "
                           "unfinished connection");
                task.search.clear();
                route_changed = route_progress = true;
            }

        }

    }

    task_complete = repair.finish(task_complete);
    if (route_stage_failed)
        return false;

    if (!task_complete && moving_repair_queued() && !routeStageSearchCancelled())
    {
        task.remove_after_pass = true;
        noteRouteTaskRetired();
        return false;
    }

    if (!task_complete)
    {
        if (InputRepairBudget::stopped())
            return false;
        const auto *retained =
            findBoundRoute(task.net, task.from, task.to, task.from_port,
                           task.to_port, task.net_name);
        const size_t binding_index =
            task.net
                ? task.net
                      ->findRouteBinding(task.from, task.to, task.from_port,
                                         task.to_port, task.net_name)
                      .index
                : std::numeric_limits<size_t>::max();
        PNR_LOG("ROUT",
                "Unfinished task state: net='{}', fanout={}, attempt={}, "
                "branch_attempt={}, branch_offset={}, budget_remaining={}, "
                "changed={}, progress={}, binding_index={}, "
                "storage_present={}, retained={}, gaps={}, "
                "source_placed={}, source_pending={}, sink_placed={}, "
                "sink_pending={}, "
                "source_fixed={}, source_completed={}, sink_fixed={}, "
                "sink_completed={}",
                task.net_name, task.fanout, task.attempt,
                task.fanout_branch_attempt, task.fanout_branch_offset,
                route_recursion_budget, route_changed, route_progress,
                binding_index, retained != nullptr,
                retained ? retained->size() : 0,
                retained && fpga::hasRouteGaps(*retained),
                task.from && task.from->tile.peer,
                task.from && task.from->pnr_pending,
                task.to && task.to->tile.peer, task.to && task.to->pnr_pending,
                task.from && task.from->outline.fixed,
                task.from && task.from->pnr_completed,
                task.to && task.to->outline.fixed,
                task.to && task.to->pnr_completed);
        if (task.net && binding_index < task.net->routes.size())
        {
            const auto &binding = task.net->routes[binding_index];
            PNR_LOG("ROUT",
                    "Unfinished task binding storage: route_id={}, "
                    "owner_present={}, "
                    "route_index={}, owner_slots={}",
                    binding.route_id, binding.owner != nullptr,
                    binding.route_index,
                    binding.owner ? binding.owner->wires.size() : 0);
        }

        const bool continuing_stage =
            defer_soft_failure && !hard_failure && !routeStageSearchCancelled();
        const bool during_fanouts = fanout_stage || route_progress_stage == FANOUT_STAGE_INDEX;
        // A fresh Generic restart may fail during Fanouts. The Fanout handoff
        // looks for its replacement trunk in the deferred Moving trunk queue.
        const bool defer_fanout = during_fanouts && task.fanout;
        const char *detail =
            route_stage_deadline_expired
                ? ": stage deadline expired during task"
            : route_stage_watchdog_expired
                ? ": progress watchdog cancelled task"
            : hard_failure
                ? ": current connection did not finish; no task/stage handoff"
            : continuing_stage && defer_fanout
                ? ": current connection did not finish; queued for Moving destinations"
            : continuing_stage && during_fanouts && retained && !retained->empty()
                ? ": trunk continuation did not finish; connected prefix retained for Moving"
            : continuing_stage && during_fanouts
                ? ": replacement trunk did not finish; queued before waiting Fanouts"
            : continuing_stage
                ? ": current connection did not finish; queued for Moving Trunks"
                : ": current connection did not finish; stage handoff";
        failRouting(&task, std::string(stage) + detail, fpga::CB_NODE_LOCAL, -1,
                    hard_failure, continuing_stage);
        if (continuing_stage)
        {
            auto &deferred = defer_fanout ? moving_destination_todo : moving_deferred_todo;
            deferred.push_back(task);
            task.remove_after_pass = true;
            noteRouteTaskRetired();
        }
        return false;
    }

    return true;
}
// Complete a task through placed routing or eligible endpoint moves, or retire its stale copy after a Moving GAP restart.
// Called by RouteDesign::routeDesign(), RouteDesign::routeInstTask() and RouteDesign::routeTaskBatch(), with
// calls in 7.21_moving_keeps_driver_probe_after_retained_limit.cpp, 7.26_moving_recovers_placed_fanout.cpp,
// 7.29_moving_recovers_placed_generic.cpp, 7.35_moving_rechecks_occupied_endpoints_backward.cpp,
// 7.4_moving_destination_to_io.cpp, 7.6_unattempted_fanout_at_placed_sink.cpp,
// 7.7_nested_trunk_displaced_fanout.cpp, 7.8_restore_takeoff_after_failed_repair.cpp, arena_test.cpp, basic_transit_local.cpp, fanout_local_trunk.cpp,
// fanout_numeric_grounding.cpp, fanout_numeric_seed.cpp, fanout_transit_local.cpp, moving_foreign_victim.cpp,
// moving_incident_retry.cpp, moving_test.cpp, source_boundary_restarts.cpp, source_candidate_inputs.cpp,
// source_input_branch_preemption.cpp and source_input_preemption.cpp.

// Keep a stale scheduler copy from running while its fresh Repair restart is queued.
// Used by both stage dispatchers, queueRepairRestart(), and BlockingRouteRepair::finish().
bool RouteDesign::repairRestartQueued(const RouteTask &task) const
{
    return std::any_of(repair_restart_todo.begin(), repair_restart_todo.end(),
                       [&](const RouteTask &queued) { return sameRouteTask(task, queued); });
}

// Dispatch each cut binding once, deferring repeated cuts and work outside the Moving focus.
// Called by routeDesign() and routeReleasedTransit(), with calls in 4.2_docking_driver_preemption.cpp,
// 5.1_repair_after_cut.cpp, 5.7_repair_restarts_after_success.cpp, 5.8_repair_defers_external_moving_restart.cpp,
// 8.7_moving_trunks_bounds_fixed_forward_probe.cpp, destination_output_island.cpp, fanout_numeric_grounding.cpp,
// moving_input_peer_scope.cpp, moving_source_exit_preemption.cpp, moving_test.cpp,
// source_boundary_restarts.cpp and source_input_preemption.cpp.
// Each physical binding needs a separate trace, which can enqueue further bindings.
RouteDesign::RouteBatchResult RouteDesign::routeRepairRestarts(
    std::string_view stage, int attempt_budget, bool moving, std::vector<RouteTask> *deferred,
    std::vector<RouteTask> &moving_source_retries, MovingStageState<RouteTask> *moving_state)
{
    RouteBatchResult result;
    using TaskKey = std::tuple<rtl::Net *, rtl::Inst *, rtl::Inst *, std::string, std::string, std::string>;
    absl::flat_hash_set<TaskKey> attempted;
    for (size_t index = 0; index < repair_restart_todo.size(); ++index)
    {
        // Routing this task can append another victim to the queue.
        RouteTask task = std::exchange(repair_restart_todo[index], {});
        canonicalizeRouteTaskSource(task);
        const auto stale = [&](const RouteTask &other) { return sameRouteTask(task, other); };
        for (auto *queue : {&route_todo, &pending_route_todo, &fanout_route_todo,
                            &moving_destination_todo, &moving_deferred_todo, &moving_source_retries})
            std::erase_if(*queue, stale);

        task.fanout = task.from && sourceTreeHasCompleteExit(*task.from, task.from_port);
        if (moving && !moving_trunks_stage && moving_state && moving_focus_inst &&
            !taskMatchesMovingFocus(*moving_state, task))
        {
            if (routeTaskDebugMatches(task))
                PNR_LOG1("ROUT", "Moving defers Repair restart: net='{}', focus='{}'",
                         task.net_name, moving_focus_inst->makeName(FULL_NAME_LIMIT));
            moving_deferred_todo.push_back(std::move(task));
            continue;
        }

        if (!attempted.emplace(task.net, task.from, task.to, task.from_port,
                               task.to_port, task.net_name).second)
        {
            if (routeTaskIsComplete(task))
                continue;
            PNR_LOG1("ROUT", "Repair restart deferred after another cut: stage='{}', net='{}'",
                     stage, task.net_name);
            if (deferred)
            {
                auto &next_stage = task.fanout && inFanoutRoutingStage()
                    ? moving_destination_todo : moving_deferred_todo;
                next_stage.push_back(std::move(task));
            }
            else
                pending_route_todo.push_back(std::move(task));
            continue;
        }

        ++result.attempted;
        if (routeTaskOrFail(task, stage, attempt_budget, moving, moving, deferred != nullptr))
        {
            ++result.completed;
            noteRouteTaskRetired();
        }
        else if (!task.remove_after_pass || route_stage_failed)
        {
            result.failed = true;
            // Preserve the current connection and any remaining work for the
            // scheduler's stage failure or handoff.
            route_todo.insert(route_todo.begin(), std::move(task));
            route_todo.insert(route_todo.end(), std::make_move_iterator(repair_restart_todo.begin() + index + 1),
                              std::make_move_iterator(repair_restart_todo.end()));
            break;
        }

    }

    repair_restart_todo.clear();
    return result;
}

// Dispatch a batch of connections and keep routing after deferring an ordinary soft failure.
// Used by routeDesign(), Moving, and routing regression tests.
RouteDesign::RouteBatchResult
RouteDesign::routeTaskBatch(RouteTaskMode mode, std::vector<RouteTask> &tasks,
                            size_t task_limit, int recursion_limit,
                            bool allow_source_move)
{
    RouteBatchResult result;
    result.before = result.after = tasks.size();
    // Reject repeat dispatch before queue indexing, scope resets, or lease
    // changes. This also protects callers that catch a hard failure's
    // exception.
    if (route_stage_failed)
    {
        result.failed = true;
        return result;
    }

    // A batch is one routing pass; preemption suppression must not leak into
    // the next pass.
    resetPassPreemptionState();
    size_t attempted_this_batch = 0;

    // Index pending Generic sources once per pass; scanning the full task queue
    // for every fanout is quadratic on large requeued Moving queues.
    auto moving_pending_seed_sources =
        collectMovingSeedSources(tasks, mode == RouteTaskMode::Moving);

    auto watched_route = [&]() -> std::vector<Wire> *
    {
        if (!debug_route_watch.initialized)
        {
            return nullptr;
        }

        RouteTask &watched = debug_route_watch.task;
        return findBoundRoute(watched.net, watched.from, watched.to,
                              watched.from_port, watched.to_port,
                              watched.net_name);
    };

    auto watched_path = [&](const std::vector<Wire> *route)
    {
        std::string path;
        if (!route)
        {
            return path;
        }

        for (const std::string &node : routeTreeNodes(*route))
        {
            if (!path.empty())
            {
                path += "->";
            }

            path += node;
        }

        return path;
    };

    auto mode_name = [&]()
    {
        switch (mode)
        {
        case RouteTaskMode::Constant:
            return "Constant";
        case RouteTaskMode::Generic:
            return "Generic";
        case RouteTaskMode::Fanout:
            return "Fanout";
        case RouteTaskMode::Moving:
            return "Moving";
        }

        return "Unknown";
    };

    // Generic/Fanout work inside a Moving stage is still mandatory incident
    // routing.
    const bool hard_failure = mode == RouteTaskMode::Moving ||
                              mode == RouteTaskMode::Constant || moving_stage ||
                              moving_trunks_stage || moving_focus_inst;
    const bool defer_soft_failure = mode == RouteTaskMode::Fanout || mode == RouteTaskMode::Generic;
    const bool moving_fanouts = mode == RouteTaskMode::Moving &&
                               route_progress_stage == route_detail::MOVING_DESTINATIONS_STAGE_INDEX;

    for (auto it = tasks.begin(); it != tasks.end();)
    {
        if (moving_fanouts && !repair_restart_todo.empty())
            break;
        canonicalizeRouteTaskSource(*it);
        if (repairRestartQueued(*it))
        {
            it->remove_after_pass = true;
            noteRouteTaskRetired();
            ++it;
            continue;
        }

        // Inspect live state before deferral, source-tree reset, or any
        // relocation. Retirement costs no routing attempt and must not skip
        // incomplete siblings.
        if (routeTaskIsComplete(*it))
        {
            it->search.clear();
            it->remove_after_pass = true;
            // An inner operation may have completed this seed after batch
            // indexing.
            if (mode == RouteTaskMode::Moving && !it->fanout)
            {
                moving_pending_seed_sources.erase(
                    sourceRouteKey(it->from, it->from_port));
            }

            ++route_stats.already_complete;
            ++result.completed;
            ++result.active;
            ++it;
            continue;
        }

        if (routeStageSearchCancelled())
        {
            if (InputRepairBudget::stopped())
            {
                result.failed = true;
                break;
            }

            failRouting(&*it, std::string(mode_name()) + ": task cancelled",
                        fpga::CB_NODE_LOCAL, -1, hard_failure);
            result.failed = true;
            break;
        }

        if (attempted_this_batch >= task_limit)
        {
            std::rotate(tasks.begin(), it, tasks.end());
            break;
        }

        BlockingRouteRepair repair(*this, *it, hard_failure);
        if (it->net && it->net->distributed_source)
        {
            PNR_ASSERT(pnr::constantTaskModeIsValid(
                           mode == RouteTaskMode::Constant, true),
                       "distributed route '{}' escaped the Const routing stage",
                       it->net_name);
            // Every constant destination owns an independent local physical
            // root.
            it->fanout = false;
            // Reconstructed Moving/repair tasks resolve source polarity from
            // the stable net rather than an aggregate-constructor default.
            it->distributed_one = it->net->distributed_one;
        }

        else
        {
            PNR_ASSERT(pnr::constantTaskModeIsValid(
                           mode == RouteTaskMode::Constant, false),
                       "ordinary route '{}' entered the Const routing stage",
                       it->net_name);
        }

        if (pnr::movingFanoutWaitsForSourceSeed(
                mode == RouteTaskMode::Moving, it->fanout,
                mode == RouteTaskMode::Moving &&
                    movingSourceSeedPending(moving_pending_seed_sources, *it)))
        {
            pending_route_todo.push_back(*it);
            ++result.deferred_fanout;
            it->remove_after_pass = true;
            ++it;
            continue;
        }

        if (!it->from || !it->to)
        {
            failRouting(&*it,
                        std::string(mode_name()) + ": missing task endpoint");
        }

        if (mode == RouteTaskMode::Fanout &&
            !prepareFanoutBatchTask(*it, result))
        {
            ++it;
            continue;
        }

        ++attempted_this_batch;
        ++result.attempted;
        const bool initializes_invalidation_watch =
            routeDebugMatches("SCALEPNR_DEBUG_INVALIDATION_NET",
                              it->net_name) ||
            routeDebugMatches("SCALEPNR_DEBUG_INVALIDATION_NET",
                              it->from->makeName(FULL_NAME_LIMIT)) ||
            routeDebugMatches("SCALEPNR_DEBUG_INVALIDATION_NET",
                              it->to->makeName(FULL_NAME_LIMIT));
        if (!debug_route_watch.initialized && initializes_invalidation_watch)
        {
            debug_route_watch.task = *it;
            debug_route_watch.initialized = true;
            std::vector<Wire> *route = watched_route();
            PNR_LOG1(
                "ROUT",
                "routeDesign invalidation trace: watch initialized net='{}', "
                "from='{}'/'{}', to='{}'/'{}', complete={}, size={}, path={}",
                it->net_name, it->from->makeName(FULL_NAME_LIMIT),
                it->from_port, it->to->makeName(FULL_NAME_LIMIT), it->to_port,
                route && routeIsComplete(*route), route ? route->size() : 0,
                watched_path(route));
        }

        std::vector<Wire> *watched_before_route = watched_route();
        bool watched_complete_before =
            watched_before_route && routeIsComplete(*watched_before_route);
        size_t watched_size_before =
            watched_before_route ? watched_before_route->size() : 0;
        std::string watched_path_before =
            watched_complete_before ? watched_path(watched_before_route)
                                    : std::string{};
        if (mode == RouteTaskMode::Fanout && result.attempted_names.size() < 16)
        {
            result.attempted_names.push_back(it->net_name);
        }

        if (std::getenv("SCALEPNR_TRACE_ROUTE_TASKS"))
        {
            PNR_LOG1(
                "ROUT",
                "routeTaskBatch attempt: mode={}, index={}, remaining={}, "
                "net='{}', from='{}'/'{}' tile=({},{})/{}, to='{}'/'{}' "
                "tile=({},{})/{}, fanout={}, attempt={}",
                mode_name(), attempted_this_batch, tasks.size(), it->net_name,
                it->from->makeName(FULL_NAME_LIMIT), it->from_port,
                it->from->tile.peer ? it->from->tile->coord.x : -1,
                it->from->tile.peer ? it->from->tile->coord.y : -1,
                it->from->pos, it->to->makeName(FULL_NAME_LIMIT), it->to_port,
                it->to->tile.peer ? it->to->tile->coord.x : -1,
                it->to->tile.peer ? it->to->tile->coord.y : -1, it->to->pos,
                it->fanout, it->attempt);
        }

        const int task_attempt_budget = pnr::routeTaskAttemptBudget(
            mode == RouteTaskMode::Generic || mode == RouteTaskMode::Constant,
            route_suffix_depth_limit == 1, recursion_limit);
        route_recursion_budget = task_attempt_budget;
        bool task_complete = false;
        bool task_progress = false;
        bool task_changed = false;
        bool original_fanout = it->fanout;
        if (mode == RouteTaskMode::Generic)
        {
            it->fanout = false;
            moving_pending_seed_sources.insert(
                sourceRouteKey(it->from, it->from_port));
        }

        else if (mode == RouteTaskMode::Fanout && it->fanout)
        {
            // Fanout tasks extend a Generic-routed source tree, including
            // another takeoff from its existing driver output when downstream
            // exits fill.
            logRouteTaskDecision(
                "batch.fanout.assert_source_exit", *it,
                "Fanout mode has an already routed Generic source exit");
            it->fanout = true;
        }

        else if (mode == RouteTaskMode::Moving && it->fanout &&
                 !sourceTreeHasCompleteExit(*it->from, it->from_port))
        {
            logRouteTaskDecision("batch.moving.promote_missing_seed", *it,
                                 "fanout task lost its routed source exit "
                                 "before this Moving attempt");
            it->fanout = false;
        }

        std::vector<Wire> *route_before =
            findBoundRoute(it->net, it->from, it->to, it->from_port,
                           it->to_port, it->net_name);
        size_t route_size_before = route_before ? route_before->size() : 0;
        size_t route_xbars_before = routeCrossbarFragments(route_before);
        RouteStats stats_before = route_stats;
        debug_active_route_task = *it;
        debug_active_route_task_valid = true;
        task_complete = repair.finish(routeTaskOrFail(
            *it, mode_name(), task_attempt_budget, hard_failure, allow_source_move,
            defer_soft_failure));
        if (!task_complete)
        {
            debug_active_route_task_valid = false;
            if (it->remove_after_pass && !route_stage_failed)
            {
                ++it;
                continue;
            }
            result.failed = true;
            std::rotate(tasks.begin(), it, std::next(it));
            break;
        }

        task_progress = task_complete || route_progress;
        task_changed = task_changed || task_complete || route_changed;
        if (route_stats.preempt_success != stats_before.preempt_success)
        {
            // A victim may have supplied a cached branch through a shared
            // prefix. Rebuild lazily for the next task from the surviving route
            // bindings.
            fanout_branch_indexes.clear();
        }

        std::vector<Wire> *route_after_for_progress =
            findBoundRoute(it->net, it->from, it->to, it->from_port,
                           it->to_port, it->net_name);
        size_t route_size_after_for_progress =
            route_after_for_progress ? route_after_for_progress->size() : 0;
        if (route_stats.preempt_success != stats_before.preempt_success &&
            envFlagEnabled("SCALEPNR_ROUTE_PREEMPT_AUDIT"))
        {
            PNR_LOG1("ROUT",
                     "PREEMPT_AUDIT_TASK current=\"{}\" mode={} "
                     "task_complete={} bound_complete={} fragments={}->{} "
                     "preemptions={} "
                     "complete_victims={} partial_victims={}",
                     it->net_name, mode_name(), task_complete,
                     route_after_for_progress &&
                         routeIsComplete(*route_after_for_progress),
                     route_size_before, route_size_after_for_progress,
                     route_stats.preempt_success - stats_before.preempt_success,
                     route_stats.preempt_complete_victims -
                         stats_before.preempt_complete_victims,
                     route_stats.preempt_partial_victims -
                         stats_before.preempt_partial_victims);
        }

        debug_active_route_task_valid = false;
        std::vector<Wire> *watched_after_route = watched_route();
        bool watched_complete_after =
            watched_after_route && routeIsComplete(*watched_after_route);
        size_t watched_size_after =
            watched_after_route ? watched_after_route->size() : 0;
        if (watched_complete_before != watched_complete_after ||
            watched_size_before != watched_size_after)
        {
            PNR_LOG1(
                "ROUT",
                "routeDesign invalidation trace: mode={}, culprit net='{}', "
                "from='{}'/'{}', to='{}'/'{}', fanout={}, watched net='{}', "
                "complete {}->{}, size {}->{}, before_path={}, after_path={}",
                mode_name(), it->net_name, it->from->makeName(FULL_NAME_LIMIT),
                it->from_port, it->to->makeName(FULL_NAME_LIMIT), it->to_port,
                it->fanout, debug_route_watch.task.net_name,
                watched_complete_before, watched_complete_after,
                watched_size_before, watched_size_after, watched_path_before,
                watched_path(watched_after_route));
        }

        if (original_fanout && mode == RouteTaskMode::Fanout && it->from &&
                 !sourceTreeHasCompleteExit(*it->from, it->from_port))
        {
            PNR_ASSERT(
                false,
                "Fanout route '{}' invalidated Generic seed from '{}'/'{}' "
                "while routing to '{}'/'{}'",
                it->net_name, it->from->makeName(FULL_NAME_LIMIT),
                it->from_port, it->to->makeName(FULL_NAME_LIMIT), it->to_port);
        }

        else
        {
            it->fanout = original_fanout;
        }

        logRouteTaskDecision(
            "batch.result", *it,
            "complete=" + std::string(task_complete ? "true" : "false") +
                ", progress=" + (task_progress ? "true" : "false") +
                ", changed=" + (task_changed ? "true" : "false") +
                ", mode=" + mode_name());
        if (mode == RouteTaskMode::Generic && !task_complete &&
            !task_progress && !task_changed &&
            route_stats.route_searches == stats_before.route_searches)
        {
            PNR_LOG1(
                "ROUT",
                "routeDesign generic no-search task: net='{}', from='{}' "
                "type='{}' port='{}' tile=({},{})/{}, to='{}' type='{}' "
                "port='{}' tile=({},{})/{}, attempt={}",
                it->net_name,
                it->from ? it->from->makeName(FULL_NAME_LIMIT) : std::string{},
                it->from && it->from->cell_ref.peer ? it->from->cell_ref->type
                                                    : std::string{},
                it->from_port,
                it->from && it->from->tile.peer ? it->from->tile->coord.x : -1,
                it->from && it->from->tile.peer ? it->from->tile->coord.y : -1,
                it->from ? it->from->pos : -1,
                it->to ? it->to->makeName(FULL_NAME_LIMIT) : std::string{},
                it->to && it->to->cell_ref.peer ? it->to->cell_ref->type
                                                : std::string{},
                it->to_port,
                it->to && it->to->tile.peer ? it->to->tile->coord.x : -1,
                it->to && it->to->tile.peer ? it->to->tile->coord.y : -1,
                it->to ? it->to->pos : -1, it->attempt);
        }

        if (mode == RouteTaskMode::Moving && routeTaskDebugMatches(*it))
        {
            std::vector<Wire> *route_after =
                findBoundRoute(it->net, it->from, it->to, it->from_port,
                               it->to_port, it->net_name);
            size_t route_size_after = route_after ? route_after->size() : 0;
            size_t route_xbars_after = routeCrossbarFragments(route_after);
            PNR_LOG1(
                "ROUT",
                "routeDesign moving debug: route task result complete={} "
                "progress={} "
                "changed={} recursions={} net='{}' from='{}'/'{}' to='{}'/'{}' "
                "fanout={} route(size {}->{}, xbars {}->{}) change(failed={}, "
                "busy={}, busy_src={}, busy_dst={}, no_src={}, searches={}, "
                "pops={})",
                task_complete, task_progress, task_changed,
                task_attempt_budget - route_recursion_budget, it->net_name,
                it->from ? it->from->makeName(FULL_NAME_LIMIT) : std::string{},
                it->from_port,
                it->to ? it->to->makeName(FULL_NAME_LIMIT) : std::string{},
                it->to_port, it->fanout, route_size_before, route_size_after,
                route_xbars_before, route_xbars_after,
                route_stats.failed - stats_before.failed,
                route_stats.edge_rejected_busy -
                    stats_before.edge_rejected_busy,
                route_stats.edge_rejected_busy_src -
                    stats_before.edge_rejected_busy_src,
                route_stats.edge_rejected_busy_dst -
                    stats_before.edge_rejected_busy_dst,
                route_stats.no_src_nodes - stats_before.no_src_nodes,
                route_stats.route_searches - stats_before.route_searches,
                route_stats.search_pops - stats_before.search_pops);
        }

        if (task_complete)
        {
            noteRouteTaskRetired();
            ++result.completed;
            if (pnr::movingCompletionRenewsPlacement(
                    true, it->net && it->net->distributed_source))
            {
                ++result.placement_completed;
            }

            ++result.active;
            if (mode == RouteTaskMode::Moving && !it->fanout && it->from)
            {
                moving_pending_seed_sources.erase(
                    sourceRouteKey(it->from, it->from_port));
            }

            // The outer pass compacts all completed tasks once. Erasing each
            // item here shifts the remaining vector and is quadratic on large
            // designs.
            it->remove_after_pass = true;
            ++it;
            continue;
        }

        if (task_progress)
        {
            ++result.advanced;
        }

        if (task_changed)
        {
            ++result.changed;
        }

        if (task_changed || task_progress)
        {
            ++result.active;
        }

        ++it;
    }

    result.after = tasks.size();
    return result;
}
// Dispatch a batch and yield to queued Repair retries between Moving Fanout attempts.
// Called by RouteDesign::routeDesign() and the routing regression fixtures.

// Route an instance's input tasks up to the first blocking failure.
// No in-tree callers.
// Each input needs its own route attempt, stopping at the first blocking failure.
bool RouteDesign::routeInstTask(rtl::Inst &inst, int depth)
{
    // Legacy instance entry point obeys the same task boundary as the batch and
    // heartbeat loops. A failed input must never fall through to the next
    // input.
    for (auto &conn : std::ranges::views::reverse(inst.conns))
    {
        if (conn.port_ref->type != rtl::Port::PORT_IN ||
            tech->check_clocked(conn.inst_ref->cell_ref->type,
                                conn.port_ref->name))
            continue;
        rtl::Conn *driver = conn.follow();
        if (!driver || !driver->inst_ref->cell_ref->module_ref->is_blackbox ||
            driver->port_ref->is_global)
            continue;
        RouteTask task{driver->inst_ref.peer,
                       &inst,
                       nullptr,
                       driver->port_ref->makeName(),
                       conn.port_ref->makeName(),
                       conn.makeNetName(nullptr, FULL_NAME_LIMIT)};
        task.endpoints_prepared = true;
        routeTaskOrFail(task, "Instance routing", route_recursion_budget);
    }

    (void)depth;
    return true;
}

// Keep coarse decisions bounded independently of run length and verbosity.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::moveUnfinishedTrunk(), RouteDesign::preemptTakeoff(),
// TaskCongestionDiagnostic::TaskCongestionDiagnostic(), TaskCongestionDiagnostic::~TaskCongestionDiagnostic(),
// TaskCongestionDiagnostic::reportActiveTasks() and traceMovingConnection(), with calls in arena_test.cpp.
//
// No node expansion, candidate enumeration, or ownership scan occurs here.
void RouteDesign::rememberFailureDecision(std::string decision)
{
    const uint64_t sequence = ++failure_decision_sequence;
    failure_decisions[(sequence - 1) % failure_decision_limit] = std::format(
        "event={} attempt={} {}", sequence, active_failure_attempt, decision);
}

// Log failed routing and capture live ownership for stage failures and the first deferral in each stage.
// Called by RouteDesign::BlockingRouteRepair::constRepair(), RouteDesign::BlockingRouteRepair::finish(),
// RouteDesign::checkSharedRoutePrefixOwners(), RouteDesign::sinkMoving(),
// RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving(),
// RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(), RouteDesign::routeTaskBatch(),
// RouteDesign::routeTaskOrFail() and moveTrunkSink(), with calls in arena_test.cpp, basic_detour.cpp and
// moving_test.cpp.
//
void RouteDesign::failRouting(const RouteTask *task, std::string_view reason,
                              fpga::CBNodeNameType failure_node_type,
                              int failure_node, bool hard_failure, bool continuing_stage)
{
    if (!continuing_stage || hard_failure)
        route_stage_failed = true;
    if (hard_failure && RouteSearchStageReport::current)
        RouteSearchStageReport::current->finish();
    fpga::printRepairStatistics(std::cout, reason);
    RouteTask fallback;
    if (!task)
    {
        fallback.net_name = "unknown_unfinished_route";
        task = &fallback;
    }

    if (failure_node < 0)
    {
        failure_node_type = task->failure_node_type;
        failure_node = task->failure_node;
    }

    PNR_LOG("ROUT",
            "routing failed: reason='{}', net='{}', from='{}'/'{}', "
            "to='{}'/'{}', mode={}",
            reason, task->net_name, instNameForDump(task->from),
            task->from_port, instNameForDump(task->to), task->to_port,
            hard_failure ? "hard" : "soft");
    rememberFailureDecision(std::format(
        "FAILED stage=\"{}\" net=\"{}\" reason=\"{}\" hard={}",
        route_progress_stage_name, task->net_name, reason, hard_failure));
    if (continuing_stage)
    {
        // Preserve the first full snapshot for this stage. Each deferred
        // connection keeps a separate event in the log.
        const auto &deferred = fanout_stage || route_progress_stage == FANOUT_STAGE_INDEX
            ? moving_destination_todo : moving_deferred_todo;
        if (!deferred.empty())
        {
            if (inFanoutRoutingStage())
                trimFailedFanout(*task);
            return;
        }
    }
    dumpFailureDecisions(std::cout);
    if (hard_failure)
    {
        const auto *retained =
            findBoundRoute(task->net, task->from, task->to, task->from_port,
                           task->to_port, task->net_name);
        if (retained)
            dumpRouteFragmentDiagnostics(*task, 0, *retained);
    }

    if (fpga && fpga->size_width > 0 && fpga->size_height > 0)
    {
        fpga::Coord center = task->failure_coord;
        auto coord_valid = [&](fpga::Coord coord)
        {
            return coord.x >= 0 && coord.y >= 0 && coord.x < fpga->size_width &&
                   coord.y < fpga->size_height;
        };

        if (!coord_valid(center))
        {
            const std::vector<Wire> *route =
                findBoundRoute(task->net, task->from, task->to, task->from_port,
                               task->to_port, task->net_name);
            if (route)
            {
                for (auto fragment = route->rbegin(); fragment != route->rend();
                     ++fragment)
                {
                    if (coord_valid(fragment->to))
                    {
                        center = fragment->to;
                        break;
                    }

                    if (coord_valid(fragment->from))
                    {
                        center = fragment->from;
                        break;
                    }

                }

            }

        }

        if (!coord_valid(center) && task->to && task->to->tile.peer)
        {
            center = task->to->tile->coord;
        }

        if (!coord_valid(center) && task->from && task->from->tile.peer)
        {
            center = task->from->tile->coord;
        }

        if (!coord_valid(center))
        {
            center = {0, 0};
        }

        std::string gap_diagnostics;
        // Print the live congestion state at exactly the PNG center, not only
        // the destination tile (which may be far from the failed search).
        if (Tile *tile = fpga->getTile(center.x, center.y))
        {
            PNR_LOG(
                "ROUT",
                "routing failure tile: net='{}' coord=({},{}) node_type={} "
                "node={} name='{}' sequence={} src={} dst={} joint={} local={} "
                "pin_leased={} src_deadend={}",
                task->net_name, center.x, center.y,
                static_cast<int>(failure_node_type), failure_node,
                failure_node >= 0
                    ? nodeDebugName(*tile, failure_node_type, failure_node)
                    : std::string{},
                task->failure_sequence, tile->cb.src_busy.nodes.str(),
                tile->cb.dst_busy.nodes.str(), tile->cb.joint_busy.nodes.str(),
                tile->cb.local_busy.nodes.str(), tile->pin_state.leased_nodes.str(),
                tile->cb.src_deadend.nodes.str());
            std::unordered_set<rtl::Net *> nets;
            if (tech)
            {
                for (rtl::Module &module : tech->design.modules)
                    for (rtl::Net &net : module.nets)
                        nets.insert(&net);
            }

            else
            {
                // Isolated routers lack a design registry; production audits
                // must preserve that registry's authority to expose stale index
                // entries.
                for (const auto &[source, indexed] : source_route_nets)
                    nets.insert(indexed.begin(), indexed.end());
                for (const auto &ref : tile->routedNets)
                    if (ref.peer)
                        nets.insert(ref.peer);
            }

            std::ostringstream audit;
            const auto *retained =
                findBoundRoute(task->net, task->from, task->to, task->from_port,
                               task->to_port, task->net_name);
            // Isolated fixtures have no design registry; include distant gap
            // owners too.
            if (!tech && retained)
                for (const auto &wire : *retained)
                {
                    if (wire.type != Wire::WIRE_GAP)
                        continue;
                    for (Coord at : {wire.from, wire.to})
                        if (auto *boundary = fpga->getTile(at.x, at.y))
                            for (const auto &ref : boundary->routedNets)
                                if (ref.peer)
                                    nets.insert(ref.peer);
                }

            const fpga::CongestionAuditIndex ownership(
                std::vector<rtl::Net *>(nets.begin(), nets.end()));
            fpga::auditTileCongestion(*tile, audit, ownership);
            PNR_LOG("ROUT", "routing failure tile ownership:\n{}", audit.str());
            // A retained gap can end outside the picture. Report both typed
            // boundaries and reconstruct their owners without changing any
            // route or lease.
            if (retained && fpga::hasRouteGaps(*retained))
            {
                std::ostringstream gaps;
                if (hard_failure)
                {
                    dumpGapWindowState(*fpga, *retained, gaps);
                    for (auto *net : nets)
                        if (std::ranges::any_of(net->routes, [&](const auto &binding)
                            {
                                return rtl::sameRouteSource(task->from, task->from_port,
                                                            binding.from, binding.from_port);
                            }))
                            fpga::dumpNetRouteHistory(*net, gaps);
                }
                std::unordered_set<Tile *> audited;
                auto boundary =
                    [&](const char *role, Coord at, int kind, int node)
                {
                    auto *where = fpga->getTile(at.x, at.y);
                    const auto type = static_cast<fpga::CBNodeNameType>(kind);
                    const char *type_name =
                        type == fpga::CB_NODE_DST     ? "DST"
                        : type == fpga::CB_NODE_SRC   ? "SRC"
                        : type == fpga::CB_NODE_JOINT ? "JOINT"
                        : type == fpga::CB_NODE_LOCAL ? "LOCAL"
                                                      : "UNKNOWN";
                    gaps << "GAP_BOUNDARY role=" << role << " coord=(" << at.x
                         << ',' << at.y << ") node_type=" << type_name
                         << " node=" << node;
                    if (!where || node < 0 || node >= CB_MAX_NODES ||
                        type == fpga::CB_NODE_JUMP || kind < 0 ||
                        kind > fpga::CB_NODE_DST)
                    {
                        gaps << " ownership=invalid owner=none\n";
                        return;
                    }

                    const bool leased =
                        fpga::congestionNodeMask(where->cb, type)
                            .testBit(node) ||
                        (type == fpga::CB_NODE_LOCAL &&
                         where->isPinNodeLeased(node));
                    const auto owners =
                        fpga::findNetOwnersByNode(*where, type, node);
                    bool foreign = false, unknown = false;
                    for (const auto &owner : owners)
                    {
                        if (!owner.net ||
                            owner.binding_index >= owner.net->routes.size())
                        {
                            unknown = true;
                            continue;
                        }

                        const auto &binding =
                            owner.net->routes[owner.binding_index];
                        foreign |=
                            !samePhysicalSource(binding.from, binding.from_port,
                                                task->from, task->from_port);
                    }

                    const char *relation = unknown ? "unknown"
                                           : owners.empty()
                                               ? (leased ? "orphan" : "free")
                                           : !leased ? "missing_lease"
                                           : foreign ? "foreign"
                                                     : "same_source";
                    gaps << " ownership=" << relation;
                    if (owners.empty())
                        gaps << " owner=none";
                    for (const auto &owner : owners)
                        if (owner.net &&
                            owner.binding_index < owner.net->routes.size())
                            gaps << " owner="
                                 << owner.net->routes[owner.binding_index]
                                        .route_name;
                    gaps << " leased=" << leased << " owners=" << owners.size()
                         << '\n';
                    // Full independent proofs expose missing registrations or
                    // false leases.
                    if (audited.insert(where).second)
                        fpga::auditTileCongestion(*where, gaps, ownership);
                };

                for (const auto &wire : *retained)
                    if (wire.type == Wire::WIRE_GAP)
                    {
                        boundary("start", wire.from, wire.from_node_type,
                                 wire.from_node);
                        boundary("end", wire.to, wire.to_node_type,
                                 wire.to_node);
                    }

                gap_diagnostics = gaps.str();
                PNR_LOG("ROUT", "routing gap boundary ownership:\n{}",
                        gap_diagnostics);
            }

        }

        const std::filesystem::path artifact_directory =
            failureArtifactDirectory();
        const char *reach_filter =
            std::getenv("SCALEPNR_AUDIT_SOURCE_REACHABILITY");
        const bool failed_source_audit =
            envFlagEnabled("SCALEPNR_AUDIT_FAILED_SOURCE");
        if (task->net && task->from && task->to &&
            (failed_source_audit ||
             (reach_filter && *reach_filter &&
              task->net->name.find(reach_filter) != std::string::npos)))
        {
            const char *reach_path =
                std::getenv("SCALEPNR_SOURCE_REACHABILITY_LOG");
            std::ofstream reach(
                reach_path && *reach_path
                    ? reach_path
                    : (artifact_directory / "source_reachability.log").string(),
                std::ios::app);
            rtl::NetRouteBinding endpoints;
            endpoints.from = task->from;
            endpoints.to = task->to;
            endpoints.from_port = task->from_port;
            endpoints.to_port = task->to_port;
            endpoints.route_name = task->net_name;
            // A preempted task already owns a retained tree; keep that context
            // in both failure probes instead of reporting it as an unbound new
            // connection.
            const auto retained_binding = task->net->findRouteBinding(
                task->from, task->to, task->from_port, task->to_port,
                task->net_name);
            std::vector<rtl::Net *> diagnostic_registry;
            if (failed_source_audit && tech)
                for (rtl::Module &module : tech->design.modules)
                    for (rtl::Net &net : module.nets)
                        diagnostic_registry.push_back(&net);
            // An opt-in final-state region audit follows the exhausted
            // frontier, which can differ from the saved forward failure marker.
            // Never route here.
            if (failed_source_audit)
            {
                if (const char *region =
                        std::getenv("SCALEPNR_AUDIT_FAILED_REGION"))
                {
                    std::istringstream coordinates(region);
                    int cx = 0, cy = 0, radius = 0;
                    std::string extra;
                    if ((coordinates >> cx >> cy >> radius) &&
                        !(coordinates >> extra) && radius >= 0 && radius <= 5 &&
                        fpga::Device::current().getTile(cx, cy))
                    {
                        fpga::CongestionAuditIndex ownership(
                            diagnostic_registry);
                        auto &device = fpga::Device::current();
                        for (int y = cy - radius; y <= cy + radius; ++y)
                            for (int x = cx - radius; x <= cx + radius; ++x)
                            {
                                auto *tile = device.getTile(x, y);
                                if (!tile || !tile->cb_type)
                                    continue;
                                reach << "FAILED_REGION_TILE coord=" << x << ','
                                      << y << '\n';
                                fpga::auditTileCongestion(*tile, reach,
                                                          ownership);
                                const auto &cb = *tile->cb_type;
                                NodeMask sources;
                                tile->incoming_dst_nodes.for_each_set_bit(
                                    [&](int dst)
                                    {
                                        sources |= cb.dst_src[dst].nodes;
                                        reach << "REGION_DST node=" << dst
                                              << " name="
                                              << nodeDebugName(
                                                     *tile, fpga::CB_NODE_DST,
                                                     dst)
                                              << " src="
                                              << maskBitsForDump(
                                                     cb.dst_src[dst].nodes)
                                              << " joint="
                                              << maskBitsForDump(
                                                     cb.dst_joint[dst].nodes)
                                              << " local="
                                              << maskBitsForDump(
                                                     cb.dst_local[dst].nodes)
                                              << '\n';
                                        return false;
                                    });
                                for (int joint = 0; joint < CB_MAX_NODES;
                                     ++joint)
                                {
                                    const auto &srcs = cb.joint_src[joint].nodes;
                                    const auto &joints =
                                        cb.joint_joint[joint].nodes;
                                    const auto &locals =
                                        cb.joint_local[joint].nodes;
                                    if (srcs.firstSetBit() < 0 &&
                                        joints.firstSetBit() < 0 &&
                                        locals.firstSetBit() < 0)
                                        continue;
                                    sources |= srcs;
                                    reach
                                        << "REGION_JOINT node=" << joint
                                        << " src=" << maskBitsForDump(srcs)
                                        << " joint=" << maskBitsForDump(joints)
                                        << " local=" << maskBitsForDump(locals)
                                        << '\n';
                                }

                                sources.for_each_set_bit(
                                    [&](int src)
                                    {
                                        reach << "REGION_SRC node=" << src
                                              << " name="
                                              << nodeDebugName(
                                                     *tile, fpga::CB_NODE_SRC,
                                                     src)
                                              << " busy="
                                              << tile->cb.src_busy.nodes.testBit(src)
                                              << '\n';
                                        for (const auto &target :
                                             device.resolveJumpTargets(*tile,
                                                                       src))
                                        {
                                            if (!target.tile ||
                                                target.dst_node < 0)
                                                continue;
                                            reach
                                                << "REGION_JUMP src=" << src
                                                << " target="
                                                << target.tile->coord.x << ','
                                                << target.tile->coord.y
                                                << " dst=" << target.dst_node
                                                << " busy="
                                                << target.tile->cb.dst_busy.nodes
                                                       .testBit(target.dst_node)
                                                << '\n';
                                        }

                                        return false;
                                    });
                            }

                        reach.flush();
                    }

                    else
                    {
                        reach << "FAILED_REGION invalid coordinates; expected "
                                 "'x y radius', radius 0..5\n";
                    }

                }

            }

            // Diagnostic-only budget; never changes routing/search acceptance.
            size_t reach_states = 1000000;
            if (const char *value =
                    std::getenv("SCALEPNR_SOURCE_REACHABILITY_STATES"))
            {
                char *end = nullptr;
                const auto requested = std::strtoul(value, &end, 10);
                if (end != value && *end == '\0' && requested > 0 &&
                    requested <= 8000000)
                    reach_states = requested;
            }

            size_t completion_states = 4000000;
            const bool capture_completion_frontier =
                envFlagEnabled("SCALEPNR_CAPTURE_COMPLETION_FRONTIER");
            if (const char *value =
                    std::getenv("SCALEPNR_SOURCE_PREEMPTION_AUDIT_STATES"))
            {
                char *end = nullptr;
                const auto requested = std::strtoul(value, &end, 10);
                if (end != value && *end == '\0' && requested > 0 &&
                    requested <= 8000000)
                    completion_states = requested;
            }

            for (Tile *source :
                 routeTileCandidates(*task->from, task->from_port, true))
            {
                if (!source || !source->cb_type)
                    continue;
                routeTileEndpointNodes(*source, *task->from, task->from_port,
                                       true)
                    .for_each_set_bit(
                        [&](int source_local)
                        {
                            for (Tile *sink : routeTileCandidates(
                                     *task->to, task->to_port, false))
                            {
                                if (!sink || !sink->cb_type)
                                    continue;
                                routeTileInputNodes(*sink, *task->to,
                                                    task->to_port)
                                    .for_each_set_bit(
                                        [&](int sink_local)
                                        {
                                            // A retained GAP has two physical
                                            // endpoints to preserve. A
                                            // source-only prefix after
                                            // relocation has no destination
                                            // pin: its final landing must not
                                            // hide every current sink candidate
                                            // from this read-only
                                            // completion/occupancy audit.
                                            if (retained_binding.index <
                                                task->net->routes.size())
                                            {
                                                const auto *stored =
                                                    fpga::routeBindingStorage(
                                                        task->net->routes
                                                            [retained_binding
                                                                 .index]);
                                                if (stored &&
                                                    fpga::hasRouteGaps(
                                                        *stored) &&
                                                    (stored->size() < 2 ||
                                                     !sameCoord(
                                                         stored->front().from,
                                                         source->coord) ||
                                                     stored->front().local !=
                                                         source_local ||
                                                     !sameCoord(
                                                         stored->back().from,
                                                         sink->coord) ||
                                                     stored->back().local !=
                                                         sink_local))
                                                    return false;
                                            }

                                            Wire from, to;
                                            from.type = to.type =
                                                Wire::WIRE_TILE_PIN;
                                            from.from = source->coord;
                                            from.local = source_local;
                                            to.from = sink->coord;
                                            to.local = sink_local;
                                            if (failed_source_audit)
                                            {
                                                fillTilePinEndpoint(
                                                    from, *task->from,
                                                    task->from_port,
                                                    fpga::TILE_PIN_OUTPUT);
                                                fillTilePinEndpoint(
                                                    to, *task->to,
                                                    task->to_port,
                                                    fpga::TILE_PIN_INPUT);
                                                reach
                                                    << "FAILED_SOURCE_PAIR net="
                                                    << task->net->name
                                                    << " task="
                                                    << task->net_name
                                                    << " source_resource="
                                                    << task->from->coord.x
                                                    << ','
                                                    << task->from->coord.y
                                                    << " source_cb="
                                                    << source->coord.x << ','
                                                    << source->coord.y
                                                    << " source_local="
                                                    << source_local
                                                    << " sink_resource="
                                                    << task->to->coord.x << ','
                                                    << task->to->coord.y
                                                    << " sink_cb="
                                                    << sink->coord.x << ','
                                                    << sink->coord.y
                                                    << " sink_local="
                                                    << sink_local << '\n';
                                                reach << "FAILED_SOURCE_"
                                                         "OWNERSHIP\n";
                                                fpga::auditTileCongestion(
                                                    *source, reach,
                                                    diagnostic_registry);
                                                if (sink != source)
                                                {
                                                    reach << "FAILED_SINK_"
                                                             "OWNERSHIP\n";
                                                    fpga::auditTileCongestion(
                                                        *sink, reach,
                                                        diagnostic_registry);
                                                }

                                                reach.flush();
                                                fpga::auditRouteCompletion(
                                                    *task->net, endpoints, from,
                                                    to, reach,
                                                    {},
                                                    std::min(
                                                        capture_completion_frontier
                                                            ? fpga::
                                                                  UNBOUND_ROUTE_STATE_BUDGETS
                                                                      .back()
                                                            : size_t{131072},
                                                        completion_states),
                                                    completion_states, 200,
                                                    capture_completion_frontier);

                                            }

                                            const auto *retained_route =
                                                retained_binding.index <
                                                        task->net->routes.size()
                                                    ? fpga::routeBindingStorage(
                                                          task->net->routes
                                                              [retained_binding
                                                                   .index])
                                                    : nullptr;
                                            if (retained_route &&
                                                retained_route->size() >= 2 &&
                                                retained_route->front().type ==
                                                    Wire::WIRE_TILE_PIN &&
                                                retained_route->back().type ==
                                                    Wire::WIRE_TILE_PIN)
                                                fpga::auditNetRouteReachability(
                                                    *task->net,
                                                    retained_binding.index,
                                                    reach, true, reach_states);
                                            else
                                                fpga::auditUnroutedReachability(
                                                    *task->net, endpoints, from,
                                                    to, reach, reach_states);
                                            return false;
                                        });
                            }

                            return false;
                        });
            }

        }

        const std::filesystem::path report_path =
            artifact_directory / "routing_failure.txt";
        const std::filesystem::path backward_path =
            artifact_directory / "routing_failure_backward.txt";
        const std::filesystem::path packing_path =
            artifact_directory / "routing_failure_packing.txt";
        const auto tiles_path =
            artifact_directory / "routing_failure_tiles.txt";
        const auto placements_path =
            artifact_directory / "routing_failure_placements.txt";
        // Opt-in nearby terminal audits use the failed task name and never
        // change routing.
        const char *nearby_filter =
            std::getenv("SCALEPNR_DEBUG_NEARBY_PLACEMENT_NET");
        const bool audit_nearby =
            nearby_filter && *nearby_filter &&
            task->net_name.find(nearby_filter) != std::string::npos;
        std::vector<FailurePlacementCandidate> nearby_candidates;
        bool tiles_written = false, placements_written = false;
        try
        {
            std::ofstream tiles(tiles_path);
            if (!tiles)
                throw std::runtime_error("cannot open tile contents report");
            dumpFailureTileContents(*fpga, tiles);
            tiles.flush();
            tiles_written = bool(tiles);
            std::ofstream placements(placements_path);
            if (!placements)
                throw std::runtime_error("cannot open placement map report");
            auto *focus = movingPlacementTarget(
                moving_trunks_stage ? task->from : task->to);
            if (focus && focus->cell_ref.peer && focus->tile.peer &&
                !isIoBuffer(*focus, Tech::current().buffers_ports))
            {
                auto cluster = strictMoveCluster(focus);
                std::erase_if(cluster, [](auto *member)
                              { return isGeneratedPassthroughInst(member); });
                if (cluster.empty())
                    cluster.push_back(focus);
                const auto candidates = dumpFailurePlacementMap(
                    *fpga, *focus, clusterPlacementOrders(cluster), placements);
                // The map is distance-ordered for reporting only; retain four
                // live candidates.
                if (audit_nearby && focus == task->to)
                {
                    for (const auto &candidate : candidates)
                    {
                        if (candidate.live_positions.empty())
                            continue;
                        nearby_candidates.push_back(candidate);
                        if (nearby_candidates.size() == 4)
                            break;
                    }

                }

                PNR_LOG("ROUT",
                        "routing failure placement map: focus='{}' "
                        "candidates={} file='{}'",
                        instNameForDump(focus), candidates.size(),
                        placements_path.string());
            }

            else
            {
                placements << "No movable placed endpoint for this failure.\n";
            }

            placements.flush();
            placements_written = bool(placements);
        }

        catch (const std::exception &error)
        {
            PNR_LOG("ROUT", "routing failure tile/placement dump failed: {}",
                    error.what());
        }

        bool packing_written = false;
        if (failure_packing_trace && failure_packing_net == task->net_name)
        {
            std::fflush(failure_packing_trace.get());
            std::rewind(failure_packing_trace.get());
            std::ofstream packing(packing_path,
                                  std::ios::binary | std::ios::trunc);
            PNR_LOG("ROUT", "routing failure candidate packing trace: {}",
                    packing_path.string());
            char buffer[8192];
            size_t count;
            while ((count = std::fread(buffer, 1, sizeof(buffer),
                                       failure_packing_trace.get())) != 0)
            {
                packing.write(buffer, count);
                std::fwrite(buffer, 1, count, stdout);
            }

            packing.flush();
            packing_written =
                packing.good() && !std::ferror(failure_packing_trace.get());
        }

        bool backward_written = false;
        try
        {
            std::ofstream backward(backward_path, std::ios::trunc);
            if (!backward)
                throw std::runtime_error("cannot open backward report");
            backward << "net=" << task->net_name << '\n'
                     << "from=" << instNameForDump(task->from) << '/'
                     << task->from_port << '\n'
                     << "to=" << instNameForDump(task->to) << '/'
                     << task->to_port << '\n'
                     << "stored_failure_coord=" << center.x << ',' << center.y
                     << '\n';
            std::unordered_set<rtl::Net *> registry;
            if (tech)
            {
                for (rtl::Module &module : tech->design.modules)
                    for (rtl::Net &net : module.nets)
                        registry.insert(&net);
            }

            else
            {
                for (const auto &[source, indexed] : source_route_nets)
                    registry.insert(indexed.begin(), indexed.end());
                for (int y = 0; y < fpga->size_height; ++y)
                    for (int x = 0; x < fpga->size_width; ++x)
                        if (Tile *tile = fpga->getTile(x, y))
                            for (const auto &ref : tile->routedNets)
                                if (ref.peer)
                                    registry.insert(ref.peer);
            }

            const std::vector<rtl::Net *> nets(registry.begin(),
                                               registry.end());
            // Inspect each candidate's real pin mapping without moving the cell
            // or leasing nodes.
            for (const auto &candidate : nearby_candidates)
            {
                Tile *resource = candidate.tile;
                Tile *target =
                    fpga->getTile(resource->cb_coord.x, resource->cb_coord.y);
                if (!target || !target->cb_type)
                    continue;
                std::cout << "NEARBY_PLACEMENT_BEGIN net="
                          << std::quoted(task->net_name) << " resource=("
                          << resource->coord.x << ',' << resource->coord.y
                          << ") cb=(" << target->coord.x << ','
                          << target->coord.y << ") diagnostic_only=1\n";
                NodeMask pins{};
                for (int pos : candidate.live_positions)
                {
                    const auto local = resource->getPinNodesForRouteType(
                        task->to->cell_ref->type, task->to_port, pos,
                        fpga::TILE_PIN_INPUT, target->cb_type->name,
                        target->coord - resource->coord);
                    pins |= local;
                    std::cout << "NEARBY_SLOT pos=" << pos << " locals=[";
                    local.for_each_set_bit(
                        [&](int node)
                        {
                            const auto *name = target->cb_type->nodeName(
                                fpga::CB_NODE_LOCAL, node);
                            std::cout << node << ':' << (name ? *name : "?")
                                      << ',';
                            return false;
                        });
                    std::cout << "]\n";
                }

                auto index = backwardDockingIndex(
                    target->coord,
                    std::max(fpga->size_width, fpga->size_height));
                printMovingCandidateState(std::cout, *target, target->cb);
                dumpBackwardTerminalReport(
                    *target, pins, index, fpga::FULL_SEARCH_RADIUS, nets,
                    std::cout,
                    fpga::packedInputJointReservations(*target, task->to,
                                                       task->to_port));
                std::cout << "NEARBY_PLACEMENT_END\n";
            }

            if (task->to && task->to->tile.peer)
            {
                backward << "sink_resource_coord=" << task->to->tile->coord.x
                         << ',' << task->to->tile->coord.y << '\n';
                for (Tile *target :
                     routeTileCandidates(*task->to, task->to_port, false))
                {
                    if (!target || !target->cb_type)
                        continue;
                    auto index = backwardDockingIndex(
                        target->coord,
                        std::max(fpga->size_width, fpga->size_height));
                    dumpBackwardTerminalReport(
                        *target,
                        routeTileInputNodes(*target, *task->to, task->to_port),
                        index, fpga::FULL_SEARCH_RADIUS, nets, backward,
                        fpga::packedInputJointReservations(*target, task->to,
                                                           task->to_port));
                }

            }

            else
            {
                backward << "NO_PLACED_SINK\n";
            }

            backward.flush();
            backward_written = bool(backward);
            PNR_LOG("ROUT",
                    "routing backward terminal report: written={} file='{}'",
                    backward_written, backward_path.string());
        }

        catch (const std::exception &error)
        {
            PNR_LOG("ROUT", "routing backward terminal report failed: {}",
                    error.what());
        }

        struct FailureImage
        {
            std::optional<fpga::Coord> center;
            std::filesystem::path path;
            bool written = false;
            std::string error;
        };
        const auto placed_center = [](const rtl::Inst *inst) -> std::optional<fpga::Coord>
        {
            if (inst && inst->tile.peer)
                return inst->tile.peer->coord;
            return std::nullopt;
        };
        // Use the live placed Tile for an endpoint image, skipping unplaced endpoints.
        // Called by failRouting() for the driver and sink.
        FailureImage driver_image{placed_center(task->from), artifact_directory / failure_image_names[0]};
        FailureImage sink_image{placed_center(task->to), artifact_directory / failure_image_names[1]};
        FailureImage failure_image{center, artifact_directory / failure_image_names[2]};
        for (auto *image : {&driver_image, &sink_image})
        {
            // A later snapshot can replace an earlier one whose endpoint was placed.
            std::error_code error;
            std::filesystem::remove(image->path, error);
        }
        fpga::Visualizer::Stats report_stats;
        try
        {
            dumpTargetCandidateSummaryLog(*task, 0);
            const std::vector<Wire> *diagnostic_route = nullptr;
            for (auto path = failure_visualization_paths.rbegin();
                 path != failure_visualization_paths.rend(); ++path)
            {
                if (sameVisualizationRouteTask(*task, path->task) &&
                    path->task.failure_sequence == task->failure_sequence &&
                    !path->route.empty())
                {
                    diagnostic_route = &path->route;
                    break;
                }

            }

            const bool has_retained_diagnostic = diagnostic_route != nullptr;
            const std::vector<Wire> *focused_route = diagnostic_route;
            if (!focused_route)
            {
                focused_route = findBoundRoute(task->net, task->from, task->to,
                                               task->from_port, task->to_port,
                                               task->net_name);
            }

            if (focused_route && focused_route->empty())
            {
                focused_route = nullptr;
            }

            // Failed Fanout endpoint identity may be stale while its named
            // physical binding is still indexed and highlighted by
            // drawRoutes().
            if (!focused_route && task->net)
            {
                for (const rtl::NetRouteBinding &binding : task->net->routes)
                {
                    if (binding.route_name == task->net_name && binding.owner &&
                        binding.route_index < binding.owner->wires.size())
                    {
                        const std::vector<Wire> &bound_route =
                            binding.owner->wires[binding.route_index];
                        if (!bound_route.empty())
                        {
                            focused_route = &bound_route;
                            break;
                        }

                    }

                }

            }

            std::vector<Wire> terminal_diagnostic;
            if (!focused_route && task->to && task->to->tile.peer)
            {
                bool built = false;
                for (fpga::Tile *candidate :
                     routeTileCandidates(*task->to, task->to_port, false))
                {
                    if (!candidate || !candidate->cb_type)
                    {
                        continue;
                    }

                    NodeMask pin_nodes = routeTileInputNodes(
                        *candidate, *task->to, task->to_port);
                    pin_nodes.for_each_set_bit(
                        [&](int pin)
                        {
                            const auto &entries = localSearchEntries(*candidate->cb_type, pin);
                            if (entries.empty())
                                return false;
                            const auto &selected_entry = entries.front();
                            const int selected_dst = selected_entry.dst;

                            Wire enter;
                            enter.from = candidate->coord;
                            enter.to = candidate->coord;
                            enter.local = selected_dst;
                            enter.joint = selected_entry.joint;
                            enter.joint2 = selected_entry.joint2;
                            enter.pos = ROUTE_POS_TRANSIT;
                            if (const std::string *name =
                                    candidate->cb_type->nodeName(
                                        fpga::CB_NODE_DST, selected_dst))
                            {
                                enter.dst_wire_name = *name;
                            }

                            Wire tile_pin;
                            tile_pin.type = Wire::WIRE_TILE_PIN;
                            tile_pin.from = candidate->coord;
                            tile_pin.to = candidate->coord;
                            tile_pin.local = pin;
                            tile_pin.pos = ROUTE_POS_TRANSIT;
                            terminal_diagnostic = {std::move(enter),
                                                   std::move(tile_pin)};
                            built = true;
                            return true;
                        });
                    if (built)
                    {
                        break;
                    }

                }

                if (!terminal_diagnostic.empty())
                {
                    focused_route = &terminal_diagnostic;
                }

            }

            const bool has_terminal_diagnostic = !terminal_diagnostic.empty();
            PNR_LOG1("ROUT",
                     "routeDesign VISUALIZATION route selection: retained={}, "
                     "terminal={}, fragments={}",
                     has_retained_diagnostic, has_terminal_diagnostic,
                     focused_route ? focused_route->size() : 0);
            if (focused_route)
            {
                PNR_LOG1("ROUT",
                         "routeDesign VISUALIZATION highlighted path: {}",
                         visualizationRouteTrace(*fpga, *focused_route));
            }

            fpga::Visualizer visualization(*fpga);
            for (auto *image : {&driver_image, &sink_image, &failure_image})
            {
                if (!image->center)
                    continue;
                const auto [x, y] = *image->center;
                try
                {
                    visualization.drawCB(x, y);
                    visualization.drawRoutes(task->net_name);
                    if (focused_route)
                        visualization.drawRoute(*focused_route, true, task->net_name);

                    if (visualization.stats().highlighted_labels == 0 && task->to &&
                        task->to->tile.peer)
                    {
                        // Mark a visible sink pin when no route segment identifies the net.
                        for (fpga::Tile *candidate :
                             routeTileCandidates(*task->to, task->to_port, false))
                        {
                            if (!candidate)
                                continue;
                            NodeMask pin_nodes = routeTileInputNodes(*candidate, *task->to, task->to_port);
                            const bool marked = pin_nodes.for_each_set_bit([&](int pin)
                            {
                                const std::string pin_name = nodeDebugName(*candidate, fpga::CB_NODE_LOCAL, pin);
                                if (!visualization.highlightNode(candidate->coord, fpga::CB_NODE_LOCAL, pin,
                                                                 task->net_name + " -> " + pin_name))
                                    return false;
                                PNR_LOG1("ROUT", "routeDesign VISUALIZATION unresolved target: "
                                                "tile=({},{}) local={} '{}'",
                                         candidate->coord.x, candidate->coord.y, pin, pin_name);
                                return true;
                            });
                            // Find the first visible numeric sink pin to identify the failed net.
                            // Called by NodeMask::for_each_set_bit() for each endpoint candidate.
                            if (marked)
                                break;
                        }
                    }

                    if (failure_node >= 0)
                        visualization.highlightNode(center, failure_node_type, failure_node, task->net_name);

                    visualization.drawFailureLabel(task->net_name);
                    visualization.writePNG(image->path.string());
                    image->written = true;
                    const auto &visual_stats = visualization.stats();
                    if (image == &failure_image)
                        report_stats = visual_stats;
                    PNR_LOG(
                        "ROUT",
                        "routeDesign VISUALIZATION: reason='{}', net='{}', "
                        "center=({},{}), tiles={}, nodes={} "
                        "(local={},joint={},src={},dst={}), occupied={}, routes={}, "
                        "segments={}, highlighted_labels={}, highlighted_nodes={}, "
                        "file='{}'",
                        reason, task->net_name, x, y, visual_stats.tiles,
                        visual_stats.nodes, visual_stats.local_nodes,
                        visual_stats.joint_nodes, visual_stats.src_nodes,
                        visual_stats.dst_nodes, visual_stats.occupied_nodes,
                        visual_stats.routes, visual_stats.route_segments,
                        visual_stats.highlighted_labels, visual_stats.highlighted_nodes,
                        image->path.string());
                }

                catch (const std::exception &error)
                {
                    image->error = error.what();
                    PNR_LOG("ROUT",
                            "routeDesign VISUALIZATION failed: reason='{}', net='{}', "
                            "center=({},{}), file='{}', error='{}'",
                            reason, task->net_name, x, y, image->path.string(), image->error);
                }
            }
        }

        catch (const std::exception &error)
        {
            failure_image.error = error.what();
            PNR_LOG("ROUT",
                    "routeDesign VISUALIZATION failed: reason='{}', net='{}', "
                    "center=({},{}), error='{}'",
                    reason, task->net_name, center.x, center.y, error.what());
        }

        std::ofstream report(report_path, std::ios::trunc);
        if (report)
        {
            report
                << "routing_status=failed\n"
                << "failure_mode=" << (hard_failure ? "hard" : "soft") << '\n'
                << "reason=" << reason << '\n'
                << "stage=" << route_progress_stage_name << '\n'
                << "stage_deadline_expired="
                << (route_stage_deadline_expired ? "true" : "false") << '\n'
                << "stage_watchdog_expired="
                << (route_stage_watchdog_expired ? "true" : "false") << '\n'
                << "net=" << task->net_name << '\n'
                << "from_inst=" << instNameForDump(task->from) << '\n'
                << "from_port=" << task->from_port << '\n'
                << "to_inst=" << instNameForDump(task->to) << '\n'
                << "to_port=" << task->to_port << '\n'
                << "failure_coord=" << center.x << ',' << center.y << '\n'
                << "failure_node_type=" << static_cast<int>(failure_node_type)
                << '\n'
                << "failure_node=" << failure_node << '\n'
                << "backward_report=" << backward_path.string() << '\n'
                << "backward_report_written="
                << (backward_written ? "true" : "false") << '\n'
                << "packing_report=" << packing_path.string() << '\n'
                << "packing_report_written="
                << (packing_written ? "true" : "false") << '\n'
                << "forward_search="
                << (artifact_directory / "routing_forward_search.txt").string()
                << '\n'
                << "tile_contents=" << tiles_path.string() << '\n'
                << "tile_contents_written=" << tiles_written << '\n'
                << "placement_map=" << placements_path.string() << '\n'
                << "placement_map_written=" << placements_written << '\n'
                << "candidate_replay_directory="
                << (failure_packing_net == task->net_name
                        ? failure_candidate_directory
                        : std::string{})
                << '\n';
            const auto write_image = [&](std::string_view key, const FailureImage &image)
            {
                if (image.center)
                    report << key << '=' << image.path.string() << '\n'
                           << key << "_coord=" << image.center->x << ',' << image.center->y << '\n';
                report << key << "_written=" << (image.written ? "true" : "false") << '\n';
                if (!image.error.empty())
                    report << key << "_error=" << image.error << '\n';
            };
            // List each rendered view and its center in the failure report.
            // Called by failRouting() for the driver, sink and failure location.
            write_image("driver_image", driver_image);
            write_image("sink_image", sink_image);
            write_image("image", failure_image);

            report << gap_diagnostics;
            dumpFailureDecisions(report);
            report << "tiles=" << report_stats.tiles << '\n'
                   << "nodes=" << report_stats.nodes << '\n'
                   << "occupied_nodes=" << report_stats.occupied_nodes << '\n'
                   << "routes=" << report_stats.routes << '\n'
                   << "route_segments=" << report_stats.route_segments << '\n'
                   << "highlighted_labels=" << report_stats.highlighted_labels
                   << '\n'
                   << "highlighted_nodes=" << report_stats.highlighted_nodes
                   << '\n';
            report.flush();
            PNR_LOG("ROUT", "routeDesign failure report: file='{}'",
                    report_path.string());
        }

        else
        {
            PNR_LOG("ROUT",
                    "routeDesign failure report write failed: file='{}'",
                    report_path.string());
        }

    }

    // Capture the original GAP for diagnosis before trimming the live binding.
    if (inFanoutRoutingStage() && !route_stage_deadline_expired && !route_stage_watchdog_expired)
        trimFailedFanout(*task);
    std::fflush(stdout);
    std::fflush(stderr);
    if (!hard_failure)
        return;
    if (preserve_routes)
        throw std::runtime_error("routing failed: " + std::string(reason));
    std::exit(EXIT_FAILURE);
}
// Capture failed routing and render the driver, sink, and failure locations from live state.
// Called by the routing scheduler, Moving, and blocking Repair when a task fails.

const RouteDesign::RouteTask *
RouteDesign::firstUnfinishedTask(const MovingStageState<RouteTask> &moving) const
{
    return pnr::latestUnfinishedRouteTask<RouteTask>(
        {&route_todo, &moving_deferred_todo, &moving.source_retry_todo,
         &moving_destination_todo, &fanout_route_todo, &pending_route_todo,
         &repair_restart_todo, &constant_repair_todo},
        [&](const RouteTask &task) { return routeTaskIsComplete(task); });
}
// Find the latest unfinished route across active and deferred work.
// Called by performMovingRelocation() and routeDesign().

size_t RouteDesign::stageRemainingTasks(const MovingStageState<RouteTask> &moving,
                                        size_t stage_index) const
{
    auto live_tasks = [](const std::vector<RouteTask> &tasks)
    {
        return static_cast<size_t>(std::count_if(
            tasks.begin(), tasks.end(),
            [](const RouteTask &task) { return !task.remove_after_pass; }));
    };

    size_t remaining =
        live_tasks(route_todo) + live_tasks(pending_route_todo) + live_tasks(repair_restart_todo) +
        live_tasks(constant_repair_todo);
    if (stage_index == FANOUT_STAGE_INDEX)
    {
        remaining += live_tasks(fanout_route_todo);
    }

    else if (stage_index == MOVING_TRUNKS_STAGE_INDEX)
    {
        remaining += live_tasks(moving_deferred_todo) +
                     live_tasks(moving.source_retry_todo);
    }

    else if (stage_index == MOVING_DESTINATIONS_STAGE_INDEX)
    {
        remaining += live_tasks(fanout_route_todo) +
                     live_tasks(moving_destination_todo) +
                     live_tasks(moving_deferred_todo);
    }

    return remaining;
}
// Count the live tasks remaining in the requested stage and its pending repairs.
// Called by performMovingRelocation() and routeDesign().

// Dispatch the routing stages and report unfinished connections.
// Find an admitted incomplete binding for a Fanout driver that lost its Generic trunk.
// Called by RouteDesign::routeDesign() at the Fanouts handoff.
// A physical source can have separate retained bindings in several indexed logical nets.
static std::optional<fpga::NetRouteRef> findUnqueuedRetainedSeed(
    const RouteDesign &router, const RouteDesign::RouteTask &fanout,
    const std::string &source_key)
{
    const auto indexed = router.source_route_nets.find(source_key);
    if (indexed == router.source_route_nets.end())
        return std::nullopt;

    for (rtl::Net *net : indexed->second)
    {
        if (!net || !net->routeCanBePreempted() || net->distributed_source)
            continue;
        for (size_t index = 0; index < net->routes.size(); ++index)
        {
            auto &binding = net->routes[index];
            if (!binding.to || !binding.to->tile.peer || binding.to->pnr_pending ||
                binding.route_name.empty() || netBindingIsVoid(*net, binding) ||
                !samePhysicalSource(binding.from, binding.from_port, fanout.from,
                                    fanout.from_port))
                continue;
            const auto *route = fpga::routeBindingStorage(binding);
            if (routeHasFabricFragments(route) && !routeIsComplete(*route))
                return fpga::NetRouteRef{net, index};
        }
    }
    return std::nullopt;
}

// Called by Tech::routeDesign(), with calls in fanout_numeric_seed.cpp, fanout_search_budget.cpp,
// fanout_shared_input_repair.cpp, fanout_trunk_handoff.cpp, fixed_endpoint_preemption.cpp,
// fixed_endpoint_routing.cpp, 7.13_moving_preserves_deadline_cancellation.cpp and
// 7.16_start_fanouts_from_retained_trunks.cpp.
void RouteDesign::routeDesign(std::list<Referable<RegBunch>> &bunch_list)
{
    route_stage_failed = false;
    repair_restart_todo.clear();
    constant_repair_todo.clear();
    failure_decisions = {};
    failure_decision_sequence = failure_attempt_sequence =
        active_failure_attempt = 0;
    clearFailureArtifacts();
    failure_sequence = 0;
    failure_visualization_paths.clear();
    int total_bunches = 0;
    int total_regs = 0;
    int total_comb = 0;

    for (auto &bunch : bunch_list)
    {
        total_bunches += bunch.size;
        total_regs += bunch.size_regs;
        total_comb += bunch.size_comb; // need size of CARRY, MUX, SRL?   //
                                       // then think about BRAM, LRAM, DSP
    }

    int design_cells = countDesignCells(bunch_list);
    if (design_cells <= 0)
    {
        design_cells = std::max(total_bunches, total_regs + total_comb);
    }

    iteration_limit = iterationLimitFromCells(design_cells);
    move_attempt_limit = moveAttemptLimitFromCells(design_cells);
    PNR_LOG1(
        "ROUT",
        "routeDesign, cells: {}, iteration_limit: {}, move_attempt_limit: {}",
        design_cells, iteration_limit, move_attempt_limit);
    //    combs_per_box = /*total_comb*/(float)fpga.cnt_luts /
    //    (mesh_width*mesh_height);

    fpga_width = fpga->size_width;
    fpga_height = fpga->size_height;

    // Stabilize Net addresses before any stage stores route bindings or tile
    // ownership references; Clock and Const now run before ordinary routing.
    if (!preserve_routes && tech && tech->design.top.cell_ref.peer &&
        tech->design.top.cell_ref->module_ref.peer)
    {
        auto &nets = tech->design.top.cell_ref->module_ref->nets;
        nets.reserve(nets.size() +
                     static_cast<size_t>(std::max(1024, design_cells * 8)));
    }

    if (!preserve_routes)
        resetRoutingState();
    resetModuleNetDesignatorIndex();
    clock_routes_dirty = false;
    docking_resolved_arcs = {};
    docking_resolved_arcs_complete = false;

    // Dedicated clocks reserve their numeric resources before constants and
    // ordinary routing; later stages treat these protected leases as fixed.
    RouteSearchStageReport search_report(debug_level >= 1);
    search_report.enter(routeStageName(CLOCK_STAGE_INDEX));
    RouteClocks::Stats clock_stage_stats;
    double clock_stage_seconds = 0.0;
    if (tech)
    {
        PNR_LOG1("ROUT", "routeDesign stage: Clock routing");
        auto clock_start = std::chrono::steady_clock::now();
        RouteClocks clock_router(*tech, *fpga);
        bool clocks_routed = clock_router.routeDesign(tech->clocks);
        clock_stage_seconds =
            elapsedSeconds(clock_start, std::chrono::steady_clock::now());
        clock_stage_stats = clock_router.stats();
        if (!clocks_routed)
        {
            const RouteClocks::Failure &failure = clock_router.failure();
            RouteTask failed;
            failed.net_name = failure.net_name;
            failed.failure_coord = {failure.x, failure.y};
            failRouting(&failed, "Clock routing",
                        static_cast<fpga::CBNodeNameType>(failure.node_type),
                        failure.node);
        }

        PNR_LOG1("ROUT",
                 "routeDesign stage complete: Clock routing, sinks={}, "
                 "routed={}, time={:.3f}s",
                 clock_stage_stats.sinks, clock_stage_stats.routed,
                 clock_stage_seconds);
    }

    search_report.enter({});

    aspect_x = (float)fpga_width / mesh_width;
    aspect_y = (float)fpga_height / mesh_height;

    int route_recursion_limit = 5;
    route_suffix_depth_limit = 5;
    int max_route_passes = std::max(1, design_cells * 20);
    route_todo.clear();
    pending_route_todo.clear();
    fanout_route_todo.clear();
    moving_destination_todo.clear();
    moving_deferred_todo.clear();
    resetPassPreemptionState();
    fanout_stage = false;
    fanout_preemption_enabled = true;
    moving_trunks_stage = false;
    moving_stage = false;
    moving_focus_inst = nullptr;
    move_tried_placements.clear();
    moving_source_probe_offsets.clear();
    move_failed_scans.clear();
    move_finished_insts.clear();
    source_route_marks.clear();
    source_route_nets.clear();
    source_endpoint_retargets.clear();
    if (preserve_routes && tech)
    {
        // Seed before collecting new sinks: their driver may already own a
        // trunk even when its old sinks are visited later in this run.
        for (auto &module : tech->design.modules)
            for (auto &net : module.nets)
                for (auto &binding : net.routes)
                {
                    const auto *route = fpga::routeBindingStorage(binding);
                    if (binding.from && route && routeIsComplete(*route))
                    {
                        indexSourceRoute(&net, binding.from, binding.from_port);
                        source_route_marks.insert(
                            sourceRouteKey(binding.from, binding.from_port));
                    }

                }

    }

    std::vector<RouteTask> distributed_route_tasks;
    if (tech)
    {
        RouteVCC vcc(*tech, *fpga);
        auto append_distributed =
            [&](RouteVCC::PreparedRoutes prepared, bool one)
        {
            if (!prepared)
            {
                return;
            }

            for (const RouteVCC::Sink &sink : prepared.sinks)
            {
                RouteTask task;
                task.from = prepared.source;
                task.to = sink.inst;
                task.net = prepared.net;
                task.from_port = "O";
                task.to_port = sink.port;
                task.net_name = sink.route_name;
                task.fanout = false;
                task.distributed_one = one;
                distributed_route_tasks.push_back(std::move(task));
            }

        };

        append_distributed(vcc.prepareDesign(), true);
        append_distributed(vcc.prepareGroundDesign(), false);
    }

    travers_mark = rtl::Inst::genMark();
    for (auto &bunch : bunch_list)
    {
        PNR_ASSERT(bunch.reg, "zero reg in bunch with address {}",
                   (uint64_t)&bunch);
        collectRouteTasks(*bunch.reg, &bunch);
    }

    if (preserve_routes && tech)
    {
        // Cross-run edges can terminate at an earlier, fixed bunch, or at a
        // cell outside the output-rooted Estimate forest. Traverse every
        // admitted sink.
        auto collect_admitted = [&](auto &&self, rtl::Inst &inst) -> void
        {
            if (!inst.pnr_pending && inst.cell_ref.peer &&
                inst.cell_ref->module_ref.peer &&
                inst.cell_ref->module_ref->is_blackbox)
                collectRouteTasks(inst, nullptr);
            for (auto &child : inst.insts)
                self(self, child);
        };

        collect_admitted(collect_admitted, tech->design.top);
    }

    size_t distributed_tasks = distributed_route_tasks.size();
    // Constants remain in their dedicated queue. They have one physical root
    // per target crossbar and therefore are neither trunks nor fanout suffixes.
    size_t nearest_seed_replacements = pnr::selectNearestGenericSeeds(
        route_todo, fanout_route_todo, [](const RouteTask &task)
        { return sourceRouteKey(task.from, task.from_port); },
        [](const RouteTask &task)
        {
            if (!task.from || !task.to || !task.from->tile.peer ||
                !task.to->tile.peer)
            {
                return std::numeric_limits<int>::max();
            }

            return std::abs(task.from->tile->coord.x - task.to->tile->coord.x) +
                   std::abs(task.from->tile->coord.y - task.to->tile->coord.y);
        });
    PNR_LOG1("ROUT",
             "routeDesign tasks: basic={}, constants={}, "
             "deferred_fanout={}, nearest_seed_replacements={}",
             route_todo.size(), distributed_tasks, fanout_route_todo.size(),
             nearest_seed_replacements);

    auto route_start_time = std::chrono::steady_clock::now();
    double default_route_stage_timeout_seconds = 600.0;
    if (const char *timeout = std::getenv("SCALEPNR_ROUTE_STAGE_TIMEOUT"))
    {
        char *end = nullptr;
        double requested = std::strtod(timeout, &end);
        if (end != timeout && requested > 0.0)
        {
            default_route_stage_timeout_seconds = requested;
        }

    }

    std::array<double, ROUTE_STAGE_COUNT> route_stage_timeout_seconds{
        default_route_stage_timeout_seconds,
        default_route_stage_timeout_seconds,
        default_route_stage_timeout_seconds,
        default_route_stage_timeout_seconds,
        default_route_stage_timeout_seconds,
        default_route_stage_timeout_seconds};
    auto read_stage_timeout = [&](size_t stage, const char *name)
    {
        if (const char *timeout = std::getenv(name))
        {
            char *end = nullptr;
            double requested = std::strtod(timeout, &end);
            if (end != timeout && requested > 0.0)
            {
                route_stage_timeout_seconds[stage] = requested;
            }

        }

    };

    read_stage_timeout(CLOCK_STAGE_INDEX, "SCALEPNR_ROUTE_CLOCK_TIMEOUT");
    read_stage_timeout(CONSTANT_STAGE_INDEX, "SCALEPNR_ROUTE_CONST_TIMEOUT");
    read_stage_timeout(BASIC_STAGE_INDEX, "SCALEPNR_ROUTE_BASIC_TIMEOUT");
    read_stage_timeout(MOVING_TRUNKS_STAGE_INDEX,
                       "SCALEPNR_ROUTE_MOVING_SOURCE_TIMEOUT");
    read_stage_timeout(FANOUT_STAGE_INDEX, "SCALEPNR_ROUTE_FANOUT_TIMEOUT");
    read_stage_timeout(MOVING_DESTINATIONS_STAGE_INDEX,
                       "SCALEPNR_ROUTE_MOVING_TIMEOUT");
    read_stage_timeout(MOVING_DESTINATIONS_STAGE_INDEX,
                       "SCALEPNR_ROUTE_MOVING_DESTINATION_TIMEOUT");
    int route_progress_window_seconds = 60;
    unsigned route_low_progress_window_limit =
        RouteProgressWatchdog::default_low_progress_windows;
    watchdog_attempt_limit = 3;
    if (const char *attempts = std::getenv("SCALEPNR_ROUTE_WATCHDOG_ATTEMPTS"))
    {
        char *end = nullptr;
        long requested = std::strtol(attempts, &end, 10);
        PNR_ASSERT(
            end != attempts && *end == '\0' && requested >= 0 &&
                requested <= 1000,
            "SCALEPNR_ROUTE_WATCHDOG_ATTEMPTS must be between 0 and 1000");
        watchdog_attempt_limit = static_cast<unsigned>(requested);
    }

    if (const char *window = std::getenv("SCALEPNR_ROUTE_PROGRESS_WINDOW"))
    {
        char *end = nullptr;
        long requested = std::strtol(window, &end, 10);
        if (end != window && requested > 0)
        {
            route_progress_window_seconds = static_cast<int>(requested);
        }

    }

    if (const char *windows =
            std::getenv("SCALEPNR_ROUTE_LOW_PROGRESS_WINDOWS"))
    {
        char *end = nullptr;
        unsigned long requested = std::strtoul(windows, &end, 10);
        if (end != windows && requested > 0)
        {
            route_low_progress_window_limit = static_cast<unsigned>(requested);
        }

    }

    std::array<RouteStageReport, ROUTE_STAGE_COUNT> stage_reports{};
    std::array<std::chrono::steady_clock::time_point, ROUTE_STAGE_COUNT>
        stage_wall_starts{};
    RouteStageReport &clock_report = stage_reports[CLOCK_STAGE_INDEX];
    clock_report.started = true;
    clock_report.start_tasks = clock_stage_stats.sinks;
    clock_report.remaining_tasks = clock_stage_stats.failed;
    clock_report.attempted = clock_stage_stats.sinks;
    clock_report.completed = clock_stage_stats.routed;
    clock_report.active = clock_stage_stats.routed;
    clock_report.searches = clock_stage_stats.nets;
    clock_report.pops = clock_stage_stats.graph_nodes;
    clock_report.seconds = clock_stage_seconds;
    route_stage_deadline_enabled = false;
    route_stage_deadline_expired = false;
    bool heartbeat_enabled = routeHeartbeatEnabled();
    int heartbeat_seconds = routeHeartbeatSeconds();
    auto last_heartbeat_time = route_start_time;
    int low_progress_passes = 0;
    MovingStageState<RouteTask> moving;
    int stage_pass = 0;
    size_t fanout_low_progress_attempts = 0;
    int basic_no_net_progress_passes = 0;
    size_t basic_best_remaining = route_todo.size();
    size_t basic_growth_passes = 0;
    int fanout_no_completion_passes = 0;
    bool fanout_seed_repair_active = false;
    bool moving_trunks_completed = false;
    bool basic_rest_diagnostics_dumped = false;

    const std::function<void(const char *)> print_stage_report =
        [&](const char *reason)
    {
        PNR_LOG1(
            "ROUT",
            "routeDesign stage report: reason={}, "
            "budgets=({:.1f}s,{:.1f}s,{:.1f}s,{:.1f}s,{:.1f}s,{:.1f}s), "
            "progress_window={}s, min_progress=1%, low_progress_windows={}",
            reason, route_stage_timeout_seconds[CLOCK_STAGE_INDEX],
            route_stage_timeout_seconds[CONSTANT_STAGE_INDEX],
            route_stage_timeout_seconds[BASIC_STAGE_INDEX],
            route_stage_timeout_seconds[MOVING_TRUNKS_STAGE_INDEX],
            route_stage_timeout_seconds[FANOUT_STAGE_INDEX],
            route_stage_timeout_seconds[MOVING_DESTINATIONS_STAGE_INDEX],
            route_progress_window_seconds, route_low_progress_window_limit);
        for (size_t index = 0; index < stage_reports.size(); ++index)
        {
            const RouteStageReport &report = stage_reports[index];
            double task_rate =
                report.seconds > 0.0
                    ? static_cast<double>(report.attempted) / report.seconds
                    : 0.0;
            double edge_rate =
                report.seconds > 0.0
                    ? static_cast<double>(report.edge_trials) / report.seconds
                    : 0.0;
            PNR_LOG1(
                "ROUT",
                "routeDesign stage report: stage={}, started={}, timeout={}, "
                "watchdog_expired={}, "
                "time={:.3f}s, passes={}, tasks={}->{}, attempted={}, "
                "completed={}, "
                "active={}, advanced={}, changed={}, task_rate={:.1f}/s, "
                "searches={}, pops={}, edge_trials={}, edge_ok={}, "
                "edge_rate={:.1f}/s, reject(busy={},target={},deadend={}), "
                "preempt={}/{}, "
                "preempt_victims(complete={},partial={},fragments={}), "
                "preempt_by_kind(takeoff={}/{},grounding={}/{}), "
                "deadend_marks={}",
                routeStageName(index), report.started, report.timed_out,
                report.watchdog_expired, report.seconds, report.passes,
                report.start_tasks, report.remaining_tasks, report.attempted,
                report.completed, report.active, report.advanced,
                report.changed, task_rate, report.searches, report.pops,
                report.edge_trials, report.edge_accepted, edge_rate,
                report.reject_busy, report.reject_target, report.reject_deadend,
                report.preempt_success, report.preempt_attempts,
                report.preempt_complete_victims, report.preempt_partial_victims,
                report.preempt_removed_fragments,
                report.preempt_takeoff_complete_victims,
                report.preempt_takeoff_partial_victims,
                report.preempt_grounding_complete_victims,
                report.preempt_grounding_partial_victims, report.deadend_marks);
        }

    };

    auto fail_stage = [&](size_t stage_index, const char *failure_kind,
                          bool timed_out, bool watchdog_expired)
    {
        route_stage_deadline_enabled = false;
        route_stage_deadline_expired = timed_out;
        route_stage_watchdog_expired = watchdog_expired;
        RouteStageReport &report = stage_reports[stage_index];
        report.timed_out = timed_out;
        report.watchdog_expired = watchdog_expired;
        report.remaining_tasks = stageRemainingTasks(moving, stage_index);
        std::string timeout_name =
            stage_index == CLOCK_STAGE_INDEX
                ? "clock"
                : (stage_index == CONSTANT_STAGE_INDEX
                       ? "constant"
                       : (stage_index == BASIC_STAGE_INDEX
                              ? "basic"
                              : (stage_index == MOVING_TRUNKS_STAGE_INDEX
                                     ? "moving_trunks"
                                     : (stage_index == FANOUT_STAGE_INDEX
                                            ? "fanout"
                                            : "moving_destinations"))));
        std::string timeout_dump = std::format("/tmp/scalepnr_{}_{}_state.txt",
                                               timeout_name, failure_kind);
        // Full state dumps can exceed the design itself by gigabytes; emit one
        // only for an explicitly requested offline diagnostic run.
        if (envFlagEnabled("SCALEPNR_WRITE_TIMEOUT_DUMP") &&
            !envFlagEnabled("SCALEPNR_SKIP_TIMEOUT_DUMP"))
        {
            dumpFullRoutingState(timeout_dump, route_todo, fanout_route_todo,
                                 pending_route_todo, moving_deferred_todo,
                                 tech ? &tech->design : nullptr);
        }

        else
        {
            timeout_dump = "disabled unless SCALEPNR_WRITE_TIMEOUT_DUMP=1";
        }

        dumpTimeoutQueue(route_todo, "active",
                         routeStageName(stage_index), failure_kind, stage_pass);
        dumpTimeoutQueue(pending_route_todo, "pending",
                         routeStageName(stage_index), failure_kind, stage_pass);
        dumpTimeoutQueue(fanout_route_todo, "fanout",
                         routeStageName(stage_index), failure_kind, stage_pass);
        dumpTimeoutQueue(moving_destination_todo, "moving-destination",
                         routeStageName(stage_index), failure_kind, stage_pass);
        dumpTimeoutQueue(moving_deferred_todo, "moving-deferred",
                         routeStageName(stage_index), failure_kind, stage_pass);
        dumpTimeoutQueue(moving.source_retry_todo, "moving-source-retry",
                         routeStageName(stage_index), failure_kind, stage_pass);
        print_stage_report(failure_kind);
        const RouteTask *first_task = firstUnfinishedTask(moving);
        // Retained search paths may illustrate this live task, but must never
        // replace its identity with an old failure that has since been routed.
        const bool hard_failure = stage_index != BASIC_STAGE_INDEX &&
                                  stage_index != FANOUT_STAGE_INDEX;
        failRouting(
            first_task,
            std::format("{} {}", routeStageName(stage_index), failure_kind),
            fpga::CB_NODE_LOCAL, -1, hard_failure);
        PNR_ASSERT(!hard_failure,
                   "routeDesign {} {} after {:.1f}s with {} unfinished route "
                   "tasks; state dumped to '{}'; first unfinished net='{}' "
                   "from='{}'/'{}' to='{}'/'{}'",
                   routeStageName(stage_index), failure_kind, report.seconds,
                   report.remaining_tasks, timeout_dump,
                   first_task ? first_task->net_name : std::string{},
                   first_task ? instNameForDump(first_task->from)
                              : std::string{},
                   first_task ? first_task->from_port : std::string{},
                   first_task ? instNameForDump(first_task->to) : std::string{},
                   first_task ? first_task->to_port : std::string{});
    };

    auto fail_stage_timeout = [&](size_t stage_index)
    { fail_stage(stage_index, "timeout", true, false); };
    auto fail_stage_watchdog = [&](size_t stage_index)
    { fail_stage(stage_index, "watchdog", false, true); };

    auto normalize_basic_route_queue = [&]()
    {
        for (RouteTask &task : route_todo)
        {
            canonicalizeRouteTaskSource(task);
        }

        std::vector<RouteTask> normalized;
        normalized.reserve(route_todo.size());
        std::vector<RouteTask> deferred_tasks;
        std::unordered_set<std::string> seed_sources;
        size_t promoted = 0;
        size_t deferred = 0;
        for (const RouteTask &task : route_todo)
        {
            PNR_ASSERT(!task.net || !task.net->distributed_source,
                       "constant route '{}' reached Basic queue normalization",
                       task.net_name);
            std::string key = sourceRouteKey(task.from, task.from_port);
            if (!task.fanout)
            {
                bool has_seed = task.from && sourceTreeHasCompleteExit(
                                                 *task.from, task.from_port);
                if (!has_seed && !seed_sources.contains(key))
                {
                    seed_sources.insert(key);
                    logRouteTaskDecision(
                        "normalize.keep_basic", task,
                        "task is the Generic seed candidate for this "
                        "source in this pass");
                    normalized.push_back(task);
                }

                else
                {
                    RouteTask fanout_task = task;
                    fanout_task.fanout = true;
                    logRouteTaskDecision(
                        "normalize.defer_duplicate_seed", fanout_task,
                        has_seed ? "source already has routed source exit"
                                 : "another Generic seed for this source is "
                                   "already in this pass");
                    deferred_tasks.push_back(std::move(fanout_task));
                    ++deferred;
                }

                continue;
            }

            bool has_seed = task.from && sourceTreeHasCompleteExit(
                                             *task.from, task.from_port);
            if (!has_seed && !seed_sources.contains(key))
            {
                RouteTask seed_task = task;
                seed_task.fanout = false;
                seed_sources.insert(key);
                logRouteTaskDecision(
                    "normalize.promote_missing_seed", seed_task,
                    "fanout task has no routed source exit and "
                    "becomes the Generic seed candidate");
                normalized.push_back(std::move(seed_task));
                ++promoted;
            }

            else
            {
                logRouteTaskDecision(
                    "normalize.defer_fanout", task,
                    has_seed ? "source already has routed source exit"
                             : "seed for this source is already in current "
                               "Basic pass");
                deferred_tasks.push_back(task);
                ++deferred;
            }

        }

        if (promoted != 0 || deferred != 0)
        {
            PNR_LOG1("ROUT",
                     "routeDesign Basic queue normalized: promoted_seeds={}, "
                     "deferred_fanouts={}, basic_tasks={}, fanout_deferred={}",
                     promoted, deferred, normalized.size(),
                     fanout_route_todo.size());
        }

        deduplicateRouteTasks(normalized);
        if (!deferred_tasks.empty())
        {
            fanout_route_todo.insert(
                fanout_route_todo.end(),
                std::make_move_iterator(deferred_tasks.begin()),
                std::make_move_iterator(deferred_tasks.end()));
            deduplicateRouteTasks(fanout_route_todo);
        }

        route_todo = std::move(normalized);
    };

    // Constants are routed to completion from per-tile distributed roots before
    // Basic starts. They never enter trunk, fanout, or placement-routing
    // queues.
    {
        search_report.enter(routeStageName(CONSTANT_STAGE_INDEX));
        RouteStageReport &constant_report = stage_reports[CONSTANT_STAGE_INDEX];
        constant_report.started = true;
        constant_report.start_tasks = distributed_route_tasks.size();
        std::vector<RouteTask> constant_work = distributed_route_tasks;
        auto constant_start = std::chrono::steady_clock::now();
        stage_wall_starts[CONSTANT_STAGE_INDEX] = constant_start;
        route_stage_deadline =
            constant_start +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(
                    route_stage_timeout_seconds[CONSTANT_STAGE_INDEX]));
        route_stage_deadline_enabled = true;
        route_stage_deadline_expired = false;
        resetRouteProgressWatchdog(
            CONSTANT_STAGE_INDEX, routeStageName(CONSTANT_STAGE_INDEX),
            constant_work.size(), route_progress_window_seconds,
            route_low_progress_window_limit);
        PNR_LOG1("ROUT", "routeDesign stage: Const routing, tasks={}",
                 constant_work.size());

        while (!constant_work.empty())
        {
            for (RouteTask &task : constant_work)
            {
                task.remove_after_pass = false;
                PNR_ASSERT(task.net && task.net->distributed_source,
                           "Const routing received non-constant task '{}'",
                           task.net_name);
            }

            route_stats.clear();
            RouteBatchResult batch =
                routeTaskBatch(RouteTaskMode::Constant, constant_work,
                               constant_work.size(), route_recursion_limit);
            std::erase_if(constant_work, [](const RouteTask &task)
                          { return task.remove_after_pass; });
            updateRouteProgressRemaining(constant_work.size());
            ++constant_report.passes;
            constant_report.attempted += batch.attempted;
            constant_report.completed += batch.completed;
            constant_report.active += batch.active;
            constant_report.advanced += batch.advanced;
            constant_report.changed += batch.changed;
            constant_report.searches += route_stats.distributed_path_calls;
            constant_report.pops += route_stats.distributed_path_nodes;
            constant_report.remaining_tasks = constant_work.size();
            PNR_LOG1(
                "ROUT",
                "routeDesign pass: {}, stage=Const routing, todo: {} -> {}, "
                "completed={}, active={}, changed={}",
                constant_report.passes, batch.before, constant_work.size(),
                batch.completed, batch.active, batch.changed);

            bool timed_out =
                routeStageSearchCancelled() && route_stage_deadline_expired;
            if (route_stage_watchdog_expired)
            {
                fail_stage_watchdog(CONSTANT_STAGE_INDEX);
            }

            if (timed_out)
            {
                constant_report.timed_out = true;
                failRouting(constant_work.empty() ? nullptr
                                                  : &constant_work.front(),
                            "Const routing timeout");
            }

            PNR_ASSERT(
                !timed_out,
                "Const routing timeout with {} unresolved constant routes",
                constant_work.size());
            if (!constant_work.empty() && batch.completed == 0 &&
                batch.active == 0 && batch.changed == 0)
            {
                failRouting(&constant_work.front(),
                            "Const routing made no progress");
                PNR_ASSERT(false,
                           "Const routing made no progress with {} unresolved "
                           "constant routes; first='{}'",
                           constant_work.size(),
                           constant_work.front().net_name);
            }

        }

        route_stage_deadline_enabled = false;
        constant_report.seconds =
            elapsedSeconds(constant_start, std::chrono::steady_clock::now());
        PNR_LOG1("ROUT",
                 "routeDesign stage complete: Const routing, tasks={} -> 0, "
                 "passes={}, time={:.3f}s",
                 constant_report.start_tasks, constant_report.passes,
                 constant_report.seconds);
    }

    search_report.enter({});

    // An incremental admission may need only branches of already-routed
    // trunks. Run the ordinary stage handoff even with an empty Basic queue.
    auto scheduler_has_work = [&]
    {
        return pnr::routeSchedulerHasWork(
            !route_todo.empty() || !repair_restart_todo.empty() || !constant_repair_todo.empty() ||
                (!moving_stage && !fanout_route_todo.empty()),
            moving_stage, !moving_deferred_todo.empty() || !moving.source_retry_todo.empty());
    };
    // Build static connectivity before an ordinary net starts its clock.
    if (scheduler_has_work())
    {
        auto index = backwardDockingIndex({0, 0}, 0);
        Docking::prepareBackwardTrace(index);
    }
    for (int pass = 0; pass < max_route_passes && scheduler_has_work(); ++pass)
    {
        ++stage_pass;
        route_suffix_depth_limit = pnr::routeSuffixDepthForPass(
            !fanout_stage && !moving_stage && !fanout_seed_repair_active,
            stage_pass, 5);
        auto epoch_start_time = std::chrono::steady_clock::now();
        size_t pass_stage_index =
            moving_trunks_stage
                ? MOVING_TRUNKS_STAGE_INDEX
                : (moving_stage ? MOVING_DESTINATIONS_STAGE_INDEX
                                : ((fanout_stage || fanout_seed_repair_active)
                                       ? FANOUT_STAGE_INDEX
                                       : BASIC_STAGE_INDEX));
        search_report.enter(routeStageName(pass_stage_index));
        RouteStageReport &pass_stage_report = stage_reports[pass_stage_index];
        if (stage_wall_starts[pass_stage_index] ==
            std::chrono::steady_clock::time_point{})
        {
            stage_wall_starts[pass_stage_index] = epoch_start_time;
        }

        double stage_wall_seconds =
            std::chrono::duration<double>(epoch_start_time -
                                          stage_wall_starts[pass_stage_index])
                .count();
        if (!pass_stage_report.started)
        {
            pass_stage_report.started = true;
            pass_stage_report.start_tasks = route_todo.size();
        }

        const double pass_stage_timeout_seconds =
            route_stage_timeout_seconds[pass_stage_index];
        bool pass_entry_timeout = pnr::routeStageTimeoutIsFatal(
            stage_wall_seconds, pass_stage_timeout_seconds,
            !route_todo.empty() || !moving_deferred_todo.empty() ||
                !moving.source_retry_todo.empty());
        if (pnr::routeStageEntryTimeoutRequiresFailure(pass_entry_timeout,
                                                       moving_stage))
        {
            fail_stage_timeout(pass_stage_index);
        }

        pnr::RouteStageTimeCharge stage_time_charge(pass_stage_report.seconds);
        double stage_seconds_left = pnr::routeStageSecondsRemaining(
            stage_wall_seconds, pass_stage_timeout_seconds);
        route_stage_deadline =
            stage_wall_starts[pass_stage_index] +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(pass_stage_timeout_seconds));
        route_stage_deadline_enabled = true;
        route_stage_deadline_expired = stage_seconds_left <= 0.0;
        size_t progress_remaining = stageRemainingTasks(moving, pass_stage_index);
        if (route_progress_stage != pass_stage_index)
        {
            resetRouteProgressWatchdog(
                pass_stage_index, routeStageName(pass_stage_index),
                progress_remaining, route_progress_window_seconds,
                route_low_progress_window_limit);
        }

        else
        {
            updateRouteProgressRemaining(progress_remaining);
        }

        if (pnr::routeStageWatchdogRequiresFailure(route_stage_watchdog_expired,
                                                   moving_stage))
        {
            stage_time_charge.finish();
            fail_stage_watchdog(pass_stage_index);
        }

        if (moving_stage && !docking_resolved_arcs.trace.prepared)
        {
            // Incoming arcs are ready, but backward Takeoff also needs
            // the immutable direction and Crossbar tables.
            const auto started = std::chrono::steady_clock::now();
            auto index = backwardDockingIndex({0, 0}, 0);
            Docking::prepareBackwardTrace(index);
            PNR_LOG1("ROUT", "Moving backward connectivity prepared: seconds={:.3f}",
                     elapsedSeconds(started, std::chrono::steady_clock::now()));
        }

        // After a focus ends, the remaining work may need relocation.
        // Start the next relocation now instead of burning the stage budget on
        // empty passes.
        if (pnr::movingDeferredWorkNeedsRelocation(
                moving_stage, moving_focus_inst != nullptr, !route_todo.empty(),
                !moving_deferred_todo.empty() ||
                    !moving.source_retry_todo.empty()))
        {
            moving.relocate_next = true;
        }

        const bool moving_fanouts = pass_stage_index == MOVING_DESTINATIONS_STAGE_INDEX;
        if (moving_stage && moving.relocate_next &&
            !(moving_fanouts && !repair_restart_todo.empty()))
        {
            moving.relocate_next = false;
            performMovingRelocation(moving, low_progress_passes,
                                    stage_reports, print_stage_report);
            retryConstantRepairs();
            if (routeStageSearchCancelled())
            {
                stage_time_charge.finish();
                if (route_stage_watchdog_expired)
                {
                    fail_stage_watchdog(pass_stage_index);
                }

                fail_stage_timeout(pass_stage_index);
            }

            if (pnr::movingRelocationCanContinue(
                    moving.relocate_next, !route_todo.empty(),
                    !moving_deferred_todo.empty() ||
                        !moving.source_retry_todo.empty(),
                    !pending_route_todo.empty() || !repair_restart_todo.empty()))
            {
                continue;
            }

            moving.relocate_next = false;
        }

        if (moving_stage)
        {
            normalizeMovingQueue();
        }

        if (!fanout_stage && !moving_stage)
        {
            bool route_pass_detail =
                envFlagEnabled("SCALEPNR_ROUTE_PASS_DETAIL");
            auto normalize_start = std::chrono::steady_clock::time_point{};
            size_t before_normalize = 0;
            size_t before_fanout_deferred = 0;
            if (route_pass_detail)
            {
                normalize_start = std::chrono::steady_clock::now();
                before_normalize = route_todo.size();
                before_fanout_deferred = fanout_route_todo.size();
            }

            normalize_basic_route_queue();
            if (stage_pass > 1)
            {
                std::array<size_t, 3> route_classes =
                    pnr::prioritizeGenericRouteTasks(
                        route_todo,
                        [&](const RouteTask &task)
                        {
                            const std::vector<Wire> *route = findBoundRoute(
                                task.net, task.from, task.to, task.from_port,
                                task.to_port, task.net_name);
                            size_t crossbars = routeCrossbarFragments(route);
                            return crossbars == 0 ? 0U
                                                  : (crossbars == 1 ? 1U : 2U);
                        },
                        true);
                if (route_pass_detail)
                {
                    PNR_LOG1(
                        "ROUT",
                        "routeDesign normalize: stage=Basic, prefix_first={}, "
                        "takeoff_second={}, empty_last={}",
                        route_classes[2], route_classes[1], route_classes[0]);
                }

            }

            if (route_pass_detail)
            {
                auto normalize_end = std::chrono::steady_clock::now();
                PNR_LOG1("ROUT",
                         "routeDesign normalize: stage=Basic, in={}, out={}, "
                         "fanout_deferred {}->{}, time={:.3f}s",
                         before_normalize, route_todo.size(),
                         before_fanout_deferred, fanout_route_todo.size(),
                         elapsedSeconds(normalize_start, normalize_end));
            }

        }

        route_stats.clear();
        resetPassPreemptionState();
        for (RouteTask &task : route_todo)
        {
            task.remove_after_pass = false;
        }

        size_t before = route_todo.size();
        int completed_this_pass = 0;
        int placement_completed_this_pass = 0;
        int active_this_pass = 0;
        int advanced_this_pass = 0;
        int changed_this_pass = 0;
        size_t task_index = 0;
        size_t attempted_this_pass = 0;
        bool task_failed_this_pass = false;
        size_t task_limit_this_pass = route_todo.size();
        if (moving_trunks_stage && moving.source_generic_routing_pending)
        {
            task_limit_this_pass =
                pnr::movingSourceGenericTaskLimit(route_todo.size());
        }

        if (fanout_stage)
        {
            task_limit_this_pass =
                std::min(route_todo.size(),
                         static_cast<size_t>(std::max(64, design_cells / 4)));
        }

        if (!heartbeat_enabled)
        {
            RouteTaskMode mode = moving_stage
                                     ? RouteTaskMode::Moving
                                     : (fanout_stage ? RouteTaskMode::Fanout
                                                     : RouteTaskMode::Generic);
            RouteBatchResult batch =
                routeTaskBatch(mode, route_todo, task_limit_this_pass,
                               route_recursion_limit, moving_stage);
            if (pnr::routeStageWatchdogRequiresFailure(
                    route_stage_watchdog_expired, moving_stage))
            {
                stage_time_charge.finish();
                fail_stage_watchdog(pass_stage_index);
            }

            attempted_this_pass = batch.attempted;
            task_failed_this_pass = batch.failed;
            completed_this_pass = static_cast<int>(batch.completed);
            placement_completed_this_pass =
                static_cast<int>(batch.placement_completed);
            active_this_pass = static_cast<int>(batch.active);
            advanced_this_pass = static_cast<int>(batch.advanced);
            changed_this_pass = static_cast<int>(batch.changed);
            if (batch.deferred_fanout != 0)
            {
                PNR_LOG1(
                    "ROUT",
                    "routeDesign moving: deferred {} fanout tasks until base "
                    "routes complete",
                    batch.deferred_fanout);
            }

            if (fanout_stage && completed_this_pass == 0 &&
                !batch.attempted_names.empty())
            {
                std::string attempted_names;
                for (const std::string &name : batch.attempted_names)
                {
                    if (!attempted_names.empty())
                    {
                        attempted_names += " | ";
                    }

                    attempted_names += name;
                }

                PNR_LOG1("ROUT",
                         "routeDesign fanout zero-complete attempted={}",
                         attempted_names);
            }

        }

        else
        {
            std::vector<std::string> heartbeat_attempted_names;
            std::vector<std::string> heartbeat_active_names;
            std::vector<std::string> heartbeat_advanced_names;
            std::vector<std::string> heartbeat_changed_names;
            // Index pending Generic sources once per pass; Moving fanouts then
            // wait for their own source in constant expected time.
            auto moving_pending_seed_sources =
                collectMovingSeedSources(route_todo, moving_stage);

            for (auto it = route_todo.begin(); it != route_todo.end();)
            {
                if (moving_fanouts && !repair_restart_todo.empty())
                    break;
                canonicalizeRouteTaskSource(*it);
                if (repairRestartQueued(*it))
                {
                    it->remove_after_pass = true;
                    noteRouteTaskRetired();
                    ++it;
                    continue;
                }

                // The heartbeat loop obeys the same live-completion gate as
                // batches.
                if (routeTaskIsComplete(*it))
                {
                    it->search.clear();
                    it->remove_after_pass = true;
                    // Release dependent fanouts even when completion happened
                    // mid-pass.
                    if (moving_stage && !it->fanout)
                    {
                        moving_pending_seed_sources.erase(
                            sourceRouteKey(it->from, it->from_port));
                    }

                    ++route_stats.already_complete;
                    ++completed_this_pass;
                    ++active_this_pass;
                    ++it;
                    continue;
                }

                if (routeStageSearchCancelled())
                {
                    if (moving_stage && route_stage_deadline_expired)
                    {
                        stage_time_charge.finish();
                        fail_stage_timeout(pass_stage_index);
                    }
                    else if (moving_stage && route_stage_watchdog_expired)
                    {
                        stage_time_charge.finish();
                        fail_stage_watchdog(pass_stage_index);
                    }
                    else
                        failRouting(&*it, "routing task cancelled",
                                    fpga::CB_NODE_LOCAL, -1, moving_stage);
                    task_failed_this_pass = true;
                    break;
                }

                if (attempted_this_pass >= task_limit_this_pass)
                {
                    std::rotate(route_todo.begin(), it, route_todo.end());
                    break;
                }

                if (it->net && it->net->distributed_source)
                {
                    PNR_ASSERT(
                        false,
                        "constant route '{}' escaped into ordinary routing",
                        it->net_name);
                }

                if (pnr::movingFanoutWaitsForSourceSeed(
                        moving_stage, it->fanout,
                        moving_stage && movingSourceSeedPending(
                                            moving_pending_seed_sources, *it)))
                {
                    pending_route_todo.push_back(*it);
                    it->remove_after_pass = true;
                    ++it;
                    continue;
                }

                if (!it->from || !it->to)
                {
                    failRouting(&*it, "missing routing task endpoint");
                }

                if (fanout_stage && !it->fanout)
                {
                    // Leave Generic repair seeds untouched; pass finalization
                    // moves them back to Generic mode before any dependent
                    // Fanout runs.
                    ++it;
                    continue;
                }

                const std::vector<Wire> *queued_route =
                    findBoundRoute(it->net, it->from, it->to, it->from_port,
                                   it->to_port, it->net_name);
                bool queued_route_complete =
                    queued_route && routeIsComplete(*queued_route);
                if (fanout_stage &&
                    !(queued_route && fpga::hasRouteGaps(*queued_route)) &&
                    pnr::fanoutWaitsForGenericSeed(
                        true, it->fanout, queued_route_complete,
                        sourceTreeHasCompleteExit(*it->from, it->from_port)))
                {
                    logRouteTaskDecision("loop.fanout.defer_missing_seed", *it,
                                         "fanout task waits until Generic "
                                         "creates a routed source exit");
                    fanout_route_todo.push_back(*it);
                    it->remove_after_pass = true;
                    ++it;
                    continue;
                }

                ++attempted_this_pass;
                if (fanout_stage && heartbeat_attempted_names.size() < 16)
                {
                    heartbeat_attempted_names.push_back(it->net_name);
                }

                size_t current_task_index = task_index++;
                if (std::getenv("SCALEPNR_ROUTE_TASK_TRACE"))
                {
                    PNR_LOG1("ROUT",
                             "routeDesign task start: stage={}, pass={}, "
                             "task={}/{}, "
                             "net='{}', from='{}'/'{}', to='{}'/'{}', "
                             "fanout={}, attempt={}",
                             moving_stage
                                 ? (moving_trunks_stage
                                        ? "Moving Trunks"
                                        : "Moving destinations")
                                 : ((fanout_stage || fanout_seed_repair_active)
                                        ? "Fanouts routing"
                                        : "Basic routing"),
                             pass + 1, current_task_index, task_limit_this_pass,
                             it->net_name,
                             it->from ? it->from->makeName(FULL_NAME_LIMIT)
                                      : std::string{},
                             it->from_port,
                             it->to ? it->to->makeName(FULL_NAME_LIMIT)
                                    : std::string{},
                             it->to_port, it->fanout, it->attempt);
                }

                if (moving_stage && it->fanout &&
                    !sourceTreeHasCompleteExit(*it->from, it->from_port))
                {
                    logRouteTaskDecision(
                        "loop.moving.promote_missing_seed", *it,
                        "fanout task lost its routed source exit before "
                        "this Moving attempt");
                    it->fanout = false;
                    moving_pending_seed_sources.insert(
                        sourceRouteKey(it->from, it->from_port));
                }

                bool heartbeat_sample = false;
                auto heartbeat_now = std::chrono::steady_clock::now();
                if (heartbeat_enabled &&
                    elapsedSeconds(last_heartbeat_time, heartbeat_now) >=
                        heartbeat_seconds)
                {
                    heartbeat_sample = true;
                }

                std::vector<Wire> *existing_route_before =
                    findBoundRoute(it->net, it->from, it->to, it->from_port,
                                   it->to_port, it->net_name);
                size_t route_size_before =
                    existing_route_before ? existing_route_before->size() : 0;
                size_t route_xbars_before =
                    heartbeat_sample
                        ? routeCrossbarFragments(existing_route_before)
                        : 0;
                bool route_complete_before =
                    heartbeat_sample && existing_route_before &&
                    routeIsComplete(*existing_route_before);
                RouteStats stats_before = route_stats;
                const int task_attempt_budget = pnr::routeTaskAttemptBudget(
                    !fanout_stage && !moving_stage,
                    route_suffix_depth_limit == 1, route_recursion_limit);
                route_recursion_budget = task_attempt_budget;
                bool task_complete = false;
                bool task_progress = false;
                bool task_changed = false;
                if (envFlagEnabled("SCALEPNR_ROUTE_TASK_TRACE"))
                {
                    const char *stage_name_now =
                        moving_stage
                            ? (moving_trunks_stage ? "Moving Trunks"
                                                    : "Moving destinations")
                            : ((fanout_stage || fanout_seed_repair_active)
                                   ? "Fanouts routing"
                                   : "Basic routing");
                    PNR_LOG1("ROUT",
                             "routeDesign task start: stage={}, pass={}, "
                             "task={}/{}, "
                             "todo={}, net='{}', from='{}' port='{}', to='{}' "
                             "port='{}', "
                             "fanout={}, attempt={}",
                             stage_name_now, pass + 1, current_task_index,
                             task_limit_this_pass, route_todo.size(),
                             it->net_name,
                             it->from ? it->from->makeName(FULL_NAME_LIMIT)
                                      : std::string{},
                             it->from_port,
                             it->to ? it->to->makeName(FULL_NAME_LIMIT)
                                    : std::string{},
                             it->to_port, it->fanout, it->attempt);
                }

                auto invoke_start = std::chrono::steady_clock::now();
                task_complete = routeTaskOrFail(
                    *it,
                    moving_stage
                        ? (moving_trunks_stage ? "Moving Trunks"
                                                : "Moving destinations")
                        : (pass_stage_index == FANOUT_STAGE_INDEX ? "Fanouts routing" : "Basic routing"),
                    task_attempt_budget, moving_stage, moving_stage,
                    pass_stage_index == BASIC_STAGE_INDEX || pass_stage_index == FANOUT_STAGE_INDEX);
                task_progress = task_complete || route_progress;
                task_changed = task_complete || route_changed;
                route_stats.task_invoke_ns += static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now() - invoke_start)
                        .count());
                if (!task_complete)
                {
                    debug_active_route_task_valid = false;
                    if (it->remove_after_pass && !route_stage_failed)
                    {
                        ++it;
                        continue;
                    }
                    task_failed_this_pass = true;
                    std::rotate(route_todo.begin(), it, std::next(it));
                    break;
                }

                std::vector<Wire> *existing_route_after =
                    findBoundRoute(it->net, it->from, it->to, it->from_port,
                                   it->to_port, it->net_name);
                size_t route_size_after =
                    existing_route_after ? existing_route_after->size() : 0;
                if (route_stats.preempt_success !=
                        stats_before.preempt_success &&
                    envFlagEnabled("SCALEPNR_ROUTE_PREEMPT_AUDIT"))
                {
                    PNR_LOG1("ROUT",
                             "PREEMPT_AUDIT_TASK current=\"{}\" mode={} "
                             "task_complete={} bound_complete={} "
                             "fragments={}->{} preemptions={} "
                             "complete_victims={} partial_victims={}",
                             it->net_name,
                             moving_stage   ? "Moving"
                             : fanout_stage ? "Fanout"
                                            : "Generic",
                             task_complete,
                             existing_route_after &&
                                 routeIsComplete(*existing_route_after),
                             route_size_before, route_size_after,
                             route_stats.preempt_success -
                                 stats_before.preempt_success,
                             route_stats.preempt_complete_victims -
                                 stats_before.preempt_complete_victims,
                             route_stats.preempt_partial_victims -
                                 stats_before.preempt_partial_victims);
                }

                size_t route_xbars_after =
                    heartbeat_sample
                        ? routeCrossbarFragments(existing_route_after)
                        : 0;
                bool route_complete_after =
                    heartbeat_sample && existing_route_after &&
                    routeIsComplete(*existing_route_after);
                logRouteTaskDecision(
                    "loop.result", *it,
                    "complete=" +
                        std::string(task_complete ? "true" : "false") +
                        ", progress=" + (task_progress ? "true" : "false") +
                        ", changed=" + (task_changed ? "true" : "false") +
                        ", mode=" +
                        (moving_stage
                             ? (moving_trunks_stage ? "Moving Trunks"
                                                     : "Moving destinations")
                             : ((fanout_stage || fanout_seed_repair_active)
                                    ? "Fanout"
                                    : "Generic")));
                if (heartbeat_sample)
                {
                    const char *stage_name_now =
                        moving_stage
                            ? (moving_trunks_stage ? "Moving Trunks"
                                                    : "Moving destinations")
                            : ((fanout_stage || fanout_seed_repair_active)
                                   ? "Fanouts routing"
                                   : "Basic routing");
                    fpga::printRepairStatistics(std::cout, stage_name_now);
                    PNR_LOG1(
                        "ROUT",
                        "routeDesign heartbeat: stage={}, pass={}, task={}/{}, "
                        "todo={}, "
                        "net='{}', from='{}' port='{}', to='{}' port='{}', "
                        "fanout={}, "
                        "attempt={}, before(size={},xbars={},complete={}), "
                        "after(size={},xbars={},complete={}), "
                        "result(complete={},progress={},changed={},recursions={"
                        "}), "
                        "pass_progress(done={},advanced={},changed={}), "
                        "stats(tasks={},edge_trials={},edge_ok={},reject_busy={"
                        "},reject_"
                        "busy_src={},reject_busy_dst={},src_deadend_bits={},"
                        "time_ms("
                        "setup={:.3f},name={:.3f},conflict={:.3f},copy={:.3f},"
                        "lease={:."
                        "3f},resolve={:.3f},target={:.3f},state={:.3f},bf_loop="
                        "{:.3f},bf_"
                        "dock={:.3f},bf_commit={:.3f},bf_mat={:.3f},"
                        "passthrough={:.3f},"
                        "find={:.3f},candidates={:.3f},endpoint={:.3f},direct={"
                        ":.3f},"
                        "best_first={:.3f},route={:.3f},attach={:.3f},invoke={:"
                        ".3f},"
                        "distributed(lookup={:.3f},endpoint={:.3f},path={:.3f},"
                        "commit={:.3f},calls={},roots={},nodes={})))",
                        stage_name_now, pass + 1, current_task_index,
                        task_limit_this_pass, route_todo.size(), it->net_name,
                        it->from ? it->from->makeName(FULL_NAME_LIMIT)
                                 : std::string{},
                        it->from_port,
                        it->to ? it->to->makeName(FULL_NAME_LIMIT)
                               : std::string{},
                        it->to_port, it->fanout, it->attempt, route_size_before,
                        route_xbars_before, route_complete_before,
                        route_size_after, route_xbars_after,
                        route_complete_after, task_complete, task_progress,
                        task_changed,
                        task_attempt_budget - route_recursion_budget,
                        completed_this_pass, advanced_this_pass,
                        changed_this_pass, route_stats.task_attempts,
                        route_stats.edge_trials, route_stats.edge_accepted,
                        route_stats.edge_rejected_busy,
                        route_stats.edge_rejected_busy_src,
                        route_stats.edge_rejected_busy_dst, countDeadendBits(),
                        static_cast<double>(route_stats.edge_order_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.edge_name_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.edge_conflict_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.edge_cb_copy_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.edge_lease_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.edge_resolve_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.edge_target_pin_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.edge_state_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.best_first_loop_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.best_first_dock_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.best_first_commit_ns) /
                            1000000.0,
                        static_cast<double>(
                            route_stats.best_first_materialize_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_passthrough_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_find_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_candidate_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_endpoint_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_direct_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_best_first_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_route_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_attach_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.task_invoke_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.distributed_lookup_ns) /
                            1000000.0,
                        static_cast<double>(
                            route_stats.distributed_endpoint_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.distributed_path_ns) /
                            1000000.0,
                        static_cast<double>(route_stats.distributed_commit_ns) /
                            1000000.0,
                        route_stats.distributed_path_calls,
                        route_stats.distributed_path_roots,
                        route_stats.distributed_path_nodes);
                    last_heartbeat_time = std::chrono::steady_clock::now();
                }

                if (task_complete)
                {
                    noteRouteTaskRetired();
                    ++completed_this_pass;
                    if (pnr::movingCompletionRenewsPlacement(
                            true, it->net && it->net->distributed_source))
                    {
                        ++placement_completed_this_pass;
                    }

                    ++active_this_pass;
                    if (moving_stage && !it->fanout && it->from)
                    {
                        moving_pending_seed_sources.erase(
                            sourceRouteKey(it->from, it->from_port));
                    }

                    // Compact once after the pass. Erasing every completed task
                    // here is quadratic for large designs because each erase
                    // moves the tail.
                    it->remove_after_pass = true;
                    ++it;
                    continue;
                }

                if (task_progress)
                {
                    ++advanced_this_pass;
                    if (fanout_stage && heartbeat_advanced_names.size() < 8)
                    {
                        heartbeat_advanced_names.push_back(it->net_name);
                    }

                }

                if (task_changed)
                {
                    ++changed_this_pass;
                    if (fanout_stage && heartbeat_changed_names.size() < 8)
                    {
                        heartbeat_changed_names.push_back(it->net_name);
                    }

                }

                if (task_changed || task_progress)
                {
                    ++active_this_pass;
                    if (fanout_stage && heartbeat_active_names.size() < 8)
                    {
                        heartbeat_active_names.push_back(it->net_name);
                    }

                }

                ++it;
            }

            if (fanout_stage && completed_this_pass == 0 &&
                !heartbeat_attempted_names.empty())
            {
                auto join_names = [](const std::vector<std::string> &names)
                {
                    std::string result;
                    for (const std::string &name : names)
                    {
                        if (!result.empty())
                        {
                            result += " | ";
                        }

                        result += name;
                    }

                    return result;
                };

                PNR_LOG1(
                    "ROUT",
                    "routeDesign fanout zero-complete attempted={} active={} "
                    "advanced={} changed={}",
                    join_names(heartbeat_attempted_names),
                    join_names(heartbeat_active_names),
                    join_names(heartbeat_advanced_names),
                    join_names(heartbeat_changed_names));
            }

        }

        std::erase_if(route_todo, [](const RouteTask &task)
                      { return task.remove_after_pass; });
        if (!task_failed_this_pass)
            retryConstantRepairs();
        if (!task_failed_this_pass && !repair_restart_todo.empty())
        {
            std::vector<RouteTask> *deferred = nullptr;
            if (pass_stage_index == BASIC_STAGE_INDEX)
                deferred = &moving_deferred_todo;
            else if (pass_stage_index == FANOUT_STAGE_INDEX)
                deferred = &moving_destination_todo;
            const auto restarted = routeRepairRestarts(
                routeStageName(pass_stage_index), route_recursion_limit, moving_stage,
                deferred, moving.source_retry_todo, &moving);
            attempted_this_pass += restarted.attempted;
            completed_this_pass += restarted.completed;
            active_this_pass += restarted.completed;
            task_failed_this_pass = restarted.failed;
            if (!task_failed_this_pass)
                retryConstantRepairs();
        }

        updateRouteProgressRemaining(stageRemainingTasks(moving, pass_stage_index));
        if (pnr::routeStageWatchdogRequiresFailure(route_stage_watchdog_expired,
                                                   moving_stage))
        {
            stage_time_charge.finish();
            fail_stage_watchdog(pass_stage_index);
        }

        // Keep a useful moved placement after grounding one incident route. The
        // remaining siblings receive a fresh finite window at this same
        // location.
        pnr::renewMovingTaskWindowsAfterCompletion(
            route_todo,
            moving_focus_inst && placement_completed_this_pass != 0);
        if (moving_focus_inst && placement_completed_this_pass != 0)
        {
            moving.placement_has_completion = true;
        }

        if (!pending_route_todo.empty())
        {
            bool appended_route = false;
            bool appended_fanout = false;
            bool appended_moving = false;
            for (RouteTask &task : pending_route_todo)
            {
                if (moving_trunks_stage && task.fanout)
                {
                    fanout_route_todo.push_back(std::move(task));
                    appended_fanout = true;
                    continue;
                }

                if (moving_focus_inst && !taskMatchesMovingFocus(moving, task))
                {
                    // Repeated source-tree repairs can invalidate the same
                    // external sibling; merge its retry state instead of
                    // growing the pool.
                    pnr::mergeMovingDeferredTask(
                        moving_deferred_todo, task,
                        [](const RouteTask &left, const RouteTask &right)
                        { return sameRouteTask(left, right); },
                        [](RouteTask &old, const RouteTask &replacement)
                        { mergeRouteTaskState(old, replacement); });
                    appended_moving = true;
                    continue;
                }

                // Fanout is a complete logical stage. Demoted Generic victims
                // are conserved for Moving instead of interrupting all active
                // branches.
                if (pnr::deferFanoutRepairToMoving(fanout_stage, task.fanout))
                {
                    moving_deferred_todo.push_back(std::move(task));
                    appended_moving = true;
                    continue;
                }

                if (pnr::deferToFanoutStage(task.fanout, fanout_stage,
                                            moving_stage,
                                            moving_focus_inst != nullptr))
                {
                    fanout_route_todo.push_back(std::move(task));
                    appended_fanout = true;
                    continue;
                }

                route_todo.push_back(std::move(task));
                appended_route = true;
            }

            if (appended_route)
            {
                deduplicateRouteTasks(route_todo);
            }

            if (appended_fanout)
            {
                deduplicateRouteTasks(fanout_route_todo);
            }

            if (appended_moving && !moving_focus_inst)
            {
                deduplicateRouteTasks(moving_deferred_todo);
            }

            pending_route_todo.clear();
        }

        // One amortized Generic pass consumes capacity released by a
        // substantial source-move batch, then control returns immediately to
        // backward routing.
        if (moving_trunks_stage && moving.source_generic_routing_pending)
        {
            moving.source_generic_routing_pending = false;
            moving.relocate_next = !route_todo.empty();
        }

        bool restored_moving_focus = false;
        if (moving_focus_inst && route_todo.empty())
        {
            if (movingFocusIsComplete(*moving_focus_inst))
            {
                markMovingClusterFinished(move_finished_insts,
                                          moving_focus_inst);
            }

            else
            {
                size_t requeued =
                    collectMovingFocusTasks(*moving_focus_inst, route_todo);
                PNR_LOG1("ROUT",
                         "routeDesign moving: inst='{}' focus queue empty but "
                         "incident "
                         "routes remain, requeued {} incident tasks",
                         moving_focus_inst->makeName(FULL_NAME_LIMIT),
                         requeued);
                if (requeued != 0)
                {
                    low_progress_passes = 0;
                    moving.no_completion_passes = 0;
                    moving.relocate_next = pnr::relocateAfterIncidentRequeue(
                        requeued, moving.incident_retries);
                    moving.force_incident_relocation = moving.relocate_next;
                    ++moving.incident_retries;
                    continue;
                }

            }

            PNR_LOG1("ROUT",
                     "routeDesign moving: inst='{}' rerouted, restoring {} "
                     "deferred tasks",
                     moving_focus_inst->makeName(FULL_NAME_LIMIT),
                     moving_deferred_todo.size());
            restoreMovingDeferredTasks(moving);
            moving_focus_inst = nullptr;
            low_progress_passes = 0;
            moving.passes = 0;
            moving.no_completion_passes = 0;
            moving_stage = true;
            // This focus already completed its Generic/Fanout incident routing.
            // Select the next deferred endpoint without a global queue sweep.
            moving.relocate_next =
                pnr::movingRelocatesImmediatelyAfterFocus(moving_trunks_stage);
            restored_moving_focus = true;
        }

        bool basic_mode = !fanout_stage && !fanout_seed_repair_active &&
                          !moving_stage && !moving_focus_inst;
        basic_growth_passes = pnr::updateBasicGrowthPasses(
            basic_mode, before, route_todo.size(), basic_growth_passes);
        bool basic_congestion_handoff = pnr::basicGrowthRequiresHandoff(
            basic_mode, before, route_todo.size(), completed_this_pass,
            advanced_this_pass, basic_growth_passes);
        bool route_low_progress_this_pass =
            completed_this_pass == 0 && advanced_this_pass == 0 &&
            changed_this_pass == 0 && route_todo.size() >= before;
        if ((fanout_stage || moving_stage || moving_focus_inst) &&
            changed_this_pass > 0)
        {
            route_low_progress_this_pass = false;
        }

        if (basic_mode && completed_this_pass == 0 && advanced_this_pass == 0 &&
            changed_this_pass == 0 && route_todo.size() >= before &&
            attempted_this_pass >= task_limit_this_pass)
        {
            route_low_progress_this_pass = true;
        }

        if (fanout_stage)
        {
            if (completed_this_pass == 0 && advanced_this_pass == 0 &&
                changed_this_pass == 0)
            {
                fanout_low_progress_attempts += attempted_this_pass;
            }

            else
            {
                fanout_low_progress_attempts = 0;
            }

            if (!route_todo.empty() &&
                !pnr::fanoutPassMadeProgress(completed_this_pass,
                                             advanced_this_pass,
                                             changed_this_pass) &&
                route_todo.size() >= before)
            {
                ++fanout_no_completion_passes;
            }

            else
            {
                fanout_no_completion_passes = 0;
            }

        }

        else
        {
            fanout_low_progress_attempts = 0;
            fanout_no_completion_passes = 0;
        }

        basic_no_net_progress_passes = pnr::updateBasicNoNetProgressPasses(
            basic_mode, route_todo.size(), basic_best_remaining,
            basic_no_net_progress_passes);
        const bool basic_net_progress_handoff =
            pnr::basicNetProgressRequiresHandoff(basic_mode, route_todo.size(),
                                                 basic_no_net_progress_passes,
                                                 route_recursion_limit);
        if (route_low_progress_this_pass)
        {
            ++low_progress_passes;
        }

        else
        {
            low_progress_passes = 0;
        }

        if (moving_focus_inst && attempted_this_pass != 0 &&
            active_this_pass == 0)
        {
            size_t dropped_complete =
                dropCompletedMovingTasks(route_todo, "inactive focus queue");
            // Focused preemption can invalidate siblings from another source
            // tree. Preserve them for later without letting them abandon this
            // focus.
            size_t deferred_nonincident = pnr::partitionMovingReplacementTasks(
                route_todo, [&](const RouteTask &task)
                { return taskMatchesMovingFocus(moving, task); },
                [&](const RouteTask &task)
                { appendUniqueRouteTask(moving_deferred_todo, task); });
            if (deferred_nonincident != 0)
            {
                PNR_LOG1("ROUT",
                         "routeDesign moving: deferred {} non-incident tasks "
                         "generated during focused routing for inst='{}'",
                         deferred_nonincident,
                         moving_focus_inst->makeName(FULL_NAME_LIMIT));
            }

            if (route_todo.empty())
            {
                if (movingFocusIsComplete(*moving_focus_inst))
                {
                    markMovingClusterFinished(move_finished_insts,
                                              moving_focus_inst);
                }

                else
                {
                    size_t requeued = collectMovingFocusTasks(
                        *moving_focus_inst, route_todo);
                    PNR_LOG1(
                        "ROUT",
                        "routeDesign moving: inst='{}' inactive queue empty "
                        "but "
                        "incident routes remain, requeued {} incident tasks",
                        moving_focus_inst->makeName(FULL_NAME_LIMIT), requeued);
                    if (requeued != 0)
                    {
                        moving.relocate_next =
                            pnr::relocateAfterIncidentRequeue(
                                requeued, moving.incident_retries);
                        moving.force_incident_relocation = moving.relocate_next;
                        ++moving.incident_retries;
                        low_progress_passes = 0;
                        moving.no_completion_passes = 0;
                        continue;
                    }

                    moving.blocked_until_epoch[movingClusterKey(
                        moving_focus_inst)] =
                        moving.relocation_epoch +
                        movingCooldownEpochs(moving_focus_inst);
                }

                PNR_LOG1("ROUT",
                         "routeDesign moving: focus inst='{}' had {} complete "
                         "inactive "
                         "tasks, restoring {} deferred tasks",
                         moving_focus_inst->makeName(FULL_NAME_LIMIT),
                         dropped_complete, moving_deferred_todo.size());
                restoreMovingDeferredTasks(moving);
                moving_focus_inst = nullptr;
                low_progress_passes = 0;
                moving.passes = 0;
                moving.no_completion_passes = 0;
                // This focus has no incomplete incident work; select the next
                // deferred endpoint without a global queue sweep.
                moving.relocate_next =
                    pnr::movingRelocatesImmediatelyAfterFocus(
                        moving_trunks_stage);
                continue;
            }

            bool has_route_into_focus = std::any_of(
                route_todo.begin(), route_todo.end(), [&](const RouteTask &task)
                { return movingFocusContainsEndpoint(moving, task.to); });
            bool has_route_out_of_focus = std::any_of(
                route_todo.begin(), route_todo.end(),
                [&](const RouteTask &task)
                {
                    return movingFocusContainsEndpoint(moving, task.from) &&
                           !movingFocusContainsEndpoint(moving, task.to);
                });
            if (pnr::movingFocusHandsOffToLoads(moving_trunks_stage,
                                                has_route_into_focus,
                                                has_route_out_of_focus))
            {
                PNR_LOG1(
                    "ROUT",
                    "routeDesign moving: focus inst='{}' has only downstream "
                    "load "
                    "work; preserving its placement and handing off {} routes",
                    moving_focus_inst->makeName(FULL_NAME_LIMIT),
                    route_todo.size());
                markMovingClusterFinished(move_finished_insts,
                                          moving_focus_inst);
                restoreMovingDeferredTasks(moving);
                moving_focus_inst = nullptr;
                moving.passes = 0;
                low_progress_passes = 0;
                moving.no_completion_passes = 0;
                // Downstream loads are independent future focuses. Select the
                // next deferred endpoint instead of globally routing the
                // restored queue.
                moving.relocate_next = true;
                continue;
            }

            PNR_LOG1(
                "ROUT",
                "routeDesign moving: focus inst='{}' made no active route "
                "work, dropped_complete={}, active_left={}; retaining the "
                "placement for its bounded retry window with {} deferred tasks",
                moving_focus_inst->makeName(FULL_NAME_LIMIT), dropped_complete,
                route_todo.size(), moving_deferred_todo.size());
        }

        if (!route_todo.empty())
        {
            moving.no_completion_passes = pnr::updateMovingNoCompletionPasses(
                moving.no_completion_passes, moving_stage, completed_this_pass);
        }

        else
        {
            moving.no_completion_passes = 0;
        }

        bool route_blocked_this_pass = active_this_pass == 0;
        bool start_fanout_after_pass = false;
        bool start_moving_trunks_after_pass = false;
        bool start_moving_after_pass = false;
        bool fanout_full_low_progress_cycle =
            fanout_stage && !route_todo.empty() &&
            fanout_low_progress_attempts >= route_todo.size() * 16;
        bool fanout_no_completion_exhausted =
            fanout_stage && !route_todo.empty() &&
            fanout_no_completion_passes >=
                std::max(20, route_recursion_limit * 4);
        bool fanout_low_progress_exhausted =
            fanout_stage && !route_todo.empty() &&
            pnr::fanoutShouldHandOff(stage_pass, completed_this_pass,
                                     route_recursion_limit);
        bool fanout_blocked_with_unfinished =
            fanout_full_low_progress_cycle &&
            (route_blocked_this_pass || low_progress_passes >= 3);
        fanout_blocked_with_unfinished =
            fanout_blocked_with_unfinished || fanout_no_completion_exhausted;
        fanout_blocked_with_unfinished =
            fanout_blocked_with_unfinished || fanout_low_progress_exhausted;
        bool basic_blocked_with_unfinished =
            !fanout_stage && !fanout_seed_repair_active && !moving_stage &&
            !moving_focus_inst && !route_todo.empty() &&
            (route_blocked_this_pass || low_progress_passes >= 3 ||
             basic_net_progress_handoff || route_stage_watchdog_expired ||
             pnr::fanoutSeedRepairPassesExhausted(
                 fanout_seed_repair_active, stage_pass, route_recursion_limit));
        if (!fanout_stage && !fanout_seed_repair_active && !moving_stage &&
            !moving_focus_inst &&
            (route_blocked_this_pass || low_progress_passes >= 3))
        {
            if (route_todo.empty() && !fanout_route_todo.empty())
            {
                start_fanout_after_pass = true;
            }

        }

        int moving_focus_pass_limit =
            moving_focus_inst && moving.placement_has_completion
                ? pnr::movingUsefulPlacementRetryLimit(route_recursion_limit,
                                                       route_todo.size())
                : route_recursion_limit;
        if (moving_focus_inst)
        {
            // Charge the current placement for each pass without completion.
            moving.placement_passes =
                pnr::updateMovingPlacementNoProgressPasses(
                    moving.placement_passes,
                    placement_completed_this_pass != 0);
        }

        bool focus_pass_exhausted =
            moving_focus_inst &&
            pnr::movingPlacementPassesExhausted(moving.placement_passes,
                                                moving_focus_pass_limit);
        bool unfocused_moving_pass_exhausted =
            moving_stage && !moving_focus_inst &&
            pnr::movingPlacementPassesExhausted(stage_pass,
                                                route_recursion_limit);
        bool unfocused_moving_no_completion_exhausted =
            moving_stage && !moving_focus_inst &&
            moving.no_completion_passes >= route_recursion_limit;
        bool focus_moving_no_completion_exhausted =
            moving_focus_inst &&
            moving.no_completion_passes >=
                pnr::movingFocusNoCompletionLimit(moving_focus_pass_limit);
        bool focus_task_no_progress_exhausted =
            moving_focus_inst &&
            std::any_of(route_todo.begin(), route_todo.end(),
                        [&](const RouteTask &task)
                        {
                            return pnr::movingTaskNoProgressExhausted(
                                task.no_progress_passes,
                                moving_focus_pass_limit);
                        });
        bool focus_retry_window_exhausted =
            focus_moving_no_completion_exhausted ||
            focus_task_no_progress_exhausted || focus_pass_exhausted;
        bool focus_blocked_this_pass = pnr::focusedMovingPassIsBlocked(
            route_blocked_this_pass, focus_retry_window_exhausted);
        bool should_move_unfocused =
            moving_stage && !moving_focus_inst &&
            (route_blocked_this_pass || low_progress_passes >= 3 ||
             unfocused_moving_pass_exhausted ||
             unfocused_moving_no_completion_exhausted);
        bool should_move_focus =
            moving_focus_inst &&
            (pnr::focusedMovingShouldRelocate(
                focus_blocked_this_pass, low_progress_passes,
                moving_focus_pass_limit,
                focus_moving_no_completion_exhausted ||
                    focus_task_no_progress_exhausted,
                focus_pass_exhausted));
        if (pnr::movingStageShouldRelocate(
                restored_moving_focus, moving_focus_inst != nullptr,
                route_todo.size(), before, should_move_unfocused,
                should_move_focus))
        {
            start_moving_after_pass = true;
        }

        if (route_todo.empty() && fanout_stage && !moving_stage &&
            !fanout_route_todo.empty())
        {
            fanout_stage = false;
            start_fanout_after_pass = true;
        }

        if (moving_trunks_stage &&
            pnr::movingSourcesReachedZero(route_todo.size(),
                                          moving_deferred_todo.size() +
                                              moving.source_retry_todo.size(),
                                          moving_focus_inst != nullptr))
        {
            moving_trunks_completed = true;
            moving_trunks_stage = false;
            moving_stage = false;
            start_fanout_after_pass = !fanout_route_todo.empty();
            start_moving_after_pass =
                fanout_route_todo.empty() && !moving_destination_todo.empty();
            PNR_LOG1("ROUT",
                     "routeDesign Moving Trunks completed with zero trunks; "
                     "releasing {} suffixes to Fanouts",
                     fanout_route_todo.size());
        }

        if (route_todo.empty() && !fanout_stage && !moving_stage &&
            !moving_trunks_completed)
        {
            start_moving_trunks_after_pass = true;
        }

        else if (route_todo.empty() && !fanout_stage && !moving_stage &&
                 !fanout_route_todo.empty())
        {
            start_fanout_after_pass = true;
        }

        if (moving_trunks_completed && route_todo.empty() &&
            fanout_route_todo.empty() && !moving_stage &&
            (!moving_destination_todo.empty() || !moving_deferred_todo.empty()))
        {
            start_moving_after_pass = true;
        }

        auto route_end_time = std::chrono::steady_clock::now();
        double route_seconds = elapsedSeconds(epoch_start_time, route_end_time);
        double epoch_seconds = stage_time_charge.finish();
        double total_seconds = elapsedSeconds(route_start_time, route_end_time);

        route_stage_deadline_enabled = false;
        ++pass_stage_report.passes;
        pass_stage_report.remaining_tasks = route_todo.size();
        pass_stage_report.attempted += attempted_this_pass;
        pass_stage_report.completed += completed_this_pass;
        pass_stage_report.active += active_this_pass;
        pass_stage_report.advanced += advanced_this_pass;
        pass_stage_report.changed += changed_this_pass;
        pass_stage_report.searches += route_stats.route_searches;
        pass_stage_report.pops += route_stats.search_pops;
        pass_stage_report.edge_trials += route_stats.edge_trials;
        pass_stage_report.edge_accepted += route_stats.edge_accepted;
        pass_stage_report.reject_busy += route_stats.edge_rejected_busy;
        pass_stage_report.reject_target += route_stats.edge_rejected_no_target;
        pass_stage_report.reject_deadend +=
            route_stats.edge_rejected_deadend +
            route_stats.edge_rejected_src_deadend;
        pass_stage_report.preempt_attempts += route_stats.preempt_attempts;
        pass_stage_report.preempt_success += route_stats.preempt_success;
        pass_stage_report.preempt_complete_victims +=
            route_stats.preempt_complete_victims;
        pass_stage_report.preempt_partial_victims +=
            route_stats.preempt_partial_victims;
        pass_stage_report.preempt_removed_fragments +=
            route_stats.preempt_removed_fragments;
        pass_stage_report.preempt_takeoff_complete_victims +=
            route_stats.preempt_takeoff_complete_victims;
        pass_stage_report.preempt_takeoff_partial_victims +=
            route_stats.preempt_takeoff_partial_victims;
        pass_stage_report.preempt_grounding_complete_victims +=
            route_stats.preempt_grounding_complete_victims;
        pass_stage_report.preempt_grounding_partial_victims +=
            route_stats.preempt_grounding_partial_victims;
        pass_stage_report.deadend_marks += route_stats.src_deadend_marks;

        const char *stage_name =
            moving_stage ? (moving_trunks_stage ? "Moving Trunks"
                                                 : "Moving destinations")
                         : ((fanout_stage || fanout_seed_repair_active)
                                ? "Fanouts routing"
                                : "Basic routing");
        PNR_LOG1(
            "ROUT",
            "routeDesign pass: {}, stage_pass={}, stage={}, todo: {} -> {}, "
            "completed={}, active={}, advanced={}, changed={}, attempted={}/{}",
            pass + 1, stage_pass, stage_name, before, route_todo.size(),
            completed_this_pass, active_this_pass, advanced_this_pass,
            changed_this_pass, attempted_this_pass, task_limit_this_pass);
        // Explicit offline audit: inspect a consistent pass boundary, never
        // repair leases or change routing decisions. Stop deliberately after
        // the report.
        if (const char *audit_pass = std::getenv("SCALEPNR_AUDIT_FANOUT_PASS");
            audit_pass && fanout_stage && !moving_stage &&
            stage_pass == std::atoi(audit_pass))
        {
            const char *audit_path = std::getenv("SCALEPNR_CONGESTION_LOG");
            std::ofstream audit_out(audit_path ? audit_path
                                               : "routing_congestion.log");
            if (!audit_out)
                throw std::runtime_error("cannot write full congestion audit");
            std::unordered_set<rtl::Net *> unique_nets;
            for (rtl::Module &module : tech->design.modules)
                for (rtl::Net &net : module.nets)
                    unique_nets.insert(&net);
            for (const auto &[source, nets] : source_route_nets)
                unique_nets.insert(nets.begin(), nets.end());
            std::vector<rtl::Net *> nets(unique_nets.begin(),
                                         unique_nets.end());
            // This pass-boundary dump is read-only; share its authoritative
            // scan.
            fpga::CongestionAuditIndex ownership_index(nets);
            fpga::CongestionAudit total;
            size_t tiles = 0;
            PNR_LOG1("ROUT",
                     "Full congestion audit starting: Fanouts pass={}, nets={}",
                     stage_pass, nets.size());
            for (int y = 0; y < fpga->size_height; ++y)
            {
                for (int x = 0; x < fpga->size_width; ++x)
                {
                    auto *tile = fpga->getTile(x, y);
                    if (!tile)
                        continue;
                    auto result = fpga::auditTileCongestion(*tile, audit_out,
                                                            ownership_index);
                    ++tiles;
                    total.leased_nodes += result.leased_nodes;
                    total.orphan_leases += result.orphan_leases;
                    total.missing_leases += result.missing_leases;
                    total.missing_registrations += result.missing_registrations;
                    total.stale_registrations += result.stale_registrations;
                    total.conflicting_driver_nodes +=
                        result.conflicting_driver_nodes;
                }

                audit_out.flush();
                if (y % 10 == 0)
                    PNR_LOG1("ROUT",
                             "Full congestion audit row={}/{}, tiles={}, "
                             "unowned={}, missing={}",
                             y, fpga->size_height, tiles, total.orphan_leases,
                             total.missing_leases);
            }

            audit_out << "FULL_AUDIT stage_pass=" << stage_pass
                      << " tiles=" << tiles << " leased=" << total.leased_nodes
                      << " unowned=" << total.orphan_leases
                      << " missing_lease=" << total.missing_leases
                      << " missing_registration=" << total.missing_registrations
                      << " stale_registration=" << total.stale_registrations
                      << " conflicting_drivers="
                      << total.conflicting_driver_nodes << '\n';
            audit_out.close();
            PNR_LOG1("ROUT",
                     "Full congestion audit finished: tiles={}, leased={}, "
                     "unowned={}, missing={}, missing_registration={}, "
                     "stale_registration={}, conflicting_drivers={}",
                     tiles, total.leased_nodes, total.orphan_leases,
                     total.missing_leases, total.missing_registrations,
                     total.stale_registrations, total.conflicting_driver_nodes);
            throw std::runtime_error("diagnostic stop after full congestion "
                                     "audit (not a routing pass)");
        }

        if (envFlagEnabled("SCALEPNR_ROUTE_PASS_DETAIL"))
        {
            size_t empty_routes = 0;
            size_t takeoff_routes = 0;
            size_t prefix_routes = 0;
            for (const RouteTask &task : route_todo)
            {
                const std::vector<Wire> *route =
                    findBoundRoute(task.net, task.from, task.to, task.from_port,
                                   task.to_port, task.net_name);
                size_t crossbars = routeCrossbarFragments(route);
                if (!route || route->empty() || crossbars == 0)
                {
                    ++empty_routes;
                }

                else if (crossbars == 1)
                {
                    ++takeoff_routes;
                }

                else
                {
                    ++prefix_routes;
                }

            }

            PNR_LOG1(
                "ROUT",
                "routeDesign pass state: stage={}, empty={}, takeoff={}, "
                "prefix={}, "
                "preempt={}/{}, victims(complete={},partial={},fragments={}), "
                "by_kind(takeoff={}/{},grounding={}/{}), "
                "deadend_bits={}",
                stage_name, empty_routes, takeoff_routes, prefix_routes,
                route_stats.preempt_success, route_stats.preempt_attempts,
                route_stats.preempt_complete_victims,
                route_stats.preempt_partial_victims,
                route_stats.preempt_removed_fragments,
                route_stats.preempt_takeoff_complete_victims,
                route_stats.preempt_takeoff_partial_victims,
                route_stats.preempt_grounding_complete_victims,
                route_stats.preempt_grounding_partial_victims,
                countDeadendBits());
            PNR_LOG1(
                "ROUT",
                "routeDesign scheduler: pass={}, stage_pass={}, stage={}, "
                "low_progress={}, low_progress_now={}, blocked={}, "
                "basic_no_net_progress={}, "
                "fanout_no_completion={}, fanout_no_completion_exhausted={}, "
                "focus_exhausted={}, unfocused_exhausted={}, "
                "no_completion_exhausted={}, focus_no_completion_exhausted={}, "
                "no_completion_passes={}, focus_limit={}, moving_passes={}, "
                "placement_passes={}, focus='{}', pending={}, "
                "fanout_deferred={}, "
                "moving_deferred={}, fanout_stage={}, moving_stage={}, "
                "next_fanout={}, next_moving={}",
                pass + 1, stage_pass, stage_name, low_progress_passes,
                route_low_progress_this_pass, route_blocked_this_pass,
                basic_no_net_progress_passes, fanout_no_completion_passes,
                fanout_no_completion_exhausted, focus_pass_exhausted,
                unfocused_moving_pass_exhausted,
                unfocused_moving_no_completion_exhausted,
                focus_moving_no_completion_exhausted,
                moving.no_completion_passes, moving_focus_pass_limit,
                moving.passes, moving.placement_passes,
                moving_focus_inst ? moving_focus_inst->makeName(FULL_NAME_LIMIT)
                                  : std::string{},
                pending_route_todo.size(), fanout_route_todo.size(),
                moving_deferred_todo.size(), fanout_stage, moving_stage,
                start_fanout_after_pass, start_moving_after_pass);
            PNR_LOG1(
                "ROUT",
                "routeDesign time: pass={}, epoch={:.3f}s, route={:.3f}s, "
                "total={:.3f}s, tasks_per_sec={:.1f}, trials_per_sec={:.1f}",
                pass + 1, epoch_seconds, route_seconds, total_seconds,
                route_seconds > 0.0
                    ? static_cast<double>(route_stats.task_attempts) /
                          route_seconds
                    : 0.0,
                route_seconds > 0.0
                    ? static_cast<double>(route_stats.edge_trials) /
                          route_seconds
                    : 0.0);
            PNR_LOG1(
                "ROUT",
                "routeDesign stats: tasks={}, new={}, cont={}, done={}, "
                "partial_start={}, partial_adv={}, rip={}, backtry={}, "
                "backok={}, backfrag={}, rollback={}, preempt={}/{}, "
                "no_src={}/depth0:{} joint_path:{}, src_deadend={}, "
                "src_deadend_tiles={}, src_deadend_bits={}, failed={}, "
                "searches={}, pops={}, deadend_tile_pops={}, "
                "src_deadend_tile_pops={}, edge_trials={}, edge_ok={}, "
                "reject(name={},busy={},busy_dst={},busy_src={},busy_local={},"
                "target={},deadend={},src_deadend={})",
                route_stats.task_attempts, route_stats.new_attempts,
                route_stats.continuation_attempts, route_stats.completed,
                route_stats.partial_started, route_stats.partial_advanced,
                route_stats.rip_backs, route_stats.backstep_attempts,
                route_stats.backstep_success, route_stats.backstep_fragments,
                route_stats.commit_rollbacks, route_stats.preempt_success,
                route_stats.preempt_attempts, route_stats.no_src_nodes,
                route_stats.no_src_nodes_depth0,
                route_stats.no_src_nodes_with_joint_path,
                route_stats.src_deadend_marks, countDeadendTiles(),
                countDeadendBits(), route_stats.failed,
                route_stats.route_searches, route_stats.search_pops,
                route_stats.pops_on_deadend_tile,
                route_stats.pops_on_src_deadend_tile, route_stats.edge_trials,
                route_stats.edge_accepted, route_stats.edge_rejected_no_name,
                route_stats.edge_rejected_busy,
                route_stats.edge_rejected_busy_dst,
                route_stats.edge_rejected_busy_src,
                route_stats.edge_rejected_busy_local,
                route_stats.edge_rejected_no_target,
                route_stats.edge_rejected_deadend,
                route_stats.edge_rejected_src_deadend);
            PNR_LOG1("ROUT",
                     "routeDesign outcomes: already_done={}, "
                     "new(done={},partial={},empty={},failed={}), "
                     "cont(done={},advanced={},noadv={},rip={},empty={})",
                     route_stats.already_complete, route_stats.new_completed,
                     route_stats.new_partial, route_stats.new_empty,
                     route_stats.new_failed, route_stats.cont_completed,
                     route_stats.cont_advanced, route_stats.cont_no_advance,
                     route_stats.cont_failed_rip,
                     route_stats.cont_failed_empty);
            PNR_LOG1("ROUT",
                     "routeDesign depth: pops={}, trials={}, ok={}, back={}, "
                     "rollback={}, deadend={}, partial={}, done={}",
                     statArray(route_stats.pops_by_depth),
                     statArray(route_stats.trials_by_depth),
                     statArray(route_stats.accepted_by_depth),
                     statArray(route_stats.backsteps_by_depth),
                     statArray(route_stats.rollbacks_by_depth),
                     statArray(route_stats.deadends_by_depth),
                     statArray(route_stats.partial_by_depth),
                     statArray(route_stats.completed_by_depth));
            if (route_stats.has_last_busy)
            {
                PNR_LOG1(
                    "ROUT",
                    "routeDesign last_busy: coord=({},{}), depth={}, local={}, "
                    "src={}, src_jump={}, dst_jump={}, local_mask={}",
                    route_stats.last_busy_coord.x,
                    route_stats.last_busy_coord.y, route_stats.last_busy_depth,
                    route_stats.last_busy_local, route_stats.last_busy_src,
                    maskString(route_stats.last_busy_src_mask),
                    maskString(route_stats.last_busy_dst_mask),
                    maskString(route_stats.last_busy_local_mask));
            }

            if (route_stats.has_last_no_src)
            {
                PNR_LOG1("ROUT",
                         "routeDesign last_no_src: coord=({},{}), depth={}, "
                         "local={}, "
                         "joint_mask={}",
                         route_stats.last_no_src_coord.x,
                         route_stats.last_no_src_coord.y,
                         route_stats.last_no_src_depth,
                         route_stats.last_no_src_local,
                         maskString(route_stats.last_no_src_joint_mask));
            }

            if (route_stats.has_last_deadend_mark)
            {
                PNR_LOG1("ROUT",
                         "routeDesign last_deadend: net='{}', src=({},{}):{}",
                         route_stats.last_deadend_net,
                         route_stats.last_src_deadend_coord.x,
                         route_stats.last_src_deadend_coord.y,
                         route_stats.last_src_deadend_node);
            }

            if (envFlagEnabled("SCALEPNR_ROUTE_PROFILE"))
            {
                PNR_LOG1(
                    "ROUT",
                    "routeDesign hotpath: setup_ms={:.3f}, name_ms={:.3f}, "
                    "conflict_ms={:.3f}, priority_ms={:.3f}, copy_ms={:.3f}, "
                    "lease_ms={:.3f}, "
                    "resolve_ms={:.3f}, target_ms={:.3f}, state_ms={:.3f}, "
                    "bf_loop_ms={:.3f}, bf_dock_ms={:.3f}, "
                    "bf_commit_ms={:.3f}, "
                    "bf_mat_ms={:.3f}, passthrough_ms={:.3f}, find_ms={:.3f}, "
                    "candidates_ms={:.3f}, endpoint_ms={:.3f}, "
                    "direct_ms={:.3f}, "
                    "best_first_ms={:.3f}, route_ms={:.3f}, attach_ms={:.3f}",
                    static_cast<double>(route_stats.edge_order_ns) / 1000000.0,
                    static_cast<double>(route_stats.edge_name_ns) / 1000000.0,
                    static_cast<double>(route_stats.edge_conflict_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.edge_priority_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.edge_cb_copy_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.edge_lease_ns) / 1000000.0,
                    static_cast<double>(route_stats.edge_resolve_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.edge_target_pin_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.edge_state_ns) / 1000000.0,
                    static_cast<double>(route_stats.best_first_loop_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.best_first_dock_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.best_first_commit_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.best_first_materialize_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.task_passthrough_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.task_find_ns) / 1000000.0,
                    static_cast<double>(route_stats.task_candidate_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.task_endpoint_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.task_direct_ns) / 1000000.0,
                    static_cast<double>(route_stats.task_best_first_ns) /
                        1000000.0,
                    static_cast<double>(route_stats.task_route_ns) / 1000000.0,
                    static_cast<double>(route_stats.task_attach_ns) /
                        1000000.0);
            }

        }

        int basic_rest_dump_count = -1;
        if (const char *dump_count_env =
                std::getenv("SCALEPNR_DEBUG_BASIC_REST_COUNT"))
        {
            char *end = nullptr;
            long parsed = std::strtol(dump_count_env, &end, 10);
            if (end != dump_count_env && parsed > 0 && parsed < 100000)
            {
                basic_rest_dump_count = static_cast<int>(parsed);
            }

        }

        if (basic_mode && !basic_rest_diagnostics_dumped &&
            !route_todo.empty() &&
            static_cast<int>(route_todo.size()) == basic_rest_dump_count)
        {
            basic_rest_diagnostics_dumped = true;
            dumpBasicUnfinishedDiagnosticsLog(route_todo, stage_pass,
                                              "basic rest-count diagnostics");
        }

        if (!fanout_stage && !fanout_seed_repair_active && !moving_stage)
        {
            if (const char *debug_stop_pass =
                    std::getenv("SCALEPNR_DEBUG_STOP_BASIC_PASS"))
            {
                int debug_pass = std::atoi(debug_stop_pass);
                if (debug_pass > 0 && stage_pass >= debug_pass)
                {
                    std::string debug_dump =
                        "/tmp/scalepnr_basic_debug_state.txt";
                    bool compact_debug =
                        envFlagEnabled("SCALEPNR_DEBUG_BASIC_COMPACT");
                    if (!compact_debug)
                    {
                        dumpFullRoutingState(
                            debug_dump, route_todo, fanout_route_todo,
                            pending_route_todo, moving_deferred_todo,
                            tech ? &tech->design : nullptr);
                        dumpBasicUnfinishedDiagnosticsLog(
                            route_todo, stage_pass, "debug stop pass");
                    }

                    size_t debug_task_limit = route_todo.size();
                    if (compact_debug)
                    {
                        debug_task_limit =
                            std::min<size_t>(debug_task_limit, 16);
                    }

                    for (size_t task_index = 0; task_index < debug_task_limit;
                         ++task_index)
                    {
                        const RouteTask &task = route_todo[task_index];
                        PNR_LOG1("ROUT",
                                 "routeDesign Basic debug task[{}]: net='{}', "
                                 "from='{}' type='{}' "
                                 "port='{}' tile=({},{})/{}, to='{}' type='{}' "
                                 "port='{}' "
                                 "tile=({},{})/{}, attempt={}, fanout={}",
                                 task_index, task.net_name,
                                 task.from
                                     ? task.from->makeName(FULL_NAME_LIMIT)
                                     : std::string{},
                                 task.from && task.from->cell_ref.peer
                                     ? task.from->cell_ref->type
                                     : std::string{},
                                 task.from_port,
                                 task.from && task.from->tile.peer
                                     ? task.from->tile->coord.x
                                     : -1,
                                 task.from && task.from->tile.peer
                                     ? task.from->tile->coord.y
                                     : -1,
                                 task.from ? task.from->pos : -1,
                                 task.to ? task.to->makeName(FULL_NAME_LIMIT)
                                         : std::string{},
                                 task.to && task.to->cell_ref.peer
                                     ? task.to->cell_ref->type
                                     : std::string{},
                                 task.to_port,
                                 task.to && task.to->tile.peer
                                     ? task.to->tile->coord.x
                                     : -1,
                                 task.to && task.to->tile.peer
                                     ? task.to->tile->coord.y
                                     : -1,
                                 task.to ? task.to->pos : -1, task.attempt,
                                 task.fanout);
                    }

                    failRouting(route_todo.empty() ? nullptr
                                                   : &route_todo.front(),
                                "Basic debug stop");
                    PNR_ASSERT(
                        false,
                        "routeDesign stopped after Basic pass {} with {} "
                        "unfinished route tasks{}",
                        stage_pass, route_todo.size(),
                        compact_debug ? ""
                                      : std::format("; state dumped to '{}'",
                                                    debug_dump));
                }

            }

        }

        if (basic_blocked_with_unfinished)
        {
            for (const RouteTask &task : route_todo)
            {
                PNR_ASSERT(!task.net || !task.net->distributed_source,
                           "constant route '{}' escaped into Basic routing",
                           task.net_name);
            }

        }

        if (basic_blocked_with_unfinished)
        {
            std::string debug_dump = "/tmp/scalepnr_basic_blocked_state.txt";
            if (pnr::routeHandoffStateDumpEnabled(
                    envFlagEnabled("SCALEPNR_ROUTE_HANDOFF_DUMP"),
                    envFlagEnabled("SCALEPNR_SKIP_TIMEOUT_DUMP"),
                    envFlagEnabled("SCALEPNR_SKIP_STATE_DUMP")))
            {
                dumpFullRoutingState(debug_dump, route_todo, fanout_route_todo,
                                     pending_route_todo, moving_deferred_todo,
                                     tech ? &tech->design : nullptr);
            }

            else
            {
                debug_dump = "disabled by routing state-dump policy";
            }

            dumpBasicUnfinishedDiagnosticsLog(route_todo, stage_pass,
                                              "basic blocked");
            const RouteTask &first_task = route_todo.front();
            PNR_LOG1("ROUT",
                     "routeDesign Basic routing blocked with {} unfinished "
                     "trunk tasks; "
                     "state dump='{}'; conserving work for later stages; first "
                     "net='{}' "
                     "from='{}'/'{}' to='{}'/'{}'",
                     route_todo.size(), debug_dump, first_task.net_name,
                     first_task.from
                         ? first_task.from->makeName(FULL_NAME_LIMIT)
                         : std::string{},
                     first_task.from_port,
                     first_task.to ? first_task.to->makeName(FULL_NAME_LIMIT)
                                   : std::string{},
                     first_task.to_port);
        }

        if (fanout_blocked_with_unfinished && !route_stage_watchdog_expired &&
            !task_failed_this_pass)
        {
            const RouteTask &first_task = route_todo.front();
            std::string first_net_name = first_task.net_name;
            std::string first_from_name =
                first_task.from ? first_task.from->makeName(FULL_NAME_LIMIT)
                                : std::string{};
            std::string first_from_port = first_task.from_port;
            std::string first_to_name =
                first_task.to ? first_task.to->makeName(FULL_NAME_LIMIT)
                              : std::string{};
            std::string first_to_port = first_task.to_port;
            size_t blocked_task_count = route_todo.size();
            size_t blocked_low_progress_attempts = fanout_low_progress_attempts;
            std::string debug_dump = "/tmp/scalepnr_fanout_blocked_state.txt";
            if (pnr::routeHandoffStateDumpEnabled(
                    envFlagEnabled("SCALEPNR_ROUTE_HANDOFF_DUMP"),
                    envFlagEnabled("SCALEPNR_SKIP_TIMEOUT_DUMP"),
                    envFlagEnabled("SCALEPNR_SKIP_STATE_DUMP")))
            {
                dumpFullRoutingState(debug_dump, route_todo, fanout_route_todo,
                                     pending_route_todo, moving_deferred_todo,
                                     tech ? &tech->design : nullptr);
            }

            else
            {
                debug_dump = "disabled by routing state-dump policy";
            }

            logTargetTileEntryTable(first_task, "Fanouts blocked");
            std::vector<RouteTask> seed_tasks;
            std::vector<RouteTask> deferred_fanout_tasks;
            for (RouteTask &task : route_todo)
            {
                if (task.fanout)
                {
                    deferred_fanout_tasks.push_back(std::move(task));
                }

                else
                {
                    seed_tasks.push_back(std::move(task));
                }

            }

            if (!seed_tasks.empty())
            {
                route_todo = std::move(seed_tasks);
                fanout_route_todo.insert(
                    fanout_route_todo.end(),
                    std::make_move_iterator(deferred_fanout_tasks.begin()),
                    std::make_move_iterator(deferred_fanout_tasks.end()));
                fanout_stage = false;
                moving_trunks_stage = false;
                moving_stage = false;
                fanout_seed_repair_active = true;
                resetPassPreemptionState();
                low_progress_passes = 0;
                basic_no_net_progress_passes = 0;
                fanout_no_completion_passes = 0;
                fanout_low_progress_attempts = 0;
                stage_pass = 0;
                PNR_LOG1(
                    "ROUT",
                    "routeDesign Fanouts routing blocked with {} unfinished "
                    "tasks "
                    "after {} low_progress attempts; state dumped to '{}'; "
                    "repairing "
                    "{} demoted seed tasks inside Fanouts before resuming {} "
                    "suffixes; first "
                    "net='{}' from='{}'/'{}' to='{}'/'{}'",
                    blocked_task_count, blocked_low_progress_attempts,
                    debug_dump, route_todo.size(), deferred_fanout_tasks.size(),
                    first_net_name, first_from_name, first_from_port,
                    first_to_name, first_to_port);
            }

            else
            {
                route_todo = std::move(deferred_fanout_tasks);
                start_moving_after_pass = true;
                PNR_LOG1(
                    "ROUT",
                    "routeDesign Fanouts routing blocked with {} unfinished "
                    "tasks "
                    "after {} low_progress attempts; state dumped to '{}'; "
                    "first "
                    "net='{}' from='{}'/'{}' to='{}'/'{}'; switching to Moving",
                    route_todo.size(), blocked_low_progress_attempts,
                    debug_dump, first_net_name, first_from_name,
                    first_from_port, first_to_name, first_to_port);
            }

        }

        bool stage_timeout_reached =
            route_stage_deadline_expired ||
            pnr::routeStageTimeoutIsFatal(
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now() -
                    stage_wall_starts[pass_stage_index])
                    .count(),
                pass_stage_timeout_seconds, !route_todo.empty());
        if (stage_timeout_reached)
            fail_stage_timeout(pass_stage_index);
        else if (route_stage_watchdog_expired)
            fail_stage_watchdog(pass_stage_index);
        bool basic_timeout_handoff = stage_timeout_reached &&
                                     pass_stage_index == BASIC_STAGE_INDEX &&
                                     !route_todo.empty();
        bool basic_stage_handoff =
            pnr::basicStageRequiresHandoff(basic_timeout_handoff,
                                           basic_congestion_handoff,
                                           basic_blocked_with_unfinished) ||
            (task_failed_this_pass && pass_stage_index == BASIC_STAGE_INDEX);
        bool fanout_timeout_handoff = stage_timeout_reached &&
                                      pass_stage_index == FANOUT_STAGE_INDEX &&
                                      !route_todo.empty();
        const bool fanout_budget_handoff =
            pnr::fanoutStageBudgetRequiresHandoff(
                pass_stage_index == FANOUT_STAGE_INDEX, fanout_timeout_handoff,
                route_stage_watchdog_expired) ||
            (task_failed_this_pass && pass_stage_index == FANOUT_STAGE_INDEX);
        if (basic_stage_handoff)
        {
            const size_t unfinished_basic = route_todo.size();
            if (basic_congestion_handoff)
            {
                dumpBasicUnfinishedDiagnosticsLog(
                    route_todo, stage_pass, "Basic congestion-growth handoff",
                    false);
            }

            // Deferred siblings may still name the logical source that existed
            // before a Generic seed inserted its physical passthrough endpoint.
            for (RouteTask &fanout_task : fanout_route_todo)
            {
                canonicalizeRouteTaskSource(fanout_task);
            }

            pass_stage_report.timed_out = basic_timeout_handoff;
            pass_stage_report.watchdog_expired = route_stage_watchdog_expired;
            pass_stage_report.remaining_tasks = unfinished_basic;
            route_stage_deadline_expired = false;
            start_moving_trunks_after_pass = true;
            PNR_LOG1("ROUT",
                     "routeDesign Basic routing {} with {} trunks; "
                     "parked {} suffixes until Moving Trunks reaches zero",
                     basic_timeout_handoff
                         ? "budget exhausted"
                         : (task_failed_this_pass
                                ? "connection failed; immediate routing"
                            : route_stage_watchdog_expired
                                ? "progress watchdog expired"
                            : basic_net_progress_handoff ? "no net progress"
                            : basic_congestion_handoff
                                ? "congestion growth detected"
                                : "blocked"),
                     unfinished_basic, fanout_route_todo.size());
        }

        else if (fanout_budget_handoff)
        {
            const size_t deferred_fanout_tasks = pnr::deferFanoutTimeoutTasks(
                fanout_route_todo, moving_destination_todo,
                [](std::vector<RouteTask> &tasks, const RouteTask &task)
                { appendUniqueRouteTask(tasks, task); });
            start_moving_after_pass = true;
            pass_stage_report.timed_out = fanout_timeout_handoff;
            pass_stage_report.watchdog_expired = route_stage_watchdog_expired;
            pass_stage_report.remaining_tasks = route_todo.size();
            route_stage_deadline_expired = false;
            PNR_LOG1(
                "ROUT",
                "routeDesign Fanouts routing {} with {} active "
                "and {} deferred tasks; handing all work to Moving "
                "destinations",
                task_failed_this_pass ? "connection failed; immediate routing"
                : route_stage_watchdog_expired ? "progress watchdog expired"
                                               : "budget exhausted",
                route_todo.size(), deferred_fanout_tasks);
        }

        else if (pnr::routeStageTimeoutRequiresFailure(
                     stage_timeout_reached,
                     basic_stage_handoff || fanout_timeout_handoff))
        {
            fail_stage_timeout(pass_stage_index);
        }

        if (start_moving_trunks_after_pass)
        {
            PNR_ASSERT(!moving_trunks_completed,
                       "Moving Trunks restarted after reaching zero trunks");
            const size_t failed_basic_trunks = moving_deferred_todo.size();
            if (failed_basic_trunks != 0)
            {
                moving_deferred_todo.insert(moving_deferred_todo.end(),
                    std::make_move_iterator(route_todo.begin()),
                    std::make_move_iterator(route_todo.end()));
                route_todo.swap(moving_deferred_todo);
                moving_deferred_todo.clear();
            }
            pnr::prepareMovingSourceTasks(route_todo);
            deduplicateRouteTasks(route_todo);
            deduplicateRouteTasks(fanout_route_todo);
            start_fanout_after_pass = false;
            moving_trunks_stage = true;
            moving_stage = true;
            fanout_stage = false;
            fanout_preemption_enabled = true;
            moving.source_retry_todo.clear();
            moving.source_prefix_releases_since_generic = 0;
            moving.source_moves_since_generic = 0;
            moving.source_changed_routes_since_generic = 0;
            moving.source_generic_routing_pending = false;
            // Source routing starts with destination-to-source route probing. A
            // generic retry is useful only after a relocation frees new
            // capacity.
            moving.relocate_next =
                pnr::movingStageStartsWithRelocation(true, !route_todo.empty());
            low_progress_passes = 0;
            moving.no_completion_passes = 0;
            stage_pass = 0;
            RouteStageReport &source_report =
                stage_reports[MOVING_TRUNKS_STAGE_INDEX];
            if (!source_report.started)
            {
                source_report.started = true;
                source_report.start_tasks = route_todo.size();
            }

            PNR_LOG1("ROUT",
                     "routeDesign stage: Moving Trunks, trunks={}, "
                     "deferred_from_basic={}, parked_suffixes={}",
                     route_todo.size(), failed_basic_trunks, fanout_route_todo.size());
            if (route_todo.empty())
            {
                source_report.remaining_tasks = 0;
                moving_trunks_completed = true;
                moving_trunks_stage = false;
                moving_stage = false;
                start_fanout_after_pass = !fanout_route_todo.empty();
                start_moving_after_pass = fanout_route_todo.empty() &&
                                          !moving_destination_todo.empty();
                PNR_LOG1(
                    "ROUT",
                    "routeDesign Moving Trunks completed with zero trunks; "
                    "releasing {} suffixes to Fanouts",
                    fanout_route_todo.size());
            }

        }

        if (start_fanout_after_pass)
        {
            std::vector<RouteTask> ready_fanouts;
            std::vector<RouteTask> missing_seed_fanouts;
            const auto deferred_seed_sources =
                collectMovingSeedSources(moving_deferred_todo, moving_trunks_completed);
            std::unordered_set<std::string> promoted_sources;
            size_t promoted_missing_seeds = 0;
            std::vector<RouteTask> deferred_fanouts =
                std::move(fanout_route_todo);
            fanout_route_todo.clear();
            for (RouteTask &task : deferred_fanouts)
            {
                canonicalizeRouteTaskSource(task);
                bool has_seed = task.from && sourceTreeHasCompleteExit(
                                                 *task.from, task.from_port);
                const std::vector<Wire> *queued_route =
                    findBoundRoute(task.net, task.from, task.to, task.from_port,
                                   task.to_port, task.net_name);
                bool queued_route_complete =
                    queued_route && routeIsComplete(*queued_route);
                if ((queued_route && fpga::hasRouteGaps(*queued_route)) ||
                    !pnr::fanoutWaitsForGenericSeed(
                        true, task.fanout, queued_route_complete, has_seed))
                {
                    ready_fanouts.push_back(std::move(task));
                    continue;
                }

                // Exhausted Repair can release the seed during Fanouts and
                // queue its replacement for Moving. Park only its dependent
                // suffixes so other sources can continue through Fanouts.
                if (movingSourceSeedPending(deferred_seed_sources, task))
                {
                    logRouteTaskDecision("stage.fanout.defer_to_moving_seed", task,
                                         "replacement trunk is queued for Moving");
                    moving_destination_todo.push_back(std::move(task));
                    continue;
                }

                missing_seed_fanouts.push_back(std::move(task));
            }

            if (!missing_seed_fanouts.empty())
            {
                // A completed trunk may have been preempted during Basic. Its
                // retained gap repair is queued as Fanout work, alongside
                // untouched siblings. Repair that route before testing the
                // siblings' complete-trunk barrier: Moving Trunks reaching
                // zero does not repair deferred gaps.
                std::unordered_set<std::string> missing_sources;
                for (const RouteTask &task : missing_seed_fanouts)
                {
                    missing_sources.insert(
                        sourceRouteKey(task.from, task.from_port));
                }

                // Build every missing physical source trunk before consuming
                // any Fanout work; otherwise completed branches congest later
                // trunks.
                for (RouteTask &task : ready_fanouts)
                {
                    std::string key = sourceRouteKey(task.from, task.from_port);
                    if (missing_sources.contains(key) &&
                        !promoted_sources.contains(key))
                    {
                        const std::vector<Wire> *route = findBoundRoute(
                            task.net, task.from, task.to, task.from_port,
                            task.to_port, task.net_name);
                        if (route && fpga::hasRouteGaps(*route))
                        {
                            task.fanout = false;
                            task.attempt = 0;
                            appendUniqueRouteTask(route_todo, task);
                            promoted_sources.insert(key);
                            ++promoted_missing_seeds;
                            logRouteTaskDecision(
                                "stage.promote_retained_seed_repair", task,
                                "repair preempted trunk before releasing "
                                "waiting siblings");
                            continue;
                        }

                    }

                    appendUniqueRouteTask(fanout_route_todo, task);
                }

                for (RouteTask &task : missing_seed_fanouts)
                {
                    std::string key = sourceRouteKey(task.from, task.from_port);
                    if (promoted_sources.contains(key))
                    {
                        appendUniqueRouteTask(fanout_route_todo, task);
                        continue;
                    }

                    if (moving_trunks_completed)
                    {
                        const auto retained_seed = findUnqueuedRetainedSeed(*this, task, key);
                        if (!retained_seed)
                        {
                            failRouting(&task, "Fanout missing Generic trunk");
                            continue;
                        }

                        rtl::Net &net = *retained_seed->net;
                        const auto &binding = net.routes[retained_seed->binding_index];
                        RouteTask seed{.from = binding.from,
                                       .to = binding.to,
                                       .net = &net,
                                       .from_port = binding.from_port,
                                       .to_port = binding.to_port,
                                       .net_name = binding.route_name,
                                       .endpoints_prepared = true};
                        logRouteTaskDecision("stage.recover_unqueued_seed", seed,
                                             "repair the retained binding before releasing Fanouts");
                        repairCutRoute(seed, retained_seed->binding_index, true);
                        appendUniqueRouteTask(fanout_route_todo, task);
                        promoted_sources.insert(key);
                        continue;
                    }

                    RouteTask seed_task = task;
                    seed_task.fanout = false;
                    seed_task.attempt = 0;
                    promoted_sources.insert(key);
                    appendUniqueRouteTask(route_todo, seed_task);
                    ++promoted_missing_seeds;
                    logRouteTaskDecision(
                        "stage.promote_missing_seed", seed_task,
                        "deferred Fanout source has no Generic trunk; "
                        "route one seed before Fanout stage");
                }

                fanout_stage = false;
                moving_trunks_stage = false;
                moving_stage = false;
                fanout_seed_repair_active = true;
                moving_focus_inst = nullptr;
                resetPassPreemptionState();
                low_progress_passes = 0;
                basic_no_net_progress_passes = 0;
                fanout_no_completion_passes = 0;
                moving.no_completion_passes = 0;
                stage_pass = 0;
                PNR_LOG1("ROUT",
                         "routeDesign Basic promoted deferred fanout seeds: "
                         "promoted={}, remaining_fanouts={}, basic_tasks={}",
                         promoted_missing_seeds, fanout_route_todo.size(),
                         route_todo.size());
            }

            else if (pnr::fanoutStageCanStart(ready_fanouts.size(),
                                              missing_seed_fanouts.size()))
            {
                route_todo.insert(
                    route_todo.end(),
                    std::make_move_iterator(ready_fanouts.begin()),
                    std::make_move_iterator(ready_fanouts.end()));
                fanout_stage = true;
                fanout_preemption_enabled = true;
                moving_trunks_stage = false;
                moving_stage = false;
                fanout_seed_repair_active = false;
                moving_focus_inst = nullptr;
                resetPassPreemptionState();
                low_progress_passes = 0;
                basic_no_net_progress_passes = 0;
                fanout_no_completion_passes = 0;
                moving.no_completion_passes = 0;
                stage_pass = 0;
                PNR_LOG1("ROUT",
                         "routeDesign stage: Fanouts routing, tasks={}, "
                         "deferred_missing_seed={}",
                         route_todo.size(), fanout_route_todo.size());
            }

            else if (route_todo.empty() && !moving_destination_todo.empty())
            {
                start_moving_after_pass = true;
            }
        }

        if (start_moving_after_pass && moving_trunks_stage)
        {
            moving.relocate_next = true;
            low_progress_passes = 0;
            moving.no_completion_passes = 0;
            stage_pass = 0;
            start_moving_after_pass = false;
        }

        if (start_moving_after_pass)
        {
            bool entering_moving_stage = !moving_stage || moving_trunks_stage;
            if (!moving_trunks_stage && !moving_destination_todo.empty())
            {
                route_todo.insert(route_todo.end(),
                    std::make_move_iterator(moving_destination_todo.begin()),
                    std::make_move_iterator(moving_destination_todo.end()));
                moving_destination_todo.clear();
                deduplicateRouteTasks(route_todo);
            }

            if (!moving_stage)
            {
                // Large designs can hand tens of thousands of tasks to Moving.
                // Keep stdout bounded while retaining a deterministic
                // diagnostic sample.
                dumpBasicUnfinishedDiagnosticsLog(
                    route_todo, stage_pass, "Fanout handoff to Moving", false);
                const char *probe_text =
                    std::getenv("SCALEPNR_DEBUG_DOCK_PROBE");
                int probe_x = -1;
                int probe_y = -1;
                int probe_pin = -1;
                if (probe_text && std::sscanf(probe_text, "%d,%d,%d", &probe_x,
                                              &probe_y, &probe_pin) == 3)
                {
                    for (const RouteTask &task : route_todo)
                    {
                        if (!routeTaskDebugMatches(task))
                        {
                            continue;
                        }

                        const std::vector<Wire> *route = findBoundRoute(
                            task.net, task.from, task.to, task.from_port,
                            task.to_port, task.net_name);
                        if (!route)
                        {
                            continue;
                        }

                        std::vector<Wire> retained_prefix;
                        for (const Wire &fragment : *route)
                        {
                            if (!fragment.shared)
                            {
                                break;
                            }

                            retained_prefix.push_back(fragment);
                        }

                        const std::vector<Wire> &probe_route =
                            retained_prefix.empty() ? *route : retained_prefix;
                        Tile *anchor = nullptr;
                        int anchor_dst = -1;
                        std::string anchor_wire;
                        Tile *target =
                            fpga::Device::current().getTile(probe_x, probe_y);
                        if (!target ||
                            !partialRouteEndpoint(probe_route, anchor,
                                                  anchor_dst, anchor_wire) ||
                            !anchor || probe_pin < 0 ||
                            probe_pin >= CB_MAX_NODES)
                        {
                            continue;
                        }

                        DockingResult probe =
                            dockGrounding(*anchor, anchor_dst, anchor_wire,
                                          *target, NodeMask{0, 1} << probe_pin,
                                          -1, fpga::FULL_SEARCH_RADIUS, true);
                        PNR_LOG1(
                            "ROUT",
                            "routeDesign focused docking probe: net='{}', "
                            "retained={}, "
                            "anchor=({},{})/{} '{}', target=({},{})/local={}, "
                            "success={}, "
                            "seeds={}, entries={}, busy={}, fpush={}, bpush={}",
                            task.net_name, probe_route.size(), anchor->coord.x,
                            anchor->coord.y, anchor_dst, anchor_wire,
                            target->coord.x, target->coord.y, probe_pin,
                            probe.success, probe.target_seed_count,
                            probe.target_entry_count, probe.target_busy_count,
                            probe.forward_push_count,
                            probe.backward_push_count);
                        logDockingAttemptPaths(task.net_name, *target, probe,
                                               "focused docking probe");
                        break;
                    }

                }

                // Earlier-stage preemption leaves stale completed and duplicate
                // work in both handoff queues. Compact it once before focused
                // relocation.
                for (RouteTask &task : route_todo)
                {
                    canonicalizeRouteTaskSource(task);
                }

                for (RouteTask &task : moving_deferred_todo)
                {
                    canonicalizeRouteTaskSource(task);
                }

                // Process replacement trunks before the suffixes that
                // depend on them, including the first relocation attempt.
                route_todo.swap(moving_deferred_todo);
                pnr::MovingStageQueueCompaction compacted =
                    pnr::compactMovingStageQueues(
                        route_todo, moving_deferred_todo,
                        [&](const RouteTask &task)
                        { return routeTaskIsComplete(task); },
                        [](const RouteTask &task)
                        { return routeTaskHash(task); },
                        [](const RouteTask &left, const RouteTask &right)
                        { return sameRouteTask(left, right); },
                        [](RouteTask &existing, const RouteTask &duplicate)
                        { mergeRouteTaskState(existing, duplicate); });
                PNR_LOG1("ROUT",
                         "routeDesign Moving handoff compacted completed={}, "
                         "duplicates={}, remaining={}",
                         compacted.completed, compacted.duplicates,
                         route_todo.size());
            }

            moving_trunks_stage = false;
            moving_stage = true;
            fanout_stage = false;
            fanout_preemption_enabled = true;
            moving.relocate_next = true;
            low_progress_passes = 0;
            fanout_no_completion_passes = 0;
            moving.no_completion_passes = 0;
            stage_pass = 0;
            if (entering_moving_stage)
            {
                PNR_LOG1("ROUT",
                         "routeDesign stage: Moving destinations, tasks={}, "
                         "incomplete_bindings={}",
                         route_todo.size(),
                         tech ? countIncompleteRouteBindings(tech->design) : 0);
            }

            else
            {
                PNR_LOG3("ROUT",
                         "routeDesign moving relocation cycle: tasks={}",
                         route_todo.size());
            }

        }

        if (route_todo.empty() && tech)
            checkSharedRoutePrefixOwners(tech->design);

        bool all_route_queues_empty =
            route_todo.empty() && pending_route_todo.empty() &&
            constant_repair_todo.empty() &&
            fanout_route_todo.empty() && moving_destination_todo.empty() &&
            moving_deferred_todo.empty() && moving.source_retry_todo.empty() &&
            moving_focus_inst == nullptr;
        if (all_route_queues_empty && tech)
        {
            size_t audited =
                collectIncompleteRouteTasks(tech->design, route_todo);
            if (audited != 0)
            {
                moving_trunks_stage = false;
                moving_stage = true;
                fanout_stage = false;
                fanout_preemption_enabled = true;
                moving.relocate_next = false;
                low_progress_passes = 0;
                moving.no_completion_passes = 0;
                stage_pass = 0;
                PNR_LOG1(
                    "ROUT",
                    "routeDesign final binding audit requeued {} incomplete "
                    "ordinary physical routes",
                    audited);
            }

        }

        bool scheduler_can_continue =
            route_todo.empty() || active_this_pass > 0 ||
            route_todo.size() < before || changed_this_pass > 0 ||
            (fanout_stage &&
             fanout_low_progress_attempts < route_todo.size() * 16) ||
            pnr::focusedMovingMayRetryInactivePass(
                moving_focus_inst != nullptr, focus_retry_window_exhausted) ||
            pnr::movingRelocationSatisfiesProgress(moving_stage,
                                                   moving.relocate_next) ||
            start_fanout_after_pass || start_moving_after_pass;
        if (!scheduler_can_continue)
        {
            failRouting(firstUnfinishedTask(moving), "scheduler made no progress");
        }

        PNR_ASSERT(scheduler_can_continue,
                   "routeDesign made no progress in pass {} with {} cells",
                   pass + 1, design_cells);
    }

    if (scheduler_has_work())
    {
        print_stage_report("pass limit");
        failRouting(firstUnfinishedTask(moving), "pass limit");
        PNR_ASSERT(
            false,
            "routeDesign did not finish after {} limited passes with {} "
            "active, {} deferred and {} source-retry unfinished route tasks",
            max_route_passes, route_todo.size(), moving_deferred_todo.size(),
            moving.source_retry_todo.size());
    }

    if (!pending_route_todo.empty() || !constant_repair_todo.empty() || !fanout_route_todo.empty() ||
        !moving_destination_todo.empty() || !moving_deferred_todo.empty() ||
        !moving.source_retry_todo.empty())
    {
        failRouting(firstUnfinishedTask(moving),
                    "scheduler exited with deferred routing work");
    }

    // A later relocation may change a protected clock endpoint. Its old tree
    // stayed leased, so replace that tree once without exposing clock work to
    // any ordinary routing queue.
    if (clock_routes_dirty && tech)
    {
        search_report.enter("Clock repair");
        PNR_LOG1(
            "ROUT",
            "routeDesign Clock routing repair: rebuilding moved endpoints");
        RouteClocks clock_repair(*tech, *fpga);
        const auto cleanup_start = std::chrono::steady_clock::now();
        clock_repair.releaseDirtyRoutes(preserve_routes);
        const auto repair_start = std::chrono::steady_clock::now();
        const double cleanup_seconds = elapsedSeconds(cleanup_start, repair_start);
        bool repaired = clock_repair.routeDesign(tech->clocks);
        double repair_seconds =
            elapsedSeconds(repair_start, std::chrono::steady_clock::now());
        const RouteClocks::Stats &repair_stats = clock_repair.stats();
        if (!repaired)
        {
            const RouteClocks::Failure &failure = clock_repair.failure();
            RouteTask failed;
            failed.net_name = failure.net_name;
            failed.failure_coord = {failure.x, failure.y};
            failRouting(&failed, "Clock routing repair",
                        static_cast<fpga::CBNodeNameType>(failure.node_type),
                        failure.node);
        }

        clock_report.attempted += repair_stats.sinks;
        clock_report.completed += repair_stats.routed;
        clock_report.searches += repair_stats.nets;
        clock_report.pops += repair_stats.graph_nodes;
        clock_report.seconds += cleanup_seconds + repair_seconds;
        clock_report.remaining_tasks = repair_stats.failed;
        PNR_LOG1(
            "ROUT",
            "routeDesign Clock routing repair complete: sinks={}, routed={}, "
            "time={:.3f}s, cleanup_s={:.3f}",
            repair_stats.sinks, repair_stats.routed, repair_seconds, cleanup_seconds);
        clock_routes_dirty = false;
    }

    // Clock and constant stages are barriers. Ordinary queues may observe their
    // leases but cannot own, reschedule, or leave either route class
    // incomplete.
    for (const RouteTask &task : distributed_route_tasks)
    {
        const std::vector<Wire> *route =
            findBoundRoute(task.net, task.from, task.to, task.from_port,
                           task.to_port, task.net_name);
        if (!route || !routeIsComplete(*route))
        {
            failRouting(&task, "Const route invalidated after its stage");
        }

        PNR_ASSERT(route && routeIsComplete(*route),
                   "constant route '{}' was invalidated after Const routing",
                   task.net_name);
    }

    search_report.finish();
    print_stage_report("complete");

    logMalformedRouteTrees(technology::Tech::current().design);

    travers_mark = rtl::Inst::genMark();
    image.init(mesh_width * aspect_x * image_zoom,
               mesh_height * aspect_y * image_zoom);
    image.clear();
    for (auto &bunch : bunch_list)
    {
        recurseDrawDesign(*bunch.reg, &bunch, false);
    }

    travers_mark = rtl::Inst::genMark();
    for (auto &bunch : bunch_list)
    {
        recurseDrawDesign(*bunch.reg, &bunch, true);
    }

    image.write(std::string("route_output.png"));
}
// Dispatch Clock, Const and ordinary routing and finish released loads in their engines.
// Called by Tech::routeDesign() and the routing scheduler regressions.

// Traverse the design to draw placed instances and routed connections.
// Called by RouteDesign::recurseDrawDesign() and RouteDesign::routeDesign().
void RouteDesign::recurseDrawDesign(rtl::Inst &inst, RegBunch *bunch,
                                    bool place, int depth)
{
    if (inst.mark == travers_mark /*&& bunch == nullptr*/)
    {
        return;
    }

    inst.mark = travers_mark;

    if (place)
    {
        if (inst.cell_ref->type.find("BUF") != std::string::npos)
        {
            image.set_pixel(inst.outline.x * aspect_x * image_zoom,
                            inst.outline.y * aspect_y * image_zoom, 0, 255, 255,
                            255);
        }

        else if (inst.cell_ref->type.find("LUT") != std::string::npos)
        {
            image.set_pixel(inst.outline.x * aspect_x * image_zoom,
                            inst.outline.y * aspect_y * image_zoom, 0, 255, 0,
                            255);
        }

        else
        {
            image.set_pixel(inst.outline.x * aspect_x * image_zoom,
                            inst.outline.y * aspect_y * image_zoom, 0, 0, 255,
                            255);
        }

    }

    else
    {
        for (auto &wireing : inst.wires)
        {
            for (auto &wire : wireing)
            {
                //    std::print("\naaaaaaaaaaaaaaaa");
                int r = wire.to.x > wire.from.x ? wire.to.x - wire.from.x
                                                : wire.from.x - wire.to.x;
                int g = wire.to.y > wire.from.y ? wire.to.y - wire.from.y
                                                : wire.from.y - wire.to.y;
                image.draw_line(
                    wire.from.x * image_zoom + r, wire.from.y * image_zoom + g,
                    wire.to.x * image_zoom + r, wire.from.y * image_zoom + g,
                    r * 100, g * 100, 0, 255);
                image.draw_line(
                    wire.to.x * image_zoom + r, wire.from.y * image_zoom + g,
                    wire.to.x * image_zoom + r, wire.to.y * image_zoom + g,
                    r * 100, g * 100, 0, 255);
            }

        }

    }

    for (auto &conn : std::ranges::views::reverse(inst.conns))
    {
        rtl::Conn *curr = &conn;
        if (curr->port_ref->type == rtl::Port::PORT_IN)
        {
            if (tech->check_clocked(curr->inst_ref->cell_ref->type,
                                    curr->port_ref->name))
            { // excluding clock ports
                continue;
            }

            curr = curr->follow();
            if (!curr || !curr->inst_ref->cell_ref->module_ref->is_blackbox ||
                curr->port_ref->is_global)
            { // after BUFs (can be something?)
                continue;
            }

            rtl::Inst *peer = curr->inst_ref.peer;

            /*            if (peer->coord.fixed || curr->inst_ref->coord.fixed)
            { image.draw_line(inst.coord.x*aspect_x*image_zoom,
            inst.coord.y*aspect_y*image_zoom, peer->coord.x*aspect_x*image_zoom,
            peer->coord.y*aspect_y*image_zoom, 200, 200, 200, 100);
                        }

                        else
                        if (peer->bunch_ref.peer != inst.bunch_ref.peer) {
            if (mode == 1) {
                            image.draw_line(inst.coord.x*aspect_x*image_zoom,
            inst.coord.y*aspect_y*image_zoom, peer->coord.x*aspect_x*image_zoom,
            peer->coord.y*aspect_y*image_zoom, 255, 0, 0, 100);
            }

                        }

                        else {
            if (mode == 1) {
                            image.draw_line(inst.coord.x*aspect_x*image_zoom,
            inst.coord.y*aspect_y*image_zoom, peer->coord.x*aspect_x*image_zoom,
            peer->coord.y*aspect_y*image_zoom, 0, 200, 200, 100);
            }

                        }

            */
            if (peer->mark != travers_mark)
            {
                //                peer->mark = travers_mark;
                recurseDrawDesign(*peer, nullptr, place, depth + 1);
            }

        }

    }

    if (bunch)
    {
        for (auto &subbunch : bunch->sub_bunches)
        {
            recurseDrawDesign(*subbunch.reg, &subbunch, place, depth + 1);
        }

    }

}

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
std::string pnr::sourceRouteKey(const rtl::Inst *inst, const std::string &port)
{
    if (!inst || port.empty())
    {
        return {};
    }

    auto [physical_inst, physical_port] = routeSourceEndpoint(inst, port);
    return std::format("{}:{}", reinterpret_cast<uintptr_t>(physical_inst),
                       physical_port);
}

// Merge an existing task's state or append the new task to the queue.
// Called by RouteDesign::collectMovingSourceTasks(), RouteDesign::sinkMoving(),
// RouteDesign::moveUnfinishedTrunk(), RouteDesign::driverMoving(), RouteDesign::movingInputTasks(),
// RouteDesign::normalizeMovingQueue(), RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(),
// RouteDesign::scheduleOneSeedPerSource(), RouteDesign::unrouteSourceTree(),
// collectIncompleteIncidentRouteTasks() and collectIncompleteRouteTasks().
// Task identity and retry state must be compared against individual queue entries.
bool pnr::appendUniqueRouteTask(std::vector<RouteDesign::RouteTask> &queue,
                           const RouteDesign::RouteTask &task)
{
    for (RouteDesign::RouteTask &old : queue)
    {
        if (!sameRouteTask(old, task))
        {
            continue;
        }

        mergeRouteTaskState(old, task);
        return false;
    }

    queue.push_back(task);
    return true;
}
