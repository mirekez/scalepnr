#pragma once

#include "Crossbar.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <initializer_list>
#include <iosfwd>
#include <string>
#include <vector>

namespace fpga
{
struct Device;
struct Tile;
struct Wire;
}

namespace rtl
{
struct Inst;
struct Net;
struct NetRouteBinding;
}

namespace fpga
{

// Write the current bindings, fragments, and their live leases.
// Called by RouteHistoryScope::RouteHistoryScope(), RouteHistoryScope::~RouteHistoryScope(),
// RouteRepair::repairFromSource() and auditRouteCompletion(), with calls in destination_output_island.cpp,
// destination_prefix_output.cpp, fanout_complete_input.cpp, fanout_gap_replay.cpp,
// fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp, fixed_endpoint_preemption.cpp, routing_test.cpp,
// source_candidate_inputs.cpp and source_exhausted_retry.cpp.
void dumpNetRouteHistory(rtl::Net &net, std::ostream &out);

} // namespace fpga

namespace pnr
{

struct BackwardResolveIndex;



struct FailurePlacementCandidate
{
    fpga::Tile *tile;
    std::vector<int> packing_positions;
    std::vector<int> live_positions;
};

// Report the live grid and the focus cell's packing options after failure.
// Called by RouteDesign::failRouting(), with calls in failure_placement_map.cpp.
// The dump associates each occupied site with its Tile and placed instance.
void dumpFailureTileContents(fpga::Device &device, std::ostream &out);
// Packing is necessary, not sufficient: live positions include route-capacity and mandatory-joint checks, but neither column proves all inputs can route.
// Called by RouteDesign::failRouting(), with calls in failure_placement_map.cpp.
// Candidate positions and placed elements must be mapped to their individual Tiles.
std::vector<FailurePlacementCandidate> dumpFailurePlacementMap(
    fpga::Device &device, rtl::Inst &focus,
    const std::vector<std::vector<rtl::Inst *>> &orders, std::ostream &out);

// Report resolved incoming edges, including those outside the window.
// Called by RouteDesign::failRouting() and auditMovingInputFailure(), with calls in docking_test.cpp.
void dumpBackwardTerminalReport(fpga::Tile &target, NodeMask pins,
                                BackwardResolveIndex &index, int docking_radius,
                                const std::vector<rtl::Net *> &design_nets,
                                std::ostream &out,
                                NodeMask reserved_terminal_joints = {});

// Failure identity comes from live queues, never a retained failed-search snapshot: that search may have succeeded on a later attempt.
// Used in routing_test.cpp.
// Queue order and the task's current completion state determine which entry is returned.
template <typename Task, typename CompleteFn>
const Task *firstUnfinishedRouteTask(
    std::initializer_list<const std::vector<Task> *> queues,
    CompleteFn &&complete)
{
    for (const auto *queue : queues)
    {
        for (const Task &task : *queue)
        {
            if (!task.remove_after_pass && !complete(task))
            {
                return &task;
            }

        }

    }

    return nullptr;
}

// Diagnose the newest failed attempt that still belongs to live unfinished work.
// Called by RouteDesign::firstUnfinishedTask(), with calls in routing_test.cpp.
// The latest unfinished entry must be selected across the separately ordered queues.
//
// Old completed failures must not replace the current net identity.
template <typename Task, typename CompleteFn>
const Task *latestUnfinishedRouteTask(
    std::initializer_list<const std::vector<Task> *> queues,
    CompleteFn &&complete)
{
    const Task *latest = nullptr;
    for (const auto *queue : queues)
    {
        for (const Task &task : *queue)
        {
            if (!task.remove_after_pass && !complete(task) &&
                (!latest || task.failure_sequence > latest->failure_sequence))
            {
                latest = &task;
            }

        }

    }

    return latest;
}

// Suppress all large routing-state files when either the legacy timeout-only switch or the general diagnostics switch requests stdout-only operation.
// Called by routeHandoffStateDumpEnabled(), with calls in routing_test.cpp.
inline bool routeStateDumpEnabled(bool skip_timeout_dump, bool skip_state_dump)
{
    return !skip_timeout_dump && !skip_state_dump;
}

// Decide whether a routing handoff should write a requested state dump.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
//
// A normal handoff is not a failure. Serializing the full fabric here can cost more than the small run itself;
// retain compact task diagnostics and make the full snapshot explicit. Failure/timeout policy remains
// unchanged.
inline bool routeHandoffStateDumpEnabled(bool requested, bool skip_timeout_dump,
                                         bool skip_state_dump)
{
    return requested &&
           routeStateDumpEnabled(skip_timeout_dump, skip_state_dump);
}

} // namespace pnr

namespace pnr::route_detail
{

// Keep failure artifacts together and overwrite the previous failed run.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(), auditMovingInputFailure() and clearFailureArtifacts().
std::filesystem::path failureArtifactDirectory();
// Return the diagnostic label for a route fragment.
// Called by RouteDesign::sinkMoving(), dumpFullRoutingState() and dumpRouteFragmentDiagnostics().
std::string wireTypeForDump(const fpga::Wire &wire);
// Return the full name of a typed instance.
// Called by RouteDesign::failRouting(), RouteDesign::moveInputSources(), RouteDesign::sinkMoving(),
// RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(), TaskCongestionDiagnostic::definition(),
// TaskCongestionDiagnostic::reportActiveTasks(), dumpFullRoutingState(), dumpRouteTask(),
// dumpTaskLastHopOptions(), movingInputEndpointFailure() and netRouteBindingSummary().
std::string instNameForDump(const rtl::Inst *inst);
// Return the cell type used in route reports.
// Called by TaskCongestionDiagnostic::definition(), dumpFullRoutingState(), dumpRouteTask() and dumpTaskLastHopOptions().
std::string instTypeForDump(const rtl::Inst *inst);
// Collect hierarchical instances for the state report.
// Called by TaskCongestionDiagnostic::refresh(), collectInstsForDump() and dumpFullRoutingState().
// The instance hierarchy must be followed through each child.
void collectInstsForDump(rtl::Inst &inst, std::vector<rtl::Inst *> &insts);
// Show endpoint route-tile candidates so blocked tasks can be checked against placement-derived access points.
// Called by TaskCongestionDiagnostic::definition(), auditMovingInputFailure(), dumpBasicUnfinishedDiagnosticsLog() and dumpTaskLastHopOptions().
// Each candidate has a distinct Tile and position in the diagnostic list.
void dumpRouteTileCandidates(std::ostream &out, rtl::Inst *inst,
                             const std::string &port, bool output);
// Return the Tile label used in routing reports.
// Called by dumpContinuationOptionsLog(), dumpFullRoutingState(), dumpRouteFragmentDiagnostics(),
// dumpRouteTileCandidates(), dumpRouteTileStateLog(), dumpTargetCandidateSummaryLog(),
// dumpTaskLastHopOptions(), logBackwardJoinState(), logTargetTileEntryTable() and routeTileCandidates().
std::string tileNameForDump(const fpga::Tile *tile);
// Format one Tile coordinate.
// Called by RouteDesign::sinkMoving(), TaskCongestionDiagnostic::definition(),
// TaskCongestionDiagnostic::reportActiveTasks(), dumpFullRoutingState(), dumpRouteTileCandidates() and
// dumpTaskLastHopOptions().
std::string coordForDump(const fpga::Coord &coord);
// List set bits in a bounded diagnostic string.
// Called by RouteDesign::failRouting(), dumpContinuationOptionsLog(), dumpRouteTileStateLog(), dumpTargetCandidateSummaryLog() and logBackwardJoinState().
std::string maskBitsForDump(NodeMask value, size_t limit = 64);
// Look up a live node owner for a report.
// Called by dumpContinuationOptionsLog(), dumpRouteFragmentDiagnostics(), dumpTargetCandidateSummaryLog(),
// logBackwardJoinState(), logMovedSuffixLeaseAudit() and srcCandidateOwnersForDump().
std::string nodeOwnerForDump(fpga::Tile *tile, fpga::CBNodeNameType type,
                             int node, bool transit_only);
// Report which routes own a set of candidate SRCs.
// No in-tree callers.
// Iterate the supplied order because the mask cannot provide ownership or names.
std::string srcCandidateOwnersForDump(fpga::Tile *tile,
                                      const std::vector<uint16_t> *src_nodes,
                                      NodeMask raw_src_mask);

} // namespace pnr::route_detail

namespace fpga
{
bool auditNetRouteReachability(rtl::Net &net, size_t binding_index, std::ostream &out,
                               bool preserve_inputs = true, size_t max_states = 1000000);
bool auditUnroutedReachability(rtl::Net &net, const rtl::NetRouteBinding &endpoints,
                               const Wire &source, const Wire &sink, std::ostream &out,
                               size_t max_states = 1000000);
}
namespace pnr
{
std::vector<std::string> routeTreeNodes(const std::vector<fpga::Wire> &route);
}
