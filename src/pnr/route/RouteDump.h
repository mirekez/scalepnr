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
}

namespace fpga
{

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
void dumpFailureTileContents(fpga::Device &device, std::ostream &out);
std::vector<FailurePlacementCandidate> dumpFailurePlacementMap(
    fpga::Device &device, rtl::Inst &focus,
    const std::vector<std::vector<rtl::Inst *>> &orders, std::ostream &out);

// Report resolved incoming edges, including those outside the window.
void dumpBackwardTerminalReport(fpga::Tile &target, NodeMask pins,
                                BackwardResolveIndex &index, int docking_radius,
                                const std::vector<rtl::Net *> &design_nets,
                                std::ostream &out,
                                NodeMask reserved_terminal_joints = {});

// Failure identity comes from live queues, never a retained failed-search
// snapshot: that search may have succeeded on a later attempt.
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

// Diagnose the newest failed attempt that still belongs to live unfinished
// work. Old completed failures must not replace the current net identity.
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

// Suppress all large routing-state files when either the legacy timeout-only
// switch or the general diagnostics switch requests stdout-only operation.
// Used by routing_test.cpp.
inline bool routeStateDumpEnabled(bool skip_timeout_dump, bool skip_state_dump)
{
    return !skip_timeout_dump && !skip_state_dump;
}

// A normal handoff is not a failure. Serializing the full fabric here can
// cost more than the small run itself; retain compact task diagnostics and
// make the full snapshot explicit. Failure/timeout policy remains unchanged.
// Used by routing_test.cpp, RouteDesign.cpp.
inline bool routeHandoffStateDumpEnabled(bool requested, bool skip_timeout_dump,
                                         bool skip_state_dump)
{
    return requested &&
           routeStateDumpEnabled(skip_timeout_dump, skip_state_dump);
}

} // namespace pnr

namespace pnr::route_detail
{

std::filesystem::path failureArtifactDirectory();
std::string wireTypeForDump(const fpga::Wire &wire);
std::string instNameForDump(const rtl::Inst *inst);
std::string instTypeForDump(const rtl::Inst *inst);
void collectInstsForDump(rtl::Inst &inst, std::vector<rtl::Inst *> &insts);
void dumpRouteTileCandidates(std::ostream &out, rtl::Inst *inst,
                             const std::string &port, bool output);
std::string tileNameForDump(const fpga::Tile *tile);
std::string coordForDump(const fpga::Coord &coord);
std::string maskBitsForDump(NodeMask value, size_t limit = 64);
std::string nodeOwnerForDump(fpga::Tile *tile, fpga::CBNodeNameType type,
                             int node, bool transit_only);
std::string srcCandidateOwnersForDump(fpga::Tile *tile,
                                      const std::vector<uint16_t> *src_nodes,
                                      NodeMask raw_src_mask);

} // namespace pnr::route_detail
