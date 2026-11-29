#pragma once

#include "Crossbar.h"
#include <absl/functional/function_ref.h>
#include <functional>
#include <span>

namespace fpga
{
struct Tile;
}

namespace pnr
{

constexpr uint8_t COMBINATORIAL_TILE_VISIT_LIMIT = 2;

struct BackwardResolveSource
{
    fpga::Tile *tile = nullptr;
    int src = -1;
    int route_jump = -1;
};

// Immutable numeric direction groups built with Docking's reverse index.
// A recursive hop borrows this storage and keeps only scalar cursors.
struct BackwardHopChoices
{
    struct Range
    {
        uint32_t begin = 0;
        uint32_t end = 0;
    };

    std::array<uint16_t, 16> directions{};
    std::array<uint32_t, 16> page_offsets{};
    std::vector<Range> ranges;
    std::vector<uint32_t> source_indices;
    std::span<const BackwardResolveSource> sources;

    // Sparse rank lookup keeps direction groups compact and access constant-time.
    // Called by fastSearch().
    const Range *range(uint16_t direction) const;
};

// Direct inverse masks for one immutable CB type, built outside tracing.
struct BackwardCrossbarMasks
{
    fpga::CBType::StateTable<fpga::CBJumpState> source_dsts;
    fpga::CBType::StateTable<fpga::CBLocalState> source_locals;
    fpga::CBType::StateTable<fpga::CBJointState> source_joints;
    fpga::CBType::StateTable<fpga::CBJumpState> local_dsts;
    fpga::CBType::StateTable<fpga::CBJumpState> joint_dsts;
};

// Vector enumeration belongs to bounded full search used by Docking and repair.
// Crossbar loading retains ownership of the immutable connectivity tables.
struct FullSearch
{
    // Visit physical typed arcs for source repair and retained-path checks.
    // Called by DriverDockingSearch::next() and RouteRepair::RepairSuccessorSearch::visitSuccessors().
    static bool visitSuccessors(
        const fpga::CBType &type, fpga::CBNodeNameType from_type, int from_node,
        absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit);
    // Visit typed predecessors inside one CB, stopping on the first acceptance.
    // Called by Docking::TerminalSearch::trace() and visitTypedGroundingEntries().
    // Each sparse row owns a distinct predecessor number to emit.
    static bool predecessors(
        const fpga::CBType &type, fpga::CBNodeNameType to_type, int to_node,
        const std::function<bool(fpga::CBNodeNameType, int)> &visit);
    // Return the first alias for Docking's route fragments and route tests; delegates the lookup to FullSearch::connNames.
    // Called by Docking::connName().
    static const fpga::CBConnName *
    connName(const fpga::CBType &type, fpga::CBNodeNameType from_type,
             int from_value, fpga::CBNodeNameType to_type, int to_value);
    // Return aliases to Tech's selectConcreteConn, RouteDesign's route validation, and FullSearch::connName.
    // Called by Docking::connNames() and FullSearch::connName().
    static const std::vector<fpga::CBConnName> *
    connNames(const fpga::CBType &type, fpga::CBNodeNameType from_type,
              int from_value, fpga::CBNodeNameType to_type, int to_value);
    // Read the loaded SRC candidates reachable from a typed Crossbar node.
    // Called by Docking::srcNodes(), FullSearch::orderedSrcNodes(), RouteRepair::next() and RouteRepair::run(), with calls in fanout_gap_replay.cpp.
    static const std::vector<uint16_t> *srcNodes(const fpga::CBType &type,
                                                 fpga::CBNodeNameType from_type,
                                                 int from_value);
    // Enumerate the mask selector's complete order for bounded Docking callers.
    // Called by Docking::orderedSrcNodes() and FullSearch::orderedSrcNodes().
    // Sparse SRC and jump records contribute distinct offsets to the angle ordering.
    static const std::vector<uint16_t> &orderedSrcNodes(fpga::CBType &type,
                                                        fpga::Coord angle);
    // Filter the complete numeric order for Docking's typed-node enumeration.
    // Called by Docking::orderedSrcNodes().
    // Reachability must be combined with the order of the angle-ranked SRC list.
    static const std::vector<uint16_t> &
    orderedSrcNodes(fpga::CBType &type, fpga::CBNodeNameType from_type,
                    int from_value, fpga::Coord angle);
    // Build immutable physical-hop groups once, outside recursive trace calls.
    // Called by Docking::prepareBackwardTrace().
    // The sorted source records must be grouped into contiguous runs of equal rank.
    static BackwardHopChoices
    backwardHopChoices(std::span<const BackwardResolveSource> sources,
                       fpga::Coord target);
    // Invert only direct numeric arcs; backward hops do not enumerate CB paths.
    // Called by Docking::prepareBackwardTrace().
    // Each typed adjacency row contributes different reverse links to the destination masks.
    static BackwardCrossbarMasks backwardMasks(const fpga::CBType &type);
};

// Enumerate each choice in numeric order until a visitor succeeds.
// Called by Docking::TerminalSearch::trace(), Docking::TerminalSearch::tried_compact_path(),
// DriverDockingSearch::blockedStart(), RouteRepair::next(), dockGroundingFromSink(), fullSearch(),
// routeBackwardToTakeoff() and visitBackwardPhysicalSources().
// Each visitor result determines whether the remaining numeric interval must be searched.
bool fullSearch(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit);
// Visit set nodes in the requested index range until the visitor accepts one.
// Called by Docking::visitBackwardTerminals(), dockGroundingFromSink(), dockPrivateInputInTile(),
// dockTakeoffFromDriver(), fullSearch(), routeBackwardToTakeoff() and searchDockingLocalPath().
// Set bits identify candidates, but success depends on visiting them in order and testing the callback.
bool fullSearch(const NodeMask &mask, int begin, int end,
                absl::FunctionRef<bool(int)> visit);
// Check whether both coordinate offsets fit the square search radius.
// Called by DriverDockingSearch::land(), DriverDockingSearch::visitBlockedJumps(),
// TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryFixedDriverDocking(),
// buildBackwardResolveIndex(), dockGroundingFromSink(), dockTakeoffFromDriver(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), routeBackwardToTakeoff(), traceFixedConnection() and withinRepairFullSearch().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius);

} // namespace pnr
