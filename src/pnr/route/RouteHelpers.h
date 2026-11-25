#pragma once

#include "Wire.h"
#include "TileType.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <limits>
#include <cstdint>
#include <map>
#include <span>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fpga
{
struct Device;

NodeMask congestionNodeMask(const fpga::CBState &state, fpga::CBNodeNameType type);

} // namespace fpga

namespace rtl
{
struct Design;
}

namespace pnr
{

struct TerminalEntryCandidate;

// Visit route or binding indices in order with logarithmic stack depth.
template <class Match>
size_t firstRouteMatch(size_t first, size_t end, const Match &match)
{
    if (first == end)
        return end;
    if (end - first == 1)
        return match(first) ? first : end;
    const size_t middle = first + (end - first) / 2;
    const size_t left = firstRouteMatch(first, middle, match);
    return left != middle ? left : firstRouteMatch(middle, end, match);
}

// Net, binding and instance lookups.
rtl::Module *parentModule(rtl::Inst &inst);
rtl::Module *topModule(const rtl::Inst &top);
Referable<rtl::Port> *findInstPort(rtl::Inst *inst,
                                   const std::string &port_name);
rtl::Net *findNetByDesignator(rtl::Inst &inst, int designator);
rtl::Net *findNetByDesignatorLinear(rtl::Inst &inst, int designator);
void resetModuleNetDesignatorIndex();
rtl::Net *findIndexedDistributedConstantNet(rtl::Module &module, bool one);
rtl::Net *findModuleNetByName(rtl::Module &module, const std::string &name);
rtl::Inst *findConstantSource(rtl::Inst &root, bool one);
int nextGeneratedDesignator(const rtl::Module &module);
bool hasDistributedSources(const fpga::Device &device, bool one);
rtl::NetRouteBinding *findNetRouteBinding(rtl::Net &net, const rtl::Inst &from,
                                          const rtl::Inst &to,
                                          const std::string &from_port,
                                          const std::string &to_port,
                                          const std::string &route_name);
size_t findNetRouteBindingIndex(const rtl::Net &net, const rtl::Inst &owner,
                                size_t owner_route_index);
std::vector<fpga::Wire> *findBoundRoute(rtl::Net *net, rtl::Inst *from, rtl::Inst *to,
                                  const std::string &from_port,
                                  const std::string &to_port,
                                  const std::string &route_name);
const std::vector<fpga::Wire> *
findBoundRoute(const rtl::Net *net, const rtl::Inst *from, const rtl::Inst *to,
               const std::string &from_port, const std::string &to_port,
               const std::string &route_name);
size_t findRouteIndex(const rtl::Inst &inst, const std::vector<fpga::Wire> *route);
bool netEndpointIsVoid(const rtl::Net &net, rtl::Inst *endpoint,
                       const std::string &port);
bool netBindingIsVoid(const rtl::Net &net, const rtl::NetRouteBinding &binding);
bool samePhysicalSource(const rtl::Inst *left, const std::string &left_port,
                        const rtl::Inst *right, const std::string &right_port);
std::string stableInstName(rtl::Inst *inst);
void collectLeafInsts(rtl::Inst &inst, std::vector<rtl::Inst *> &out);
bool isGeneratedPassthroughInst(rtl::Inst *inst);
bool netHasCompleteRouteExcept(rtl::Net &net, size_t skip_index);
bool bindingHasRoutedSourceExit(const rtl::NetRouteBinding &binding);
bool hasCompleteSourceExitBinding(rtl::Inst &inst, const std::string &port);
// Tile, crossbar and endpoint checks.
bool sameCoord(const fpga::Coord &a, const fpga::Coord &b);
int routeDistance(const fpga::Coord &a, const fpga::Coord &b);
rtl::Inst *instFromTileRef(RefBase<Referable<fpga::Tile>> *ref);
bool siteOccupied(fpga::Tile &tile, int site_index);
bool compatibleSiteType(const rtl::Inst &inst, const fpga::SiteModel &site);
std::vector<const fpga::Pin *> matchingPins(const fpga::SiteModel &site,
                                            const std::string &logical_port,
                                            fpga::TilePinNameType direction);
bool isIOBEndpoint(const rtl::Inst &inst);
bool isIoBuffer(const rtl::Inst &inst,
                const std::multimap<std::string, std::string> &buffer_ports);
bool sameSourceEndpoint(const fpga::Wire &existing, rtl::Inst &from,
                        const std::string &from_port, int local);
bool isConcreteRouteTile(const fpga::Tile &tile);
bool supportsLocalNodes(const fpga::Tile &tile, NodeMask nodes);
bool isRoutableOutputLocal(const fpga::Tile &tile, int local);
bool supportsOutputLocalNodes(const fpga::Tile &tile, NodeMask nodes);
NodeMask incomingDstMaskForRouteTile(fpga::Tile &tile);
bool routeTileHasIncomingForLocalNodes(fpga::Tile &tile, NodeMask local_nodes);
bool targetPinsHaveUnreservedEntryPath(fpga::Tile &tile, NodeMask pin_nodes,
                                       NodeMask reserved_joints);
bool bindingFromTile(const rtl::NetRouteBinding &binding, const fpga::Tile &tile);
bool bindingToTile(const rtl::NetRouteBinding &binding, const fpga::Tile &tile);
bool bindingGroundsInTile(rtl::NetRouteBinding &binding, const fpga::Tile &tile);
bool isDestinationRouteTile(const fpga::Tile &landing, fpga::Coord destination);
int directionIndexForDelta(int dx, int dy);
bool offsetMatchesDirection(int dx, int dy, int direction);
bool inDockWindow(const fpga::Coord &coord, const fpga::Coord &target,
                  int radius);
bool canLeaseIn(const fpga::CBState &cb, int dst, int local, int joint,
                int joint2);
bool numericRouteEdgeExists(const fpga::Wire &wire);

// Route fragments and retained boundaries.
bool routeIsComplete(const std::vector<fpga::Wire> &route);
size_t routeCrossbarFragments(const std::vector<fpga::Wire> *route);
size_t routeUnsharedCrossbarFragments(const std::vector<fpga::Wire> *route);
bool routeHasFabricFragments(const std::vector<fpga::Wire> *route);
bool samePhysicalFragment(const fpga::Wire &left, const fpga::Wire &right);
bool beginsTileVisit(const fpga::Wire &previous, const fpga::Wire &current);
size_t firstTileFragment(std::span<const fpga::Wire> route, size_t fragment);
size_t afterTileVisit(std::span<const fpga::Wire> route, size_t fragment);
size_t firstTakeoffEnd(const std::vector<fpga::Wire> &route);
size_t endWithoutTilePins(const std::vector<fpga::Wire> &route);
bool partialRouteEndpoint(const std::vector<fpga::Wire> &route, fpga::Tile *&tile,
                          int &local, std::string &dst_wire);
bool routeHasSharedPrefix(rtl::NetRouteBinding &binding);
bool routeStartsWithSharedPrefix(const std::vector<fpga::Wire> *route);
bool routeHasSharedBranchSuffix(const std::vector<fpga::Wire> *route);
bool routeHasSharedFragments(const std::vector<fpga::Wire> *route);

// Diagnostic names and counts.
bool routeDebugMatches(const char *env_name, const std::string &text);
std::string nodeDebugName(const fpga::Tile &tile, fpga::CBNodeNameType type,
                          int node);
fpga::InternedString dstName(const fpga::Tile &tile, int dst);
int debugJumpDeltaX(int jump);
int debugJumpDeltaY(int jump);
size_t countSetBits(NodeMask value);
size_t countDeadendBits();
size_t countDeadendTiles();


// A terminal path must not consume joints required by another packed input.
// Used by packing_test.cpp, RouteHelpers.cpp.
inline bool terminalEntryAvoidsReservedJoints(int joint, int joint2,
                                              NodeMask reserved)
{
    NodeMask used{};
    if (joint >= 0)
    {
        used |= NodeMask{0, 1} << joint;
    }

    if (joint2 >= 0)
    {
        used |= NodeMask{0, 1} << joint2;
    }

    return (used & reserved) == NodeMask{};
}

// An ownerless duplicate is stale only when an identical complete physical
// binding exists.
// Used by routing_test.cpp, RouteMoving.cpp, RouteDesign.cpp.
inline bool discardOwnerlessDuplicateBinding(bool has_route,
                                             bool has_complete_twin)
{
    return !has_route && has_complete_twin;
}

// Resource endpoints occupy both their resource tile and attached route tile.
// Used by routing_test.cpp, RouteHelpers.cpp, RoutePreemption.cpp.
inline bool endpointRouteTileMatches(const Coord &resource,
                                     const Coord &attached, const Coord &query)
{
    return (resource.x == query.x && resource.y == query.y) ||
           (attached.x == query.x && attached.y == query.y);
}

// Resource-local node numbers are a valid route-tile fallback only when the
// resource and its crossbar occupy the same grid coordinate.
// Used by RouteDesign.cpp.
template <typename Mask>
Mask mappedOutputCandidateNodes(Mask mapped_nodes, Mask resource_nodes,
                                bool same_coord, bool resource_nodes_supported)
{
    if (mapped_nodes == Mask{} && same_coord && resource_nodes_supported)
    {
        return resource_nodes;
    }

    return mapped_nodes;
}

// Failed speculative Generic suffixes own no live leases, so the committed
// prefix remains the continuation frontier without any rollback.
// Used by routing_test.cpp, RouteDesign.cpp.
inline bool failedGenericContinuationKeepsPrefix(bool fanout_stage,
                                                 bool moving_stage)
{
    return !fanout_stage && !moving_stage;
}

// Basic treats every blocked committed frontier as a deadend. Whether the
// frontier lacks topology or only lacks a free resource does not change retry.
// Used by routing_test.cpp, RouteDesign.cpp.
inline bool failedBasicRootNeedsBackstep(bool fanout_stage, bool moving_stage,
                                         bool root_blocked)
{
    return !fanout_stage && !moving_stage && root_blocked;
}

// Pass one reserves one takeoff. Later passes retain a bounded retry budget;
// the caller stops the current turn after its first successful Generic suffix.
// Used by routing_test.cpp, RouteDesign.cpp.
inline int routeTaskAttemptBudget(bool generic_stage, bool takeoff_sweep,
                                  int configured_budget)
{
    if (generic_stage)
    {
        return takeoff_sweep ? 1 : std::max(1, configured_budget);
    }

    return std::max(1, configured_budget);
}

// Only the initial takeoff reservation is one hop; all continuation passes
// retain the normal bounded five-hop incremental search.
// Used by routing_test.cpp, RouteDesign.cpp.
inline int routeSuffixDepthForPass(bool generic_stage, int stage_pass,
                                   int normal_depth)
{
    if (generic_stage && stage_pass == 1)
    {
        return 1;
    }

    return std::max(1, normal_depth);
}

// Every nonterminal Generic stop conserves its unfinished tasks for the later
// routing stages instead of aborting the complete routing transaction.
// Used by routing_test.cpp, RouteDesign.cpp.
inline bool basicStageRequiresHandoff(bool timeout_reached,
                                      bool congestion_growth,
                                      bool routing_blocked)
{
    return timeout_reached || congestion_growth || routing_blocked;
}

// Constant tasks and ordinary tasks occupy disjoint scheduler modes. This is
// the stage barrier that prevents distributed roots becoming trunks/fanouts.
// Used by routing_test.cpp, RouteDesign.cpp.
inline bool constantTaskModeIsValid(bool constant_mode, bool distributed_source)
{
    return constant_mode == distributed_source;
}

// Reorder Generic tasks with stable linear buckets. The initial takeoff sweep
// Used by RouteDesign.cpp and routing_test.cpp.
// Iterate because queue order, task moves, and classifier callbacks require individual tasks.
template <typename Task, typename RouteClass>
std::array<size_t, 3> prioritizeGenericRouteTasks(std::vector<Task> &tasks,
                                                  RouteClass &&route_class,
                                                  bool prefixes_first = false)
{
    std::array<std::vector<Task>, 3> buckets;
    std::array<size_t, 3> counts{};
    for (std::vector<Task> &bucket : buckets)
    {
        bucket.reserve(tasks.size());
    }

    for (Task &task : tasks)
    {
        size_t index = std::min<size_t>(2, route_class(task));
        ++counts[index];
        buckets[index].push_back(std::move(task));
    }

    tasks.clear();
    tasks.reserve(counts[0] + counts[1] + counts[2]);
    constexpr std::array<size_t, 3> source_first{0, 1, 2};
    constexpr std::array<size_t, 3> progress_first{2, 1, 0};
    const std::array<size_t, 3> &order =
        prefixes_first ? progress_first : source_first;
    for (size_t index : order)
    {
        std::vector<Task> &bucket = buckets[index];
        tasks.insert(tasks.end(), std::make_move_iterator(bucket.begin()),
                     std::make_move_iterator(bucket.end()));
    }

    return counts;
}

// A persistent deferred pool is executable Moving work even when the focused
// active queue has just been cleared between cells.
// Used by moving_test.cpp, RouteDesign.cpp.
inline bool routeSchedulerHasWork(bool active_work, bool moving_stage,
                                  bool deferred_moving_work)
{
    return active_work || (moving_stage && deferred_moving_work);
}

// Count passes without a new low-water mark, after preempted tasks are merged
// back. Completing one trunk while invalidating another is not net progress.
// Comparing with the best count also catches oscillation (6->7->6->7...),
// which a before/after comparison alone would keep resetting.
// Used by routing_test.cpp, RouteDesign.cpp.
inline int updateBasicNoNetProgressPasses(bool basic_stage, size_t after,
                                          size_t &best_remaining, int passes)
{
    if (!basic_stage)
    {
        best_remaining = after;
        return 0;
    }

    if (after < best_remaining || after == 0)
    {
        best_remaining = after;
        return 0;
    }

    return passes + 1;
}

// Preserve the existing Basic retry allowance before source routing.
// Used by routing_test.cpp, RouteDesign.cpp.
inline bool basicNetProgressRequiresHandoff(bool basic_stage, size_t remaining,
                                            int passes, int recursion_limit)
{
    return basic_stage && remaining != 0 &&
           passes >= std::max(6, recursion_limit);
}

// Track sustained Basic queue growth independently from a one-pass preemption
// fluctuation. Leaving Basic or shrinking the queue resets the streak.
// Used by routing_test.cpp, RouteDesign.cpp.
inline size_t updateBasicGrowthPasses(bool basic_stage, size_t before,
                                      size_t after, size_t growth_passes)
{
    return basic_stage && after > before ? growth_passes + 1 : 0;
}

// One productive growth pass is tolerated. Two consecutive growth passes, or
// one growth pass with no completion/advance, prove preemption is diverging.
// Used by routing_test.cpp, RouteDesign.cpp.
inline bool basicGrowthRequiresHandoff(bool basic_stage, size_t before,
                                       size_t after, size_t completed,
                                       size_t advanced, size_t growth_passes)
{
    return basic_stage && after > before &&
           ((completed == 0 && advanced == 0) || growth_passes >= 2);
}

} // namespace pnr

namespace pnr::route_detail
{

// Shared by the stage scheduler and Moving's physical route operations.
inline constexpr size_t FULL_NAME_LIMIT = std::numeric_limits<size_t>::max();
inline constexpr int ROUTE_POS_SOURCE = 0;
inline constexpr int ROUTE_POS_TRANSIT = 1;
inline constexpr int ROUTE_POS_FORK = 2;
void releaseRouteFragments(std::vector<fpga::Wire> &route);
size_t countIncompleteRouteBindings(const rtl::Design &design);
NodeMask routeTileEndpointNodes(const fpga::Tile &route_tile, rtl::Inst &inst,
                                const std::string &port, bool output);
NodeMask routeTileInputNodes(const fpga::Tile &route_tile, rtl::Inst &inst,
                             const std::string &port);

bool targetDstCanEnterPin(const fpga::Tile &tile, int dst_node,
                          NodeMask pin_nodes, bool allow_existing_dst = false);
std::vector<TerminalEntryCandidate> targetEntryCandidates(const fpga::CBType &cb_type,
                                                          int node, int local);
std::vector<fpga::Tile *>
routeTileCandidates(rtl::Inst &inst, const std::string &port, bool output,
                    const fpga::Coord *preferred_target = nullptr);
void fillTilePinEndpoint(fpga::Wire &wire, rtl::Inst &inst, const std::string &port,
                         fpga::TilePinNameType dir);
void prependSourceEndpoint(std::vector<fpga::Wire> &route, rtl::Inst &from,
                           const std::string &from_port);
std::vector<rtl::Net *>
incidentRouteNets(const std::unordered_set<rtl::Inst *> &endpoints,
                  rtl::Net *extra_net = nullptr);
bool passthroughInputSourceEndpoint(rtl::Inst &inst, rtl::Inst *&source_inst,
                                    std::string &source_port);
bool anyRoutableOutputCandidate(const std::vector<fpga::Tile *> &route_tiles,
                                rtl::Inst &inst, const std::string &port,
                                NodeMask output_nodes);
bool anyFreeRoutableOutputCandidate(const std::vector<fpga::Tile *> &route_tiles,
                                    rtl::Inst &inst, const std::string &port,
                                    NodeMask output_nodes, rtl::Net *net);
bool sourceLocalOwnedByDifferentEndpoint(fpga::Tile &route_tile, int local,
                                         rtl::Inst &from,
                                         const std::string &from_port,
                                         rtl::Net *net);

} // namespace pnr::route_detail
