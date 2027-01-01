#include "RouteFork.h"
#include "FinishDriverPlacement.h"
#include "MovedSourceTrunks.h"
#include "MovingRollback.h"
#include "ElapsedClock.h"
#include "RouteDump.h"
#include "FastSearchTree.h"
#include "RouteMoving.h"
#include "RouteBindingAliases.h"
#include "RouteFanouts.h"

#include "RouteDesign.h"
#include "Device.h"
#include "RouteEndpoints.h"
#include "InputRepairBudget.h"
#include "LocalSearch.h"
#include "PinLookupCache.h"
#include "RouteHelpers.h"
#include "RouteReplacementBudget.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "RouteSource.h"
#include "RouteTaskTiming.h"
#include "Tech.h"
#include "TraceRouteBackward.h"
#include "TraceRouteForward.h"
#include "TrunkScanWork.h"
#include "Visualizer.h"
#include "on_return.h"

#include <absl/container/flat_hash_map.h>
#include <absl/container/flat_hash_set.h>
#include <absl/container/inlined_vector.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <format>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <ranges>
#include <sstream>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

using namespace fpga;
using namespace pnr;
using namespace pnr::route_detail;
using technology::Tech;

namespace pnr::route_detail
{

using rtl::routeSourceEndpoint;

// Bound the physical Crossbars that can Ground a sink in a packing resource.
// Called by the open placement scan in RouteDesign::sinkMoving().
// Each resource can attach to a different Crossbar, so a node mask alone cannot supply its coordinates.
static fpga::Rect packingCrossbarExtent(fpga::Device &device)
{
    fpga::Rect extent{{device.size_width, -1}, {device.size_height, -1}};
    for (const fpga::Tile &resource : device.tile_grid)
    {
        if (!resource.tile_type || resource.tile_type->elements.empty())
            continue;
        const auto *crossbar = device.routeTile(resource);
        if (!crossbar)
            continue;
        extent.x.a = std::min(extent.x.a, crossbar->coord.x);
        extent.x.b = std::max(extent.x.b, crossbar->coord.x);
        extent.y.a = std::min(extent.y.a, crossbar->coord.y);
        extent.y.b = std::max(extent.y.b, crossbar->coord.y);
    }
    return extent;
}

// Hold a completed enclosing route's placements while allowing its immediate feedback connection.
// Called by visitMovingConnection(), RouteDesign::sinkMoving(), RouteDesign::driverMoving(), rerouteMovedOutputs().
// Each active request has its own physical endpoints and completion state.
static bool enclosingMoveUsesPlacementFrom(const RouteDesign &router,
                                           const std::vector<rtl::Inst *> &cluster,
                                           bool include_current_request = false)
{
    const auto *requester = router.active_route_request;
    auto *parent = requester;
    if (parent && !include_current_request)
        parent = parent->previous;
    for (; parent; parent = parent->previous)
    {
        const auto &request = parent->request;
        if (!request.from || request.from_port.empty())
            continue;
        const auto driver = routeSourceEndpoint(request.from, request.from_port).first;
        const auto *sink = movingPlacementTarget(request.to);
        // Direct feedback can reconnect both routes in the same immediate move.
        const bool direct_feedback = requester && parent == requester->previous && driver && sink &&
            movingPlacementTarget(requester->request.to) == driver &&
            routeSourceEndpoint(requester->request.from, requester->request.from_port).first == sink;
        const bool moves_endpoint = std::ranges::any_of(cluster, [&](const rtl::Inst *member)
        {
            return member == request.from || member == driver ||
                   (!direct_feedback && (member == request.to || member == sink));
        });
        if (moves_endpoint && router.routeTaskIsComplete(request))
            return true;
    }
    return false;
}

// Enable source diagnostics within the configured window before the Moving Trunks deadline.
// Called by RouteDesign::routeOutTry(), RouteDesign::routeStageSearchCancelled() and TaskCongestionDiagnostic::refresh().
bool sourceTimeoutTraceEnabled(const RouteDesign &router,
                               scalepnr::ElapsedClock::time_point now)
{
    static const auto window = []
    {
        const char *value = std::getenv("SCALEPNR_SOURCE_TIMEOUT_TRACE_MS");
        char *end = nullptr;
        const long ms = value ? std::strtol(value, &end, 10) : 0;
        return std::chrono::milliseconds{
            value && end != value && *end == '\0' && ms > 0 && ms <= 600000
                ? ms
                : 0};
    }();
    return sourceTimeoutDiagnosticWindow(
        router.moving_trunks_stage, router.route_stage_deadline_enabled,
        router.route_stage_deadline, now, window);
}

// Try legal packing positions and check the packed candidate when requested.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(), movingPackingFits().
// Each position has different dedicated neighbors and must be checked recursively.
static bool movingPackingFits(fpga::Tile &tile, fpga::ElementPackingPreview &preview,
                              const std::vector<rtl::Inst *> &order, size_t index,
                              const std::function<bool()> &accept = {},
                              const fpga::ElementPackingChoice *required = nullptr,
                              bool check_live_inputs = false)
{
    if (index == order.size())
        return !accept || accept();
    rtl::Inst *member = order[index];
    if (!member)
        return false;
    for (int pos : tile.candidatePositions(member))
    {
        if (required && member == required->inst && pos != required->pos)
            continue;
        const size_t checkpoint = preview.checkpoint();
        const int reserved = check_live_inputs
            ? preview.reserveAt(member, pos, false)
            : preview.reservePlacementAt(member, pos);
        if (reserved >= 0 && movingPackingFits(tile, preview, order, index + 1,
                                              accept, required, check_live_inputs))
            return true;
        preview.rollback(checkpoint);
    }

    return false;
}

enum class MoveElementClass
{
    other,
    lut,
    mux7,
    mux8,
    fd,
};

// Classify a placed cell for the dedicated LUT, MUX and register packing chain.
// Called by strictClusterDrivers(), strictClusterSinks(), strictMoveCluster() and selectOriginalTrunkOutput().
static MoveElementClass moveElementClass(rtl::Inst *inst)
{
    if (!inst || !inst->cell_ref.peer)
    {
        return MoveElementClass::other;
    }

    const std::string &type = inst->cell_ref->type;
    if (type.find("MUXF8") == 0)
    {
        return MoveElementClass::mux8;
    }

    if (type.find("MUX") == 0)
    {
        return MoveElementClass::mux7;
    }

    if (type.find("FD") == 0)
    {
        return MoveElementClass::fd;
    }

    if (type.find("LUT") == 0)
    {
        return MoveElementClass::lut;
    }

    return MoveElementClass::other;
}

// Map a Moving packing class to its column in the element layout.
// Called by strictMoveCluster().
static int moveElementColumn(MoveElementClass type)
{
    switch (type)
    {
    case MoveElementClass::lut:
        return 0;
    case MoveElementClass::mux7:
        return 1;
    case MoveElementClass::mux8:
        return 2;
    case MoveElementClass::fd:
        return 3;
    default:
        return 3;
    }

}

// Identify inputs that require a logical driver and sink to move in the same packing cluster.
// Called by strictClusterDrivers(), strictClusterSinks() and strictMoveCluster().
static bool strictMoveChainInput(MoveElementClass driver, MoveElementClass sink,
                                 const rtl::Port *sink_port, rtl::Inst *placed_sink = nullptr)
{
    if (!sink_port)
    {
        return false;
    }

    if ((driver == MoveElementClass::mux7 ||
         driver == MoveElementClass::mux8) &&
        sink == MoveElementClass::fd)
    {
        // During cluster construction the placed lane decides membership. Ordering
        // already selected members must also work after they have been unplaced.
        return sink_port->name == "D" && (!placed_sink ||
            (placed_sink->tile.peer && placed_sink->tile->hasInputPackingDependency(*placed_sink)));
    }

    if (sink_port->name != "I0" && sink_port->name != "I1")
    {
        return false;
    }

    return (driver == MoveElementClass::lut &&
            sink == MoveElementClass::mux7) ||
           (driver == MoveElementClass::mux7 && sink == MoveElementClass::mux8);
}

// Append a nonnull instance only on its first occurrence.
// Called by appendAttachedPassthroughs(), appendClusterDriverFirst(), appendClusterSinkFirst(),
// strictClusterDrivers(), strictClusterSinks() and strictMoveCluster().
static void appendUniqueInst(std::vector<rtl::Inst *> &insts, rtl::Inst *inst)
{
    if (!inst)
    {
        return;
    }

    if (std::find(insts.begin(), insts.end(), inst) == insts.end())
    {
        insts.push_back(inst);
    }

}

// Check whether the instance is a member of this placement cluster.
// Called by appendAttachedPassthroughs(), appendClusterDriverFirst(), appendClusterSinkFirst(),
// passthroughMovesWithCluster(), strictClusterDrivers() and strictClusterSinks().
static bool clusterContainsInst(const std::vector<rtl::Inst *> &insts, rtl::Inst *inst)
{
    return inst && std::find(insts.begin(), insts.end(), inst) != insts.end();
}

// Compare two placement orders by instance identity at every position.
// Called by appendUniqueOrder().
// Equality depends on the instance identity at each ordered position.
static bool sameInstOrder(const std::vector<rtl::Inst *> &a,
                   const std::vector<rtl::Inst *> &b)
{
    if (a.size() != b.size())
    {
        return false;
    }

    for (size_t index = 0; index < a.size(); ++index)
    {
        if (a[index] != b[index])
        {
            return false;
        }

    }

    return true;
}

// Encode the candidate Tile coordinates and element position for retry lookup.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(), placementWasTried().
static uint64_t placementKey(const Coord &coord, int pos)
{
    return pnr::movingPlacementKey(coord.x, coord.y, pos);
}

// Test whether this Tile and element position have already been attempted.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving().
static bool placementWasTried(const std::vector<uint64_t> &tried, const Coord &coord,
                       int pos)
{
    uint64_t key = placementKey(coord, pos);
    return std::find(tried.begin(), tried.end(), key) != tried.end();
}

// Append a distinct nonempty packing order to the candidate list.
// Called by clusterPlacementOrders().
// Distinct orders can have the same members, so their complete sequences must be compared.
static void appendUniqueOrder(std::vector<std::vector<rtl::Inst *>> &orders,
                       std::vector<rtl::Inst *> order)
{
    if (order.empty())
    {
        return;
    }

    for (const std::vector<rtl::Inst *> &old : orders)
    {
        if (sameInstOrder(old, order))
        {
            return;
        }

    }

    orders.push_back(std::move(order));
}

// Decide whether the generated passthrough must accompany the moving cluster.
// Called by appendAttachedPassthroughs().
static bool passthroughMovesWithCluster(rtl::Inst &pass,
                                 const std::vector<rtl::Inst *> &cluster)
{
    if (!isGeneratedPassthroughInst(&pass))
    {
        return false;
    }

    const std::string &kind =
        pass.cell_ref->attributes.at("scalepnr_passthrough");
    if (kind == "source")
    {
        for (rtl::Conn &conn : pass.conns)
        {
            if (!conn.port_ref.peer ||
                conn.port_ref->type != rtl::Port::PORT_IN)
            {
                continue;
            }

            rtl::Conn *driver = conn.follow();
            if (driver && clusterContainsInst(cluster, driver->inst_ref.peer))
            {
                return true;
            }

        }

    }

    if (kind == "target")
    {
        for (rtl::Conn &conn : pass.conns)
        {
            if (!conn.port_ref.peer ||
                conn.port_ref->type != rtl::Port::PORT_OUT || conn.peer)
            {
                continue;
            }

            for (auto *sink_ref : rtl::Conn::getSinks(conn))
            {
                rtl::Conn *sink =
                    sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
                if (sink && clusterContainsInst(cluster, sink->inst_ref.peer))
                {
                    return true;
                }

            }

        }

    }

    return false;
}

// Grow the moving cluster to include attached generated passthroughs.
// Called by strictMoveCluster().
static void appendAttachedPassthroughs(std::vector<rtl::Inst *> &cluster)
{
    bool changed = true;
    while (changed && cluster.size() < 64)
    {
        changed = false;
        std::vector<rtl::Inst *> snapshot = cluster;
        for (rtl::Inst *inst : snapshot)
        {
            if (!inst)
            {
                continue;
            }

            for (rtl::Conn &conn : inst->conns)
            {
                if (!conn.port_ref.peer)
                {
                    continue;
                }

                std::vector<rtl::Inst *> candidates;
                if (conn.port_ref->type == rtl::Port::PORT_IN)
                {
                    rtl::Conn *driver = conn.follow();
                    appendUniqueInst(candidates,
                                     driver ? driver->inst_ref.peer : nullptr);
                }

                else if (conn.port_ref->type == rtl::Port::PORT_OUT &&
                         !conn.peer)
                {
                    for (auto *sink_ref : rtl::Conn::getSinks(conn))
                    {
                        rtl::Conn *sink =
                            sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
                        appendUniqueInst(candidates,
                                         sink ? sink->inst_ref.peer : nullptr);
                    }

                }

                for (rtl::Inst *candidate : candidates)
                {
                    if (!isGeneratedPassthroughInst(candidate) ||
                        clusterContainsInst(cluster, candidate) ||
                        !passthroughMovesWithCluster(*candidate, cluster))
                    {
                        continue;
                    }

                    appendUniqueInst(cluster, candidate);
                    changed = true;
                }

            }

        }

    }

}

// Collect the immediate packed drivers of a cluster member.
// Called by appendClusterDriverFirst(), appendClusterSinkFirst() and clusterPlacementOrders().
// Each RTL input names a separate driver whose placed lane determines the dependency.
static std::vector<rtl::Inst *>
strictClusterDrivers(rtl::Inst *inst, const std::vector<rtl::Inst *> &cluster)
{
    std::vector<rtl::Inst *> drivers;
    if (!inst)
    {
        return drivers;
    }

    MoveElementClass sink_type = moveElementClass(inst);
    for (rtl::Conn &input : inst->conns)
    {
        if (!input.port_ref.peer || input.port_ref->type != rtl::Port::PORT_IN)
        {
            continue;
        }

        rtl::Conn *driver_conn = input.follow();
        rtl::Inst *driver = driver_conn ? driver_conn->inst_ref.peer : nullptr;
        if (!clusterContainsInst(cluster, driver) ||
            !strictMoveChainInput(moveElementClass(driver), sink_type,
                                  input.port_ref.peer))
        {
            continue;
        }

        appendUniqueInst(drivers, driver);
    }

    return drivers;
}

// Collect the immediate packed sinks of a cluster member.
// Called by clusterPlacementOrders().
// Each output can drive several pins with independent placement dependencies.
static std::vector<rtl::Inst *>
strictClusterSinks(rtl::Inst *inst, const std::vector<rtl::Inst *> &cluster)
{
    std::vector<rtl::Inst *> sinks;
    if (!inst)
    {
        return sinks;
    }

    MoveElementClass driver_type = moveElementClass(inst);
    for (rtl::Conn &output : inst->conns)
    {
        if (!output.port_ref.peer ||
            output.port_ref->type != rtl::Port::PORT_OUT || output.peer)
        {
            continue;
        }

        for (auto *sink_ref : rtl::Conn::getSinks(output))
        {
            rtl::Conn *sink_conn =
                sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
            rtl::Inst *sink = sink_conn ? sink_conn->inst_ref.peer : nullptr;
            if (!clusterContainsInst(cluster, sink) ||
                !strictMoveChainInput(driver_type, moveElementClass(sink),
                                      sink_conn ? sink_conn->port_ref.peer
                                                : nullptr))
            {
                continue;
            }

            appendUniqueInst(sinks, sink);
        }

    }

    return sinks;
}

// Append the sink before its dedicated-chain drivers when building a packing order.
// Called by appendClusterSinkFirst() and clusterPlacementOrders().
// Sink-first order depends on the actual drivers in the cluster dependency graph.
static void appendClusterSinkFirst(rtl::Inst *inst,
                            const std::vector<rtl::Inst *> &cluster,
                            std::vector<rtl::Inst *> &order)
{
    if (!clusterContainsInst(cluster, inst) || clusterContainsInst(order, inst))
    {
        return;
    }

    appendUniqueInst(order, inst);
    for (rtl::Inst *driver : strictClusterDrivers(inst, cluster))
    {
        appendClusterSinkFirst(driver, cluster, order);
    }

}

// Append dedicated-chain drivers before the sink when building a packing order.
// Called by appendClusterDriverFirst() and clusterPlacementOrders().
// Each driver's dependencies must be ordered before appending its sink.
static void appendClusterDriverFirst(rtl::Inst *inst,
                              const std::vector<rtl::Inst *> &cluster,
                              std::vector<rtl::Inst *> &order)
{
    if (!clusterContainsInst(cluster, inst) || clusterContainsInst(order, inst))
    {
        return;
    }

    for (rtl::Inst *driver : strictClusterDrivers(inst, cluster))
    {
        appendClusterDriverFirst(driver, cluster, order);
    }

    appendUniqueInst(order, inst);
}

// Build distinct placement orders for the members of a Moving cluster.
// Called by RouteDesign::failRouting() and RouteDesign::sinkMoving().
// Each cluster member can start a different dependency-respecting packing order.
std::vector<std::vector<rtl::Inst *>>
clusterPlacementOrders(const std::vector<rtl::Inst *> &cluster)
{
    std::vector<std::vector<rtl::Inst *>> orders;
    appendUniqueOrder(orders, cluster);
    if (cluster.size() > 1)
    {
        std::vector<rtl::Inst *> reversed = cluster;
        std::reverse(reversed.begin(), reversed.end());
        appendUniqueOrder(orders, std::move(reversed));
    }

    std::vector<rtl::Inst *> sink_first;
    for (rtl::Inst *inst : cluster)
    {
        if (strictClusterSinks(inst, cluster).empty())
        {
            appendClusterSinkFirst(inst, cluster, sink_first);
        }

    }

    for (rtl::Inst *inst : cluster)
    {
        appendClusterSinkFirst(inst, cluster, sink_first);
    }

    appendUniqueOrder(orders, std::move(sink_first));

    std::vector<rtl::Inst *> driver_first;
    for (rtl::Inst *inst : cluster)
    {
        if (strictClusterDrivers(inst, cluster).empty())
        {
            appendClusterDriverFirst(inst, cluster, driver_first);
        }

    }

    for (rtl::Inst *inst : cluster)
    {
        appendClusterDriverFirst(inst, cluster, driver_first);
    }

    appendUniqueOrder(orders, std::move(driver_first));
    return orders;
}

// Collect the placed cells and attached passthroughs that must move with this cell.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::routeMovingConnections(), markMovingClusterFinished(),
// movingClusterKey(), movingFocusEndpointClosure() and unmarkMovingClusterFinished(), with
// calls in 8.3_moving_trunks_move_landing_preemption.cpp.
std::vector<rtl::Inst *> strictMoveCluster(rtl::Inst *seed)
{
    std::vector<rtl::Inst *> cluster;
    std::vector<rtl::Inst *> stack;
    fpga::Tile *seed_tile = seed && seed->tile.peer ? &*seed->tile : nullptr;
    appendUniqueInst(cluster, seed);
    appendUniqueInst(stack, seed);
    while (!stack.empty() && cluster.size() < 32)
    {
        rtl::Inst *inst = stack.back();
        stack.pop_back();
        MoveElementClass inst_type = moveElementClass(inst);
        if (inst_type == MoveElementClass::other)
        {
            continue;
        }

        for (rtl::Conn &input : inst->conns)
        {
            if (!input.port_ref.peer ||
                input.port_ref->type != rtl::Port::PORT_IN)
            {
                continue;
            }

            rtl::Conn *driver_conn = input.follow();
            rtl::Inst *driver =
                driver_conn ? driver_conn->inst_ref.peer : nullptr;
            if (!driver || !driver->cell_ref.peer)
            {
                continue;
            }

            if (!seed_tile || !driver->tile.peer || &*driver->tile != seed_tile)
            {
                continue;
            }

            if (!strictMoveChainInput(moveElementClass(driver), inst_type,
                                      input.port_ref.peer, inst))
            {
                continue;
            }

            size_t old_size = cluster.size();
            appendUniqueInst(cluster, driver);
            if (cluster.size() != old_size)
            {
                stack.push_back(driver);
            }

        }

        for (rtl::Conn &output : inst->conns)
        {
            if (!output.port_ref.peer ||
                output.port_ref->type != rtl::Port::PORT_OUT || output.peer)
            {
                continue;
            }

            for (auto *sink_ref : rtl::Conn::getSinks(output))
            {
                rtl::Conn *sink_conn =
                    sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
                rtl::Inst *sink =
                    sink_conn ? sink_conn->inst_ref.peer : nullptr;
                if (!sink || !sink->cell_ref.peer)
                {
                    continue;
                }

                if (!seed_tile || !sink->tile.peer || &*sink->tile != seed_tile)
                {
                    continue;
                }

                if (!strictMoveChainInput(inst_type, moveElementClass(sink),
                                          sink_conn ? sink_conn->port_ref.peer
                                                    : nullptr, sink))
                {
                    continue;
                }

                size_t old_size = cluster.size();
                appendUniqueInst(cluster, sink);
                if (cluster.size() != old_size)
                {
                    stack.push_back(sink);
                }

            }

        }

    }

    appendAttachedPassthroughs(cluster);
    std::sort(cluster.begin(), cluster.end(),
              [](rtl::Inst *a, rtl::Inst *b)
              {
                  int a_col = moveElementColumn(moveElementClass(a));
                  int b_col = moveElementColumn(moveElementClass(b));
                  if (a_col != b_col)
                  {
                      return a_col > b_col;
                  }

                  return stableInstName(a) < stableInstName(b);
              });
    return cluster;
}

// Collect the packable members whose placements would change during sink relocation.
// Called by RouteDesign::sinkMoving() and RouteDesign::rerouteMovedOutputs().
static std::vector<rtl::Inst *> destinationMoveCluster(rtl::Inst &sink)
{
    auto cluster = strictMoveCluster(&sink);
    // Generated endpoints are rehomed after moving the packed elements.
    std::erase_if(cluster, [](rtl::Inst *member)
                  { return isGeneratedPassthroughInst(member); });
    if (cluster.empty())
        cluster.push_back(&sink);
    return cluster;
}

// Identify a displaced output whose sink must stay at its current placement during this move.
// Called by RouteDesign::sinkMoving(), moveInputSources() and rerouteMovedOutputs().
static bool movingOutputSinkHeld(const RouteDesign &router, const RouteDesign::RouteTask &output,
                                 rtl::Inst *sink)
{
    return (sink && router.moving_input_cells.contains(sink)) ||
           (router.active_route_request && output.to && output.to->tile.peer &&
            enclosingMoveUsesPlacementFrom(router, destinationMoveCluster(*output.to), true));
}

// Resolve the current canonical owner because passthrough insertion can change strict packing-cluster membership while Moving routing is active.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::movingCooldownEpochs(), RouteDesign::routeMovingConnections(), RouteDesign::routeDesign() and
// RouteDesign::tryCompleteMovingSourcePrefix().
uintptr_t movingClusterKey(rtl::Inst *inst)
{
    if (!inst)
    {
        return 0;
    }

    std::vector<rtl::Inst *> cluster = strictMoveCluster(inst);
    rtl::Inst *owner = pnr::movingClusterOwner(
        cluster, inst, [](rtl::Inst *left, rtl::Inst *right)
        { return stableInstName(left) < stableInstName(right); });
    return reinterpret_cast<uintptr_t>(owner);
}

// Mark all members because later route tasks can reference any element in the strict packing cluster, not only its canonical placement-history owner.
// Called by RouteDesign::routeMovingConnections() and RouteDesign::routeDesign().
// Each member has its own identity in the set of finished placements.
void markMovingClusterFinished(std::unordered_set<uintptr_t> &finished,
                               rtl::Inst *inst)
{
    std::vector<rtl::Inst *> cluster = strictMoveCluster(inst);
    if (cluster.empty() && inst)
    {
        cluster.push_back(inst);
    }

    for (rtl::Inst *member : cluster)
    {
        if (member)
        {
            finished.insert(reinterpret_cast<uintptr_t>(member));
        }

    }

}

// Invalidate every member mark when later routing work breaks a completed cluster.
// Called by RouteDesign::sinkMoving() and RouteDesign::routeMovingConnections().
// Each cluster member's identity must be erased from the finished set.
void unmarkMovingClusterFinished(std::unordered_set<uintptr_t> &finished,
                                 rtl::Inst *inst)
{
    // Reconstruct the same strict cluster that was marked after successful
    // Moving.
    std::vector<rtl::Inst *> cluster = strictMoveCluster(inst);
    // A standalone instance is its own cluster.
    if (cluster.empty() && inst)
    {
        // Include the focus so its stale finished mark is removed.
        cluster.push_back(inst);
    }

    // Clear every member because any member can appear in a later route task.
    for (rtl::Inst *member : cluster)
    {
        // Ignore absent optional members.
        if (member)
        {
            // Permit the invalidated cluster member to be selected by Moving
            // again.
            finished.erase(reinterpret_cast<uintptr_t>(member));
        }

    }

}

// Read the output limit for detailed Moving path diagnostics.
// No in-tree callers.
int movePathDebugLineLimit()
{
    const char *value = std::getenv("SCALEPNR_DEBUG_MOVE_PATH_LINES");
    if (!value || !*value)
    {
        return 100000;
    }

    char *end = nullptr;
    long limit = std::strtol(value, &end, 10);
    if (end == value || limit <= 0 || limit > 1000000)
    {
        return 100000;
    }

    return static_cast<int>(limit);
}

// Audit resources removed from one moved-sink suffix against the live bitmaps.
// Called by RouteDesign::sinkMoving().
//
// Every remaining lease must resolve to another routed net, never an orphan bit.
static void logMovedSuffixLeaseAudit(const std::string &route_name,
                              const std::vector<Wire> &removed)
{
    std::unordered_set<std::string> seen;
    size_t checked = 0;
    size_t still_leased = 0;
    size_t orphaned = 0;
    auto audit_node = [&](const Coord &coord, fpga::CBNodeNameType type,
                          int node, const char *resource)
    {
        if (node < 0)
        {
            return;
        }

        std::string key = std::format("{}:{}:{}:{}", coord.x, coord.y,
                                      static_cast<int>(type), node);
        if (!seen.insert(key).second)
        {
            return;
        }

        Tile *tile = fpga::Device::current().getTile(coord.x, coord.y);
        if (!tile)
        {
            return;
        }

        NodeMask bit = NodeMask{0, 1} << node;
        bool leased = type == fpga::CB_NODE_SRC
                          ? (tile->cb.src_busy.nodes & bit) != NodeMask{}
                      : type == fpga::CB_NODE_DST
                          ? (tile->cb.dst_busy.nodes & bit) != NodeMask{}
                      : type == fpga::CB_NODE_JOINT
                          ? (tile->cb.joint_busy.nodes & bit) != NodeMask{}
                          : tile->isPinNodeLeased(node) ||
                                (tile->cb.local_busy.nodes & bit) != NodeMask{};
        ++checked;
        if (!leased)
        {
            return;
        }

        ++still_leased;
        std::string owner = nodeOwnerForDump(tile, type, node, false);
        if (owner.empty())
        {
            ++orphaned;
        }

        PNR_LOG1("ROUT",
                 "routeDesign moving suffix lease retained: route='{}', "
                 "resource={}, "
                 "coord=({},{}), type={}, node={} '{}', owner='{}', orphan={}",
                 route_name, resource, coord.x, coord.y, static_cast<int>(type),
                 node, nodeDebugName(*tile, type, node), owner,
                 owner.empty());
    };

    for (size_t index = 0; index < removed.size(); ++index)
    {
        const Wire &fragment = removed[index];
        if (fragment.shared)
        {
            continue;
        }

        if (fragment.type == Wire::WIRE_TILE_PIN)
        {
            audit_node(fragment.from, fpga::CB_NODE_LOCAL, fragment.local,
                       "tile_pin");
            continue;
        }

        if (fragment.type != Wire::WIRE_CROSSBAR)
        {
            continue;
        }

        audit_node(fragment.from, fpga::CB_NODE_SRC, fragment.jump, "src");
        audit_node(fragment.from, fpga::CB_NODE_JOINT, fragment.joint, "joint");
        audit_node(fragment.from, fpga::CB_NODE_JOINT, fragment.joint2,
                   "joint2");
        if (fragment.pos == 0)
        {
            audit_node(fragment.from, fpga::CB_NODE_LOCAL, fragment.local,
                       "source_local");
        }

        else if (fragment.owns_dst)
        {
            audit_node(fragment.from, fpga::CB_NODE_DST, fragment.local,
                       "incoming_dst");
        }

    }

    PNR_LOG1("ROUT",
             "routeDesign moving suffix lease audit: route='{}', "
             "removed_fragments={}, checked_resources={}, still_leased={}, "
             "orphaned={}",
             route_name, removed.size(), checked, still_leased, orphaned);
}

// Detach the placed instance and return its Tile resources to the device.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving().
static void unplaceInst(rtl::Inst &inst, const char *reason = "unknown")
{
    if (!inst.tile.peer)
    {
        return;
    }

    MovingRollback::moving(inst);
    Tile &tile = *inst.tile;
    const std::string &type = inst.cell_ref->type;
    if (type.find("FD") == 0)
    {
        tile.regs_cnt = std::max(0, tile.regs_cnt - 1);
    }

    else if (type.find("LUT") == 0)
    {
        if (inst.cnt_inputs == 1)
        {
            tile.luts1cnt = std::max(0, tile.luts1cnt - 1);
        }

        else if (inst.cnt_inputs == 6)
        {
            tile.luts6cnt = std::max(0, tile.luts6cnt - 1);
        }

        else
        {
            tile.luts5cnt = std::max(0, tile.luts5cnt - 1);
        }

    }

    else if (type.find("CARRY") == 0)
    {
        tile.carry = 0;
    }

    else if (type.find("MUX") == 0)
    {
        tile.mux = 0;
        tile.luts6cnt = std::max(0, tile.luts6cnt - 2);
    }

    if (std::getenv("SCALEPNR_UNPLACE_TRACE"))
    {
        PNR_LOG1("ROUT",
                 "unplaceInst reason={} inst='{}' type='{}' old=({},{})/{}",
                 reason, inst.makeName(FULL_NAME_LIMIT),
                 inst.cell_ref.peer ? inst.cell_ref->type : std::string{},
                 tile.coord.x, tile.coord.y, inst.pos);
    }

    inst.tile.clear();
    tile.invalidatePlacementCaches();
}

// Restore the instance's Tile position and resource counts.
// Called by RouteDesign::sinkMoving() and RouteDesign::driverMoving().
static void restoreInstPlacement(rtl::Inst &inst, Tile &tile, int pos)
{
    const std::string &type = inst.cell_ref->type;
    if (type.find("FD") == 0)
    {
        ++tile.regs_cnt;
    }

    else if (type.find("LUT") == 0)
    {
        if (inst.cnt_inputs == 1)
        {
            ++tile.luts1cnt;
        }

        else if (inst.cnt_inputs == 6)
        {
            ++tile.luts6cnt;
        }

        else
        {
            ++tile.luts5cnt;
        }

    }

    else if (type.find("CARRY") == 0)
    {
        tile.carry = 4;
    }

    else if (type.find("MUX") == 0)
    {
        tile.mux = 1;
        tile.luts6cnt += 2;
    }

    tile.assign(&inst);
    inst.coord = tile.coord;
    inst.pos = pos;
    tile.elements_initialized = false;
}

} // namespace pnr::route_detail

// Remember the first source mapping seen at each level before changing a passthrough.
// Called by RouteDesign::prepareRouteTaskEndpoints().
// Enclosing moves can have different saved endpoints for the same source key.
void pnr::MovingRollback::changingSourceRetarget(RouteDesign &router, const std::string &key)
{
    if (!active)
        return;
    const auto old = router.source_endpoint_retargets.find(key);
    for (auto *move = active; move; move = move->parent)
    {
        move->dirty = true;
        auto [entry, inserted] = move->retargets.try_emplace(key, &router);
        if (inserted && old != router.source_endpoint_retargets.end())
            entry->second.endpoint = old->second;
    }
}

// Release only bits owned by this provisional Landing.
// Called by MovingRollback::restore(), MovingInputLandings::~MovingInputLandings() and allocate().
// Each node kind owns a separate lease mask.
void pnr::route_detail::InputLandingClaim::release()
{
    for (const auto type : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
    {
        RouteEndpoints::terminalMask(*path.tile, type) &= ~leased[type];
        leased[type] = {};
    }
    if (pin_leased)
    {
        path.tile->pin_state.leased_nodes.clearBit(path.pin);
        pin_leased = false;
    }
}

// Restore the entry placement, bound paths, Tile leases and enclosing input reservations.
// Called by Moving, preemption previews, rejectDriver() and exception rollback.
void pnr::MovingRollback::restore()
{
    // Nested searches for the same connection use the enclosing request.
    // rememberCutRoute() only appends, so preserve cuts made before this trial.
    if (active_cuts && active_cuts->size() > original_cut_count)
        active_cuts->resize(original_cut_count);
    if (!dirty)
        return;
    // Restoration must not record itself as another edit of the enclosing pass.
    auto *previous = std::exchange(active, nullptr);
    const on_return resume([&] { active = previous; });

    for (const auto &[key, saved] : retargets)
    {
        auto &lookup = saved.router->source_endpoint_retargets;
        if (saved.endpoint.first)
            lookup.insert_or_assign(key, saved.endpoint);
        else
            lookup.erase(key);
    }

    for (const auto &[inst, old] : placements)
        if (inst->tile.peer && (inst->tile.peer != old.tile || inst->pos != old.slot))
            unplaceInst(*inst, "restore-moving-pass");
    for (const auto &[inst, old] : placements)
    {
        if (!inst->tile.peer && old.tile)
            restoreInstPlacement(*inst, *old.tile, old.slot);
        inst->outline = old.outline;
        inst->pnr_completed = old.completed;
        inst->pnr_reopened = old.reopened;
    }

    // Detach the trial paths before reinstating bindings, including bindings whose
    // route index was reused by another net during an endpoint change.
    std::unordered_map<rtl::Net *, std::vector<std::vector<Wire>>> removed;
    std::vector<std::pair<rtl::Net *, size_t>> missing_routes;
    for (auto &[net, saved] : nets)
    {
        // Skip registration work on untouched routes sharing an endpoint with the trial.
        // Called by restore() before detaching routes.
        const auto unchanged = [&](size_t index)
        {
            const auto &before = saved.bindings[index];
            auto &now = net->routes[index];
            if (before.route_id != now.route_id || before.owner != now.owner ||
                before.route_index != now.route_index || before.from != now.from || before.to != now.to ||
                before.from_port != now.from_port || before.to_port != now.to_port || before.route_name != now.route_name)
                return false;
            if (!saved.captured[index])
                return true;
            const auto *live = fpga::routeBindingStorage(now);
            return live ? std::ranges::equal(*live, saved.routes[index], samePhysicalFragment)
                        : saved.routes[index].empty();
        };
        const auto count = net->routes.size();
        if (saved.bindings.size() == count && std::ranges::all_of(std::views::iota(size_t{0}, count), unchanged))
            continue;
        // A partial unroute can leave a registered prefix. If all remaining
        // paths are unchanged prefixes, only the shortened routes need registration.
        if (count <= saved.bindings.size())
        {
            const auto start = missing_routes.size();
            bool only_removals = true;
            for (size_t i = 0; i < saved.bindings.size(); ++i)
            {
                if (i < count && unchanged(i))
                    continue;
                auto *route = i < count ? fpga::routeBindingStorage(net->routes[i]) : nullptr;
                if (route && !route->empty() &&
                    (net->routes[i].route_id != saved.bindings[i].route_id ||
                     route->size() > saved.routes[i].size() ||
                     !std::equal(route->begin(), route->end(), saved.routes[i].begin(), samePhysicalFragment)))
                {
                    only_removals = false;
                    break;
                }
                if (!saved.routes[i].empty())
                    missing_routes.emplace_back(net, i);
            }
            if (only_removals)
                continue;
            missing_routes.resize(start);
        }
        auto &paths = removed[net];
        // A remote distributed root retained its storage throughout this move.
        std::unordered_set<const std::vector<Wire> *> retained;
        if (net->distributed_source)
            for (size_t i = 0; i < saved.bindings.size(); ++i)
                if (!saved.captured[i])
                    retained.insert(fpga::routeBindingStorage(saved.bindings[i]));
        for (auto &binding : net->routes)
            if (auto *route = fpga::routeBindingStorage(binding);
                route && !route->empty() && !retained.contains(route))
                paths.emplace_back(std::exchange(*route, {}));
    }
    for (const auto &[owner, size] : storage_sizes)
        if (owner->wires.size() > size)
            owner->wires.resize(size);
    for (const auto &[net, saved] : nets)
    {
        net->routes = saved.bindings;
        net->invalidateRouteLookup();
        net->invalidateRouteIdLookup();
        for (size_t i = 0; i < net->routes.size(); ++i)
            if (auto *route = fpga::routeBindingStorage(net->routes[i]); route && saved.captured[i])
                *route = saved.routes[i];
    }

    for (const auto &[net, index] : missing_routes)
        if (auto *route = fpga::routeBindingStorage(net->routes[index]))
            fpga::registerNetRouteTiles(*net, *route, index);
    std::vector<const std::vector<Wire> *> abandoned;
    for (auto &[net, paths] : removed)
    {
        fpga::refreshNetRouteTiles(*net, paths);
        for (const auto &path : paths)
            abandoned.push_back(&path);
    }
    for (auto &[owner, original] : saved_landings)
    {
        // A sibling may have acquired some of the borrowed bits.
        for (auto &claim : *owner)
            claim.release();
        owner->swap(original);
    }
    for (const auto &[tile, old] : tiles)
    {
        tile->cb.restoreLeases(old.cb);
        tile->pin_state = old.pins;
    }
    // A new path can extend beyond all of the saved Tiles. Release its nodes
    // only after every restored sibling is again visible to the owner lookup.
    fpga::releaseRouteLeases(abandoned);
    // Provisional Landings have no bound route to protect them during cleanup.
    for (auto &saved : saved_landings)
        for (const auto &claim : *saved.owner)
        {
            for (const auto type : {CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST})
                RouteEndpoints::terminalMask(*claim.path.tile, type) |= claim.leased[type];
            if (claim.pin_leased)
                claim.path.tile->pin_state.leased_nodes.setBit(claim.path.pin);
        }
    saved_landings.clear();
    dirty = false;
}

namespace pnr::route_detail
{

// Publish a relocated logic cell and record when Moving reopens an earlier admission.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving().
static void reopenMovedPlacement(const RouteDesign &router, rtl::Inst &inst)
{
    inst.coord = inst.tile->coord;
    inst.pnr_reopened |= inst.pnr_completed;
    inst.pnr_completed = false;
    inst.outline.x = (inst.coord.x + 0.25f * static_cast<float>(inst.pos % 4)) /
                     (router.aspect_x > 0 ? router.aspect_x : 1.0f);
    inst.outline.y = (inst.coord.y + 0.25f * static_cast<float>(inst.pos / 4)) /
                     (router.aspect_y > 0 ? router.aspect_y : 1.0f);
}

// Build the complete tile-local endpoint ownership set once when Moving selects a focus; large deferred queues can then test membership directly.
// Called by RouteDesign::driverMoving(), RouteDesign::movingFocusContainsEndpoint(),
// and allIncidentRoutesComplete().
std::unordered_set<rtl::Inst *> movingFocusEndpointClosure(rtl::Inst *focus)
{
    std::unordered_set<rtl::Inst *> closure;
    if (!focus)
    {
        return closure;
    }

    std::vector<rtl::Inst *> pending = strictMoveCluster(focus);
    if (pending.empty())
    {
        pending.push_back(focus);
    }

    fpga::Tile *focus_tile = focus->tile.peer ? &*focus->tile : nullptr;
    while (!pending.empty())
    {
        rtl::Inst *current = pending.back();
        pending.pop_back();
        if (!current || !closure.insert(current).second)
        {
            continue;
        }

        for (rtl::Conn &conn : current->conns)
        {
            if (!conn.port_ref.peer)
            {
                continue;
            }

            rtl::Net *net =
                findNetByDesignator(*current, conn.port_ref->designator);
            if (!net || !net->designatorIsVoid(conn.port_ref->designator))
            {
                continue;
            }

            auto append_neighbor = [&](rtl::Inst *neighbor)
            {
                if (!neighbor || !focus_tile || !neighbor->tile.peer ||
                    &*neighbor->tile != focus_tile)
                {
                    return;
                }

                if (!isGeneratedPassthroughInst(current) &&
                    !isGeneratedPassthroughInst(neighbor))
                {
                    return;
                }

                if (!closure.contains(neighbor))
                {
                    pending.push_back(neighbor);
                }

            };

            if (conn.port_ref->type == rtl::Port::PORT_OUT && !conn.peer)
            {
                for (auto *sink_ref : rtl::Conn::getSinks(conn))
                {
                    rtl::Conn *sink =
                        sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
                    append_neighbor(sink ? sink->inst_ref.peer : nullptr);
                }

            }

            else if (conn.port_ref->type == rtl::Port::PORT_IN)
            {
                rtl::Conn *driver = conn.follow();
                append_neighbor(driver ? driver->inst_ref.peer : nullptr);
            }

        }

    }

    return closure;
}

// Append a generated passthrough once to the neighboring instances.
// Called by generatedPassthroughNeighbors().
static void appendUniquePassthroughNeighbor(std::vector<rtl::Inst *> &neighbors,
                                     rtl::Inst *inst)
{
    if (!isGeneratedPassthroughInst(inst))
    {
        return;
    }

    if (std::find(neighbors.begin(), neighbors.end(), inst) == neighbors.end())
    {
        neighbors.push_back(inst);
    }

}

// Collect generated passthroughs attached to the moving endpoint.
// Called by RouteDesign::sinkMoving() and RouteDesign::routeMovingConnections().
// Each input or output reaches a different set of neighboring passthrough instances.
std::vector<rtl::Inst *> generatedPassthroughNeighbors(rtl::Inst &inst)
{
    // Moving a real element invalidates generated tile-local passthroughs
    // attached to it.
    std::vector<rtl::Inst *> neighbors;
    for (rtl::Conn &conn : inst.conns)
    {
        if (!conn.port_ref.peer)
        {
            continue;
        }

        rtl::Net *net = findNetByDesignator(inst, conn.port_ref->designator);
        if (!net || !net->designatorIsVoid(conn.port_ref->designator))
        {
            continue;
        }

        if (conn.port_ref->type == rtl::Port::PORT_OUT && !conn.peer)
        {
            for (auto *sink_ref : rtl::Conn::getSinks(conn))
            {
                rtl::Conn *sink_conn =
                    sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
                appendUniquePassthroughNeighbor(
                    neighbors, sink_conn ? sink_conn->inst_ref.peer : nullptr);
            }

        }

        else if (conn.port_ref->type == rtl::Port::PORT_IN)
        {
            rtl::Conn *driver = conn.follow();
            appendUniquePassthroughNeighbor(
                neighbors, driver ? driver->inst_ref.peer : nullptr);
        }

    }

    return neighbors;
}

// Check completion of all route bindings incident on the instance and its endpoint chain.
// Called by RouteDesign::sinkMoving().
bool allIncidentRoutesComplete(rtl::Inst &inst)
{
    if (!parentModule(inst))
    {
        return true;
    }

    // Resolve generated tile-local endpoints once; repeating that traversal for
    // every binding makes completion audits quadratic on large modules.
    std::unordered_set<rtl::Inst *> focus_endpoints =
        movingFocusEndpointClosure(&inst);
    for (rtl::Net *net : incidentRouteNets(focus_endpoints))
    {
        if (!net || net->void_net ||
            (!net->routeCanBePreempted() && !net->distributed_source))
        {
            continue;
        }

        for (const rtl::NetRouteBinding &binding : net->routes)
        {
            if (netBindingIsVoid(*net, binding))
            {
                continue;
            }

            if (!pnr::routeBindingTouchesKnownEndpoint(
                    binding, [&](rtl::Inst *endpoint)
                    { return focus_endpoints.contains(endpoint); }))
            {
                continue;
            }

            if (!binding.owner ||
                binding.route_index >= binding.owner->wires.size())
            {
                return false;
            }

            if (!routeIsComplete(binding.owner->wires[binding.route_index]))
            {
                return false;
            }

        }

    }

    return true;
}

// Moving can grow from a committed prefix even when preemption removed its sibling's terminal.
// Called by RouteDesign::sinkMoving().
// Completion and physical endpoint identity reside on individual bindings in each candidate net.
//
// Do not relax completeIndexedFanoutSeedBindings(): the Basic/Fanouts scheduler still uses completion to select
// its seed tasks.
static std::vector<SourceRouteBinding>
incompleteMovingSourceBindings(RouteDesign &router, rtl::Inst &inst,
                               const std::string &port, rtl::Net *task_net)
{
    std::vector<SourceRouteBinding> result;
    auto collect = [&](rtl::Net *net)
    {
        if (!net)
            return;
        for (auto &binding : net->routes)
        {
            if (!samePhysicalSource(binding.from, binding.from_port, &inst,
                                    port))
                continue;
            const auto *route = fpga::routeBindingStorage(binding);
            if (route && !route->empty() && !routeIsComplete(*route))
                result.push_back({net, &binding});
        }

    };

    collect(task_net);
    auto indexed = router.source_route_nets.find(sourceRouteKey(&inst, port));
    if (indexed != router.source_route_nets.end())
    {
        for (auto *net : indexed->second)
            if (net != task_net)
                collect(net);
    }

    else if (auto *module = parentModule(inst))
    {
        for (auto &net : module->nets)
            if (&net != task_net)
                collect(&net);
    }

    return result;
}

// Share physical owner lookups while gathering the retained branches of one source.
struct MovingPrefixOwnerProofs
{
    fpga::RouteOwnerQueries registered_owners;
    std::unordered_map<Tile *, std::unordered_map<unsigned, bool>> matches_source;
};

// Verify the contiguous fabric against live leases and same-source owners within the connection deadline.
// Called by the single-binding prefix checks and retained anchor gathering in visitMovingConnection().
static size_t movingConnectedPrefixSize(rtl::NetRouteBinding &binding,
                                        MovingPrefixOwnerProofs *owner_proofs)
{
    const auto *route = fpga::routeBindingStorage(binding);
    if (!route || !binding.from || !binding.from->tile.peer)
        return 0;
    auto &device = fpga::Device::current();
    // Check a live lease's physical source and allow a free node only at an open boundary or mapped output.
    // Called for the departure, arrival and optional JOINTs by movingConnectedPrefixSize().
    const auto usable_node = [&](Tile &tile, fpga::CBNodeNameType type, int node,
                                 bool source_reference = false, bool free_boundary = false)
    {
        if (node < 0 || node >= CB_MAX_NODES)
            return false;
        const NodeMask &mask = type == fpga::CB_NODE_SRC   ? tile.cb.src_busy.nodes
                               : type == fpga::CB_NODE_DST ? tile.cb.dst_busy.nodes
                               : type == fpga::CB_NODE_JOINT
                                   ? tile.cb.joint_busy.nodes
                                   : tile.cb.local_busy.nodes;
        // The mapped output can be a free source reference. The open end of
        // an incomplete prefix can also be free. An occupied node in either
        // position still requires proof that its owners share this source.
        if (!mask.testBit(node))
        {
            if (free_boundary)
                return true;
            if (!(source_reference && type == fpga::CB_NODE_LOCAL))
                return false;
        }
        const auto match = [&](const fpga::NetRouteRef &owner)
        {
            const auto &other = owner.net->routes[owner.binding_index];
            return samePhysicalSource(other.from, other.from_port,
                                      binding.from, binding.from_port);
        };
        // Route registrations are unchanged while the caller gathers anchors.
        if (!owner_proofs)
            return fpga::allNetOwnersMatch(tile, type, node, match);
        auto &proofs = owner_proofs->matches_source[&tile];
        const auto [entry, inserted] =
            proofs.try_emplace(unsigned(type) * CB_MAX_NODES + node);
        if (inserted)
            entry->second = owner_proofs->registered_owners.allMatch(tile, type, node, match);
        return entry->second;
    };

    size_t keep = 0;
    const Wire *previous = nullptr;
    RouteSearchBudget::NodeProbeTimer prefix_timer;
    for (size_t i = 0; i < route->size(); ++i)
    {
        prefix_timer.expired(nullptr);
        const auto &wire = (*route)[i];
        const size_t following = i + 1;
        const bool ends_at_boundary = following == route->size();
        if (i == 0 && wire.type == Wire::WIRE_FORK)
        {
            auto *at = device.getTile(wire.to.x, wire.to.y);
            if (!at || !usable_node(*at, static_cast<fpga::CBNodeNameType>(wire.to_node_type), wire.to_node))
                break;
            previous = &wire;
            keep = 1;
            continue;
        }
        if (!previous && wire.type == Wire::WIRE_TILE_PIN)
            continue;
        if (wire.type == Wire::WIRE_ROUTE_EDGE)
        {
            if (!numericRouteEdgeExists(wire))
                break;
            auto *from = device.getTile(wire.from.x, wire.from.y);
            auto *to = device.getTile(wire.to.x, wire.to.y);
            if (!previous)
            {
                if (wire.from_node_type != fpga::CB_NODE_LOCAL ||
                    !routeTileEndpointNodes(*from, *binding.from,
                                            binding.from_port, true)
                         .testBit(wire.from_node))
                    break;
            }

            else
            {
                const int last_type = previous->type != Wire::WIRE_CROSSBAR
                                          ? previous->to_node_type
                                          : fpga::CB_NODE_DST;
                const int last_node = previous->type != Wire::WIRE_CROSSBAR
                                          ? previous->to_node
                                          : previous->dst;
                if (!sameCoord(previous->to, wire.from) ||
                    last_type != wire.from_node_type ||
                    last_node != wire.from_node)
                    break;
            }

            if (!usable_node(*from, static_cast<fpga::CBNodeNameType>(wire.from_node_type),
                             wire.from_node, !previous) ||
                !usable_node(*to, static_cast<fpga::CBNodeNameType>(wire.to_node_type),
                             wire.to_node, false, ends_at_boundary && !wire.owns_dst))
                break;
            previous = &wire;
            keep = i + 1;
            continue;
        }

        if (wire.type != Wire::WIRE_CROSSBAR || wire.jump < 0 || wire.dst < 0)
            break; // Never borrow a terminal or an unsupported fragment.
        auto *from = device.getTile(wire.from.x, wire.from.y);
        auto *to = device.getTile(wire.to.x, wire.to.y);
        if (!from || !to || !from->cb_type || !to->cb_type)
            break;
        if (!previous)
        {
            if (wire.pos != ROUTE_POS_SOURCE || wire.local < 0 ||
                wire.local >= CB_MAX_NODES ||
                !routeTileEndpointNodes(*from, *binding.from, binding.from_port,
                                        true)
                     .testBit(wire.local))
                break;
        }

        else if (wire.pos == ROUTE_POS_SOURCE ||
                 previous->to.x != wire.from.x ||
                 previous->to.y != wire.from.y ||
                 (previous->type != Wire::WIRE_CROSSBAR
                      ? previous->to_node_type != fpga::CB_NODE_DST ||
                            previous->to_node != wire.local
                      : previous->dst != wire.local))
        {
            break;
        }

        if (!usable_node(*from, previous ? fpga::CB_NODE_DST : fpga::CB_NODE_LOCAL,
                         wire.local, !previous) ||
            !usable_node(*from, fpga::CB_NODE_SRC, wire.jump) ||
            !usable_node(*to, fpga::CB_NODE_DST, wire.dst,
                         false, ends_at_boundary && !wire.owns_anchor) ||
            (wire.joint >= 0 &&
             !usable_node(*from, fpga::CB_NODE_JOINT, wire.joint)) ||
            (wire.joint2 >= 0 &&
             !usable_node(*from, fpga::CB_NODE_JOINT, wire.joint2)))
            break;
        const auto targets = device.resolveJumpTargets(*from, wire.jump);
        if (std::none_of(
                targets.begin(), targets.end(), [&](const auto &target)
                { return target.tile == to && target.dst_node == wire.dst; }))
            break;
        previous = &wire;
        keep = i + 1;
    }

    return keep;
}

// Return the driver's live prefix when checking one binding outside anchor gathering.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeNetTaskImpl() and visitMovingConnection().
size_t movingConnectedPrefixSize(rtl::NetRouteBinding &binding)
{
    return movingConnectedPrefixSize(binding, nullptr);
}

// Derive the Moving attempt limit from the active cell count.
// Called by RouteDesign::routeDesign().
int moveAttemptLimitFromCells(int cells)
{
    return std::max(16, cells / 10);
}

// Check whether an ordinary fixed input has any last arc a forward trace could use.
// Called by visitMovingConnection().
//
// Direct LOCAL and DST edges and the live owners of each occupied JOINT are distinct alternatives.
static bool fixedInputHasUsablePredecessor(Tile &tile, int pin,
                                           const RouteDesign::RouteTask &task)
{
    auto &cb = *tile.cb_type;
    cb.ensureDerivedMasks();
    const auto &joints = cb.local_reachable_joints.get(pin).nodes;
    if (joints == NodeMask{} || (joints & ~tile.cb.joint_busy.nodes) != NodeMask{})
        return true;

    // The root can already be this LOCAL. Direct arcs also bypass all terminal JOINTs.
    if (routeTileEndpointNodes(tile, *task.from, task.from_port, true).testBit(pin) ||
        std::ranges::any_of(cb.local_local.values, [&](const auto &row)
            { return row.second.nodes.testBit(pin); }) ||
        std::ranges::any_of(localSearchEntries(cb, pin), [](const auto &entry)
            { return entry.joint < 0; }))
        return true;

    return joints.for_each_set_bit([&](int joint)
    {
        const auto users = fpga::findNetRoutesByNode(tile, fpga::CB_NODE_JOINT, joint);
        // A private Const may still have a same-Crossbar replacement. Shared Const
        // branches stay leased under the endpoint preemption rule.
        return users.size() < 2 || std::ranges::any_of(users, [](const auto &user)
            { return !user.net || !user.net->distributed_source; });
    });
}

// Read the DST anchor of a connected branch, including physical jumps within one Crossbar.
// Called by visitMovingConnection() and RouteDesign::sinkMoving().
// Resolve an owned arrival or the start of a detached branch.
// Called by visitMovingConnectionImpl() and sinkMoving().
static int movingBranchAnchorDst(const Wire &wire)
{
    if (wire.type == Wire::WIRE_CROSSBAR && wire.jump >= 0)
        return wire.dst;
    if (wire.type == Wire::WIRE_ROUTE_EDGE && wire.from_node_type == fpga::CB_NODE_SRC &&
        wire.to_node_type == fpga::CB_NODE_DST)
        return wire.to_node;
    if (wire.type == Wire::WIRE_FORK && wire.to_node_type == fpga::CB_NODE_DST)
        return wire.to_node;
    return fpga::routeAnchorDst(wire);
}

// Check whether any placed Takeoff can reach a Landing approach within the short JUMP limit.
// Called by visitMovingConnection() and driverMoving() before bounded held-sink proofs.
// Each driver and sink Crossbar pair has its own coordinate difference.
static bool shortTakeoffCanReachLanding(const RouteDesign &router,
                                         const RouteStartNodes &starts,
                                         std::span<Tile *const> targets, int hops)
{
    auto &device = router.fpga ? *router.fpga : fpga::Device::current();
    if (!device.reverse_topology_ready || !device.jumps_stay_on_routing_tiles || targets.empty())
        return true;

    // Bound the displacement to the edge of the Landing approach.
    // Called for both axes of each mapped Crossbar pair.
    const auto axis_reachable = [hops](int delta, int span)
    {
        return std::abs(delta) <= static_cast<int64_t>(span) * hops + fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
    };
    return std::ranges::any_of(starts, [&](const auto &start)
    {
        auto *tile = std::get<0>(start);
        if (device.routeTile(*tile) != tile)
            return true;
        return std::ranges::any_of(targets, [&](const Tile *target)
        {
            const Coord delta = target->coord - tile->coord;
            return axis_reachable(delta.x, device.maximum_jump_span.x) &&
                   axis_reachable(delta.y, device.maximum_jump_span.y);
        });
    });
}

// Check whether the wider corridor admits another direct Takeoff from a free or retained output.
// Called by visitMovingConnection() and RouteDesign::driverMoving() before a placed Backward search.
// The mapped LOCALs and SRCs can lead to different Tile coordinates and independently leased DSTs.
static bool placedTakeoffNeedsExtraOvershoot(const FixedDriverTakeoff &driver, Coord sink,
                                              bool include_owned_output = false)
{
    if (held_route_overshoot_tiles <= route_overshoot_tiles)
        return false;
    const auto &tile = *driver.tile;
    // A retained Fanout already owns its mapped output. The caller filters
    // foreign owners before offering those LOCALs to the placed search.
    const auto outputs = include_owned_output ? driver.output_locals
                                              : driver.output_locals & ~tile.cb.local_busy.nodes;
    return visitAllSearchNodes(*tile.cb_type, CB_NODE_LOCAL, outputs, [&](int local)
    {
        return visitTakeoff(TakeoffDirectArrivals{
            tile, local, sink - tile.coord,
            [&](int, const TileJumpTarget &jump)
        {
            return jump.tile && !jump.tile->cb.dst_busy.nodes.testBit(jump.dst_node) &&
                jumpOvershootsTarget(tile.coord, jump.tile->coord, sink) &&
                !jumpOvershootsTarget(tile.coord, jump.tile->coord, sink, held_route_overshoot_tiles);
        }});
    });
}

// Limit the early proof from an already placed output to a known arrival.
// Driver and sink placement searches have no such bound.
constexpr size_t placed_takeoff_probe_depth = 8;

enum class PlacedTakeoffArrivalPass { short_in_corridor, in_corridor, wider_first_jump, wider_corridor };

// Prove a placed path to a free first arrival within the caller's bounds and state allowance.
// Called by try_mapped_takeoff(), try_held_partial_takeoff(), visitMovingConnectionImpl() and search_trunk().
static BackwardTakeoffRoute visitPlacedTakeoffArrivals(
    const RouteStartNodes &starts, Tile &target, const NodeMask &available_pins,
    const NodeMask &reserved, BackwardResolveIndex &index, size_t &remaining,
    const BackwardTakeoffCancel &stop, PlacedTakeoffArrivalPass pass,
    size_t full_suffix_hops = placed_takeoff_probe_depth - 1,
    size_t full_suffix_states = full_search_states_per_hop / 2,
    size_t ingress_states = 0,
    bool *wider_anchor_seen = nullptr,
    const TraceRouteBackward::ReachedDriver *finish_driver = nullptr)
{
    if (!remaining)
        return {};
    struct DirectTakeoff
    {
        size_t start_index;
        Wire jump;
    };
    RouteAnchorOffsets arrivals;
    std::vector<DirectTakeoff> takeoffs;
    const bool wider_first_jump = pass == PlacedTakeoffArrivalPass::wider_first_jump;
    const bool wider_corridor = pass == PlacedTakeoffArrivalPass::wider_corridor;
    const bool wider_pass = wider_first_jump || wider_corridor;
    const bool full_corridor = pass == PlacedTakeoffArrivalPass::in_corridor || wider_corridor;
    const RouteOvershoot corridor{
        .tiles = wider_pass ? held_route_overshoot_tiles : route_overshoot_tiles,
        .wider_anchor_seen = wider_anchor_seen,
        .bound_local_landing = full_corridor};
    auto &device = Device::current();
    for (size_t source_index = 0; source_index < starts.size() && !stop(); ++source_index)
    {
        const auto [source, local, type] = starts[source_index];
        if (type != CB_NODE_LOCAL || !source->cb_type || source->isPinNodeLeased(local) ||
            source->cb.local_busy.nodes.testBit(local))
            continue;
        // Follow the current driver's departures without advancing an external cursor.
        // Called for each mapped output by the placed Takeoff search.
        visitTakeoff(TakeoffDirectArrivals{
            *source, local, target.coord - source->coord,
            [&](int src, const TileJumpTarget &arrival)
        {
            if (!arrival.tile || !arrival.tile->cb_type ||
                arrival.tile->cb.dst_busy.nodes.testBit(arrival.dst_node) ||
                corridor.rejects(source->coord, source->coord, arrival.tile->coord, target.coord) ||
                (!full_corridor &&
                 jumpOvershootsTarget(source->coord, arrival.tile->coord, target.coord) != wider_first_jump))
                return false;
            if (!arrivals.emplace(std::pair{arrival.tile, arrival.dst_node}, takeoffs.size()).second)
                return false;
            const BackwardResolveSource edge{source, src, arrival.jump_node};
            const TraceRouteBackward::EdgeBuilder builder{*arrival.tile, arrival.dst_node, edge};
            takeoffs.push_back({source_index, builder(local, -1, -1, true)});
            return false;
        }, stop});
    }
    if (takeoffs.empty() || stop())
        return {};
    const auto closest = std::ranges::min_element(arrivals, {}, [&](const auto &entry)
    {
        return routeDistance(entry.first.first->coord, target.coord);
    });
    RouteEndpoints endpoints;
    endpoints.search_cancel = &stop;
    TraceRouteBackward backward;
    backward.docking = &endpoints;
    backward.retained_anchors = &arrivals;
    backward.engine = wider_first_jump ? RouteSearchEngine::backward_join : RouteSearchEngine::moving_trunk;
    backward.overshoot = corridor;
    // Check the suffix against the mapped driver before completing the retained search.
    // Called by TraceRouteBackward::visitAllFastBackward() when a suffix reaches a first Takeoff arrival.
    // Each physical JUMP has its own corridor bounds and can add a visit to the driver Tile.
    const TakeoffPathAccept accept_suffix = [&](std::span<const Wire> suffix)
    {
        if (suffix.empty())
            return false;
        const auto &first = suffix.front();
        const int dst = first.type == Wire::WIRE_ROUTE_EDGE ? first.from_node : first.local;
        const auto arrival = arrivals.find({device.getTile(first.from.x, first.from.y), dst});
        if (arrival == arrivals.end())
            return false;
        const auto &takeoff = takeoffs[arrival->second];
        const auto [source, local, type] = starts[takeoff.start_index];
        if (routeUsesNode(suffix, *source, CB_NODE_SRC, takeoff.jump.jump, false, false) ||
            routeUsesNode(suffix, *source, type, local, false, false))
            return false;

        unsigned source_visits = 1;
        for (const auto &wire : suffix)
        {
            if (wire.from == wire.to)
                continue;
            if (corridor.rejects(source->coord, wire.from, wire.to, target.coord))
                return false;
            if (wire.to == source->coord && ++source_visits > COMBINATORIAL_TILE_VISIT_LIMIT)
                return false;
        }
        return true;
    };
    backward.accept_route = &accept_suffix;
    // Complete the exact suffix with the JUMP from the mapped driver LOCAL.
    // Called for each reached candidate and for the selected route returned to the caller.
    const auto append_takeoff = [&](BackwardTakeoffRoute &route, size_t index)
    {
        const auto &chosen = takeoffs[index];
        const auto [source, local, type] = starts[chosen.start_index];
        auto &first = route.fragments.front();
        if (first.type == Wire::WIRE_CROSSBAR)
        {
            first.pos = route_detail::ROUTE_POS_TRANSIT;
            first.owns_dst = true;
        }
        route.fragments.insert(route.fragments.begin(), chosen.jump);
        markGraphArrivals(route.fragments);
        route.anchor_id = chosen.start_index;
        route.source_tile = source;
        route.source_src = chosen.jump.jump;
        route.takeoff.local = local;
        route.used_fixed_takeoff = true;
        return combinatorialRouteVisitsValid(route.fragments);
    };
    // Finish the placed driver when Backward reaches its source-connected first Takeoff.
    // Called by TraceRouteBackward::visitAllFastBackward() before releasing the active suffix.
    const auto finish_suffix = [&](size_t anchor, std::span<const Wire> suffix)
    {
        BackwardTakeoffRoute route;
        route.fragments.assign(suffix.begin(), suffix.end());
        route.success = append_takeoff(route, anchor);
        return route.success && (*finish_driver)(route);
    };
    const TraceRouteBackward::RetainedCandidate reached_suffix = finish_suffix;
    if (finish_driver)
    {
        endpoints.commit_reached_driver = true;
        backward.accept_retained_candidate = &reached_suffix;
    }
    const bool short_in_corridor = pass == PlacedTakeoffArrivalPass::short_in_corridor;
    const size_t phase_limit = short_in_corridor ? full_search_states_per_hop : full_suffix_states;
    const size_t work_limit = std::min(remaining, phase_limit);
    const size_t suffix_hops = short_in_corridor ? 3 : full_suffix_hops;
    size_t work_left = work_limit;
    backward.moving_work_left = &work_left;
    const size_t default_ingress_states = full_corridor ? full_search_states_per_hop : fixed_trace_budget / 4;
    backward.max_expansions = std::min(work_limit, ingress_states ? ingress_states : default_ingress_states);
    auto route = backward.visitBackward(target, available_pins, closest->first.first->coord, index,
        nullptr, nullptr, reserved, nullptr, suffix_hops);
    remaining -= work_limit - work_left;
    if (!route.success || !route.completed_from_anchor || route.fragments.empty() || route.anchor_id >= takeoffs.size())
        return {};
    if (!append_takeoff(route, route.anchor_id))
        return {};
    return route;
}

// Resolve a same-Crossbar output LOCAL, including outputs that have only local connections.
// Called by groundLocalTrunk() and visitMovingConnectionImpl().
static NodeMask localTrunkOutputNodes(const Tile &crossbar, const Tile &resource,
    const rtl::Inst &driver, const std::string &port, int position)
{
    if (!crossbar.cb_type || !resource.tile_type || !driver.cell_ref.peer || position < 0)
        return {};
    const auto &type = driver.cell_ref.peer->type;
    const auto outputs = resource.getPinNodesForRouteType(type, port, position,
        TILE_PIN_OUTPUT, crossbar.cb_type->name, crossbar.coord - resource.coord);
    return outputs == NodeMask{} && resource.tile_type->pin_map.endpoint_route_refs.empty()
        ? resource.getOutputPinNodes(type, port, position) : outputs;
}

// Validate the owners and atomically publish a held connection with all replacements proved.
// Called by replaceHeldLocalLanding() and try_held_cut().
static bool commitHeldRouteReplacement(RouteDesign &router, const RouteDesign::RouteTask &task,
    std::vector<Wire> &candidate, const std::vector<RouteCutNode> &cuts)
{
    if (cuts.empty() || !canPreemptDuringFocusedMove(router.moving_stage,
            router.moving_focus_inst != nullptr, router.moving_trunks_stage))
        return false;
    const auto victims = findNetRouteCutVictims(cuts);
    if (victims.empty() || std::ranges::any_of(victims, [&](const NetRouteRef &victim)
        {
            auto &net = *victim.net;
            const auto &binding = net.routes[victim.binding_index];
            return net.distributed_source || !net.routeCanBePreempted() ||
                !binding.from || !binding.to || binding.route_name.empty() ||
                preemptionOwnerIsCurrentTree(&net == task.net, sourceRouteKey(task.from, task.from_port),
                                             sourceRouteKey(binding.from, binding.from_port)) ||
                preemptionOwnerIsProtected(&router, net, binding) ||
                !canPreemptMovingRoute(router.moving_stage,
                    movingInstIsFinished(router.move_finished_insts, binding.from) ||
                    movingInstIsFinished(router.move_finished_insts, binding.to)) ||
                !canPreemptNetRouteFromNodes(net, victim.binding_index, cuts);
        }))
        return false;

    return commitPreparedRouteWithPreemption(candidate, cuts, [&]
        { return router.replacePreemptedRoutes(task, cuts, candidate); });
}

// Find the occupied JOINTs that can reach a held input through otherwise available local arcs.
// Called by try_held_landing_joint() before proving an occupied Landing.
static NodeMask occupiedHeldLandingJoints(Tile &tile, const NodeMask &pins,
    const NodeMask &reserved, const BackwardTakeoffCancel &stop)
{
    NodeMask candidates, seen_locals, seen_joints;
    const auto blocked_locals = blockedTransitLocals(tile);
    // Stop each chain at its first busy JOINT, keeping the others available.
    // Called by visitAllLocalNodes() for each predecessor of a held pin.
    const auto visit = [&](CBNodeNameType kind, int node)
    {
        if (stop() || !routeSearchHasStackRoom())
            return SearchStep::done;
        if (kind == CB_NODE_JOINT)
        {
            if (reserved.testBit(node) || seen_joints.testBit(node))
                return SearchStep::stop;
            seen_joints.setBit(node);
            if (tile.cb.joint_busy.nodes.testBit(node))
            {
                candidates.setBit(node);
                return SearchStep::stop;
            }
        }
        else if (kind == CB_NODE_LOCAL)
        {
            if (seen_locals.testBit(node) ||
                (!pins.testBit(node) && blocked_locals.testBit(node)))
                return SearchStep::stop;
            seen_locals.setBit(node);
        }
        else
            return SearchStep::stop;
        return SearchStep::expand;
    };
    pins.for_each_set_bit([&](int pin)
    {
        return visitAllLocalNodes(*tile.cb_type, LocalSearchDirection::input, CB_NODE_LOCAL, pin, visit);
    });
    return candidates;
}

// Reconnect held LOCAL endpoints after proving replacements for the occupied JOINTs on their exact path.
// Called by visitMovingConnectionImpl() when a held sink shares the driver's Crossbar.
static bool replaceHeldLocalLanding(RouteDesign &router, const RouteDesign::RouteTask &task,
    Tile &tile, int source, const NodeMask &pins, std::vector<Wire> &path)
{
    const auto reserved_joints = packedInputJointReservations(tile, task.to, task.to_port);
    const auto blocked_locals = blockedTransitLocals(tile);
    // Find a typed local path while allowing unreserved JOINTs with replaceable owners.
    // Called by findLocalInputPath() for each reachable LOCAL or JOINT.
    const auto path_nodes = findLocalInputPath(tile, CB_NODE_LOCAL, NodeMask{0, 1} << source, pins,
        [&](const LocalEndpointNode &node)
        {
            return node.type == CB_NODE_JOINT ? !reserved_joints.testBit(node.value)
                : pins.testBit(node.value) || !blocked_locals.testBit(node.value);
        });
    if (path_nodes.size() < 2)
        return false;

    std::vector<RouteCutNode> cuts;
    std::vector<Wire> candidate;
    for (size_t index = 1; index < path_nodes.size(); ++index)
    {
        const auto [from_type, from] = path_nodes[index - 1];
        const auto [to_type, to] = path_nodes[index];
        if (to_type == CB_NODE_JOINT && tile.cb.joint_busy.nodes.testBit(to))
            cuts.push_back({tile.coord, to_type, to});
        auto &edge = candidate.emplace_back();
        edge.type = Wire::WIRE_ROUTE_EDGE;
        edge.from = edge.to = tile.coord;
        edge.from_node_type = from_type;
        edge.from_node = from;
        edge.to_node_type = to_type;
        edge.to_node = to;
    }
    candidate.front().local = source;
    prependSourceEndpoint(candidate, *task.from, task.from_port);
    auto &endpoint = candidate.emplace_back();
    endpoint.type = Wire::WIRE_TILE_PIN;
    endpoint.from = endpoint.to = tile.coord;
    endpoint.local = path_nodes.back().value;
    fillTilePinEndpoint(endpoint, *task.to, task.to_port, TILE_PIN_INPUT);
    if (!commitHeldRouteReplacement(router, task, candidate, cuts))
        return false;
    path = std::move(candidate);
    return true;
}

static bool probePlacedDriverLanding(RouteDesign &router, RouteDesign::RouteTask &task,
                                      size_t *occupied_only_work, RouteDesign::DriverPlacementSearch search =
                                          RouteDesign::DriverPlacementSearch::held_endpoints);

// Reconnect placed endpoints and check eligible occupied exits after a free branch limit.
// Called by visitMovingConnection(), visitMovingInputBeforeContinuation() and RouteDesign::sinkMoving().
static bool visitMovingConnectionImpl(RouteDesign &router, RouteDesign::RouteTask &task,
    bool allow_complete_victim, MovingForwardProbe forward_probe, bool *disconnected_placement,
    bool nearby_wider_only = false)
{
    if (!(router.moving_stage || router.moving_trunks_stage ||
          !router.moving_input_cells.empty()) ||
        !task.net || !task.from || !task.to || !task.from->tile.peer ||
        !task.to->tile.peer || router.routeStageSearchCancelled())
        return false;
    if (router.routeTaskIsComplete(task))
        return true;
    const bool retained_anchor_only =
        forward_probe == MovingForwardProbe::retained_anchor_only;

    // Direct Moving callers need the same focused transit-cut policy as the
    // placement wrapper. Never replace an existing recursive focus.
    struct FocusScope
    {
        rtl::Inst *&focus;
        rtl::Inst *saved;

        // Restore the previous Moving focus after the scoped operation.
        // Called on scope exit in visitMovingConnection().
        ~FocusScope()
        {
            focus = saved;
        }

    } focus_scope{router.moving_focus_inst, router.moving_focus_inst};

    if (router.moving_stage && !router.moving_focus_inst)
        router.moving_focus_inst = movingPlacementTarget(task.to);
    RouteStartNodes anchors;
    // A child move can grow the owner's wires or change the binding's storage slot.
    struct RetainedPrefix
    {
        rtl::Net *net = nullptr;
        uint64_t route_id = 0;
        size_t count = 0;

        // Resolve the retained branch in the live route tree after nested routing.
        // Called by gather_source_starts() and visitMovingConnectionImpl() before attaching the suffix.
        const std::vector<Wire> *storage() const
        {
            if (!net)
                return nullptr;
            const size_t index = net->findRouteBindingById(route_id);
            return index < net->routes.size() ? fpga::routeBindingStorage(net->routes[index]) : nullptr;
        }
    };

    std::vector<RetainedPrefix> prefixes;
    std::unordered_set<BackwardResolveKey, BackwardResolveKeyHash> retained_anchors;
    {
        const bool profile_anchors =
            routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name);
        const std::int64_t started = profile_anchors ? scalepnr::processCpuMicroseconds() : 0;
        MovingPrefixOwnerProofs owner_proofs;
        RouteSearchBudget::ProbeTimer binding_timer;
        // Add each usable branch point from one physically connected source binding before the deadline.
        // Called for the task Net and indexed sibling Nets by visitMovingConnection().
        // A loop is needed because each fragment names a separate Tile and typed anchor lease.
        auto append_route = [&](rtl::Net &net, rtl::NetRouteBinding &binding)
        {
            binding_timer.expired(nullptr);
            if (!samePhysicalSource(binding.from, binding.from_port, task.from,
                                    task.from_port))
                return;
            const auto *route = fpga::routeBindingStorage(binding);
            if (!route)
                return;
            const size_t connected = movingConnectedPrefixSize(binding, &owner_proofs);
            const auto route_id = net.routeId(&binding - net.routes.data());
            for (size_t count = 1; count <= connected; ++count)
            {
                const auto &wire = (*route)[count - 1];
                const int dst = movingBranchAnchorDst(wire);
                if (dst < 0)
                    continue;
                auto *tile = fpga::Device::current().getTile(wire.to.x, wire.to.y);
                if (!tile || !tile->cb_type ||
                    (wire.anchor_unrouted && tile->cb.dst_busy.nodes.testBit(dst)) ||
                    !retained_anchors.insert({wire.to.x, wire.to.y, dst}).second)
                    continue;
                anchors.emplace_back(tile, dst, fpga::CB_NODE_DST);
                prefixes.emplace_back(&net, route_id, count);
            }
        };

        // An incomplete task may retain a usable source prefix, never a detached
        // tail.
        for (auto &binding : task.net->routes)
            append_route(*task.net, binding);
        const auto seed_bindings =
            completeIndexedFanoutSeedBindings(router, *task.from, task.from_port);
        // The task Net's complete and partial bindings were already checked.
        for (const auto &source : seed_bindings)
            if (source.binding && source.net != task.net)
                append_route(*source.net, *source.binding);
        if (profile_anchors)
        {
            const auto &work = owner_proofs.registered_owners.work();
            const auto stopped = scalepnr::processCpuMicroseconds();
            std::cout << std::format(
                "MOVING_ANCHORS net=\"{}\" driver=({},{})/{} sink=({},{})/{} "
                "revision={} anchors={} process_cpu_ms={:.1f} owner_queries={} "
                "owner_tiles={} owner_bindings={} owner_fragments={}\n",
                task.net_name, task.from->coord.x, task.from->coord.y, task.from->pos,
                task.to->coord.x, task.to->coord.y, task.to->pos,
                fpga::routeMutationRevision(), anchors.size(),
                started == -1 || stopped == -1
                    ? -1.0 : (static_cast<double>(stopped) - started) / 1000.0,
                work.queries, work.tile_builds, work.binding_resolutions, work.fragment_visits);
        }
    }
    const bool held_input_placement =
        (forward_probe == MovingForwardProbe::before_endpoint_relocation ||
         forward_probe == MovingForwardProbe::after_placed_driver_probe) &&
        router.moving_input_cells.contains(movingPlacementTarget(task.to));
    const bool probe_held_input_trunk = !task.fanout && held_input_placement && anchors.empty() &&
        router.moving_trunks_stage && allow_complete_victim &&
        router.route_preemption_enabled && router.canCutRoutes();
    const bool placed_forward_tried =
        forward_probe == MovingForwardProbe::after_placed_driver_probe && anchors.empty();
    const bool probe_distant_input_backward = placed_forward_tried && held_input_placement &&
        router.moving_trunks_stage && !task.fanout &&
        !withinSearchWindow(task.from->tile->coord, task.to->tile->coord,
                            2 * fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
    // A Forward failure can leave a free backward Takeoff or an occupied Landing to prove.
    if (placed_forward_tried && !probe_held_input_trunk && !probe_distant_input_backward)
        return false;

    const bool held_fanout = task.fanout &&
        router.moving_input_cells.contains(movingPlacementTarget(task.to));
    const RouteReplacementBudget held_fanout_replacement_budget(
        held_fanout ? 2 * full_search_states_per_hop : 0);

    // A completed local-only sibling has no fabric branch point. Like a removed
    // seed, it must allow this task to establish the first physical takeoff.
    if (task.fanout && anchors.empty())
        task.fanout = false;
    const auto targets = routeTileCandidates(*task.to, task.to_port, false);
    rtl::Conn *input_driver = nullptr;
    for (auto &conn : task.to->conns)
        if (conn.port_ref.peer && conn.port_ref->type == rtl::Port::PORT_IN &&
            conn.port_ref->makeName() == task.to_port)
        {
            input_driver = conn.follow();
            break;
        }

    auto terminal_available = [&](Tile &tile, int pin)
    {
        if (tile.isPinNodeLeased(pin) || tile.cb.local_busy.nodes.testBit(pin))
            return false;
        // A free bit can still be reserved by another packed input's driver.
        // Initialize the placement index before inspecting an absent
        // reservation.
        const bool owned =
            fpga::inputLocalReservedByDriver(tile, pin, input_driver);
        if (!input_driver)
            fpga::packedInputJointReservations(tile);
        return owned || !tile.input_local_reservations.contains(pin);
    };

    auto pins_for = [&](Tile &tile)
    {
        return std::find(targets.begin(), targets.end(), &tile) != targets.end()
                   ? routeTileInputNodes(tile, *task.to, task.to_port)
                   : NodeMask{};
    };

    // An occupied/reserved terminal LOCAL cannot be preempted by Landing.
    // Match the ordinary walker: no available mapped input means no legal
    // completion at this placement, so do not enter the recursive trace.
    const bool io_endpoint = isIOBEndpoint(*task.to);
    const auto target = std::find_if(
        targets.begin(), targets.end(),
        [&](Tile *tile)
        {
            return tile && tile->cb_type &&
                   pins_for(*tile).for_each_set_bit(
                       [&](int pin)
                       {
                           return terminal_available(*tile, pin) &&
                                  (io_endpoint || fixedInputHasUsablePredecessor(*tile, pin, task));
                       });
        });
    if (target == targets.end())
    {
        router.rememberFailureDecision(std::format(
            "CONNECTION_REJECT reason=no_available_terminal net=\"{}\"",
            task.net_name));
        return false;
    }

    // Physical jumps land at the mapped Crossbar, which can be beside the placed resource.
    const Coord sink_aim = (*target)->coord;
    if (anchors.size() > 1)
    {
        using BranchStart = std::pair<RouteStartNodes::value_type, decltype(prefixes)::value_type>;
        std::vector<BranchStart> ranked;
        ranked.reserve(anchors.size());
        for (size_t i = 0; i < anchors.size(); ++i)
            ranked.emplace_back(anchors[i], prefixes[i]);
        std::ranges::stable_sort(ranked, {}, [&](const BranchStart &entry)
        {
            const auto &[start, prefix] = entry;
            return std::tuple{routeDistance(std::get<0>(start)->coord, sink_aim),
                              prefix.count};
        });
        for (size_t i = 0; i < ranked.size(); ++i)
            std::tie(anchors[i], prefixes[i]) = ranked[i];
    }

    auto endpoint = [&](Tile &tile, int pin)
    {
        Wire wire;
        wire.type = Wire::WIRE_TILE_PIN;
        wire.from = wire.to = tile.coord;
        wire.local = pin;
        fillTilePinEndpoint(wire, *task.to, task.to_port,
                               fpga::TILE_PIN_INPUT);
        return wire;
    };

    size_t terminal_probes = 0, docking_calls = 0, forward_join = 0,
           backward_join = 0, typed_landing = 0;
    const bool trace_landing = routeDebugMatches("SCALEPNR_DEBUG_FORWARD_NET", task.net_name);
    const auto &fabric = fpga::Device::current();
    const int radius = std::max(fabric.size_width, fabric.size_height);
    constexpr size_t landing_allowance = full_search_states_per_hop *
        fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
    size_t docking_expansions = landing_allowance;
    bool landing_budget_exhausted = false;
    LocalSearchDepth terminal_depth;
    bool projecting_cut = false;
    // Ground the reached DST to a mapped input in the same Crossbar, including typed arcs.
    // Called by Moving's direct anchor checks, first physical exits and forward DST probe.
    auto probe_terminal =
        [&](Tile &tile, int dst, bool owned, std::vector<Wire> &terminal)
    {
        return pins_for(tile).for_each_set_bit(
                [&](int pin)
                {
                    if (!terminal_available(tile, pin))
                        return false;
                    const auto reserved =
                        fpga::packedInputJointReservations(tile, task.to, task.to_port);
                    if (visitAllLocalPinPaths(*tile.cb_type, LocalSearchDirection::input,
                        pin, dst, reserved | tile.cb.joint_dst_deadend.nodes, [&](LocalPath entry)
                        {
                            if (!terminal_depth.allows((entry.joint >= 0) + (entry.joint2 >= 0)) ||
                                !canUseLocalInput(tile.cb, dst, pin, entry, owned))
                                return false;

                            Wire wire;
                            wire.from = wire.to = tile.coord;
                            wire.local = dst;
                            wire.jump = -1;
                            wire.joint = entry.joint;
                            wire.joint2 = entry.joint2;
                            wire.pos = owned ? ROUTE_POS_FORK : ROUTE_POS_TRANSIT;
                            wire.owns_dst = !owned;
                            terminal = {wire, endpoint(tile, pin)};
                            return true;
                        }))
                        return true;

                    terminal.clear();
                    if (retained_anchor_only || !canUseLocalInput(tile.cb, dst, pin, {}, owned))
                        return false;
                    const auto &backward_expansions = route_search_expansions[
                        static_cast<size_t>(RouteSearchEngine::backward_join)];
                    const auto before = backward_expansions.load(std::memory_order_relaxed);
                    const bool grounded = visitAllLocalEndpoints(
                        tile, pin, LocalSearchDirection::input, {CB_NODE_DST, dst},
                        [&](const LocalSearchNode &node)
                        {
                            switch (node.type)
                            {
                            case fpga::CB_NODE_DST:
                                return node.node == dst;
                            case fpga::CB_NODE_JOINT:
                                return !reserved.testBit(node.node) &&
                                       !tile.cb.joint_busy.nodes.testBit(node.node);
                            case fpga::CB_NODE_LOCAL:
                                return !tile.isPinNodeLeased(node.node) &&
                                       !tile.cb.local_busy.nodes.testBit(node.node) &&
                                       !inputLocalReserved(tile, node.node);
                            case fpga::CB_NODE_SRC:
                                return !tile.cb.src_busy.nodes.testBit(node.node);
                            default:
                                return false;
                            }
                        },
                        [&](const LocalNodePath &path)
                        {
                            RouteEndpoints::appendLocalEndpointEdges(path, LocalSearchDirection::input,
                                                             terminal);
                            terminal.push_back(endpoint(tile, pin));
                            return SearchStep::done;
                        }, terminal_depth, projecting_cut ? NodeMask{} : tile.cb.joint_dst_deadend.nodes);
                    typed_landing += backward_expansions.load(std::memory_order_relaxed) - before;
                    if (!grounded)
                        terminal.clear();
                    return !terminal.empty();
                });
    };

    // Bound Landing by the remaining connection and branch work, allowing only a direct return past a held driver.
    // Called by the nearby driver approach, the DST probe and the first Takeoff check in visitMovingConnection().
    // Each mapped target has its own physical input LOCALs and packed reservations.
    const auto ground_from = [&](Tile &tile, int node, bool owned,
                                 bool driver_local, std::vector<Wire> &terminal,
                                 size_t *short_work = nullptr, bool compact_pass = false,
                                 const Coord *forward_origin = nullptr,
                                 const Coord *held_driver = nullptr,
                                 size_t *branch_work = nullptr, int landing_span = 0)
    {
        ++terminal_probes;
        const int window = held_driver ? route_overshoot_tiles + 1
            : fpga::ROUTE_DIRECTION_SWITCH_DISTANCE * (short_work ? 2 : 1);
        // Each nearby Landing probe spends the connection's remaining
        // allowance. Direct terminal checks still run after it is exhausted.
        for (Tile *target : targets)
        {
            if (docking_expansions == 0 || (short_work && *short_work == 0) ||
                (branch_work && *branch_work == 0))
                break;
            if (!target || !target->cb_type ||
                !withinSearchWindow(tile.coord, target->coord, window) ||
                router.routeStageSearchCancelled())
                continue;
            if (held_driver &&
                (!withinSearchWindow(*held_driver, target->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE) ||
                 !jumpOvershootsTarget(*held_driver, tile.coord, target->coord)))
                continue;
            NodeMask pins;
            pins_for(*target).for_each_set_bit(
                [&](int pin)
                {
                    if (terminal_available(*target, pin))
                        pins.setBit(pin);
                    return false;
                });
            if (pins == NodeMask{})
                continue;
            const auto joints = fpga::packedInputJointReservations(
                *target, task.to, task.to_port);
            auto index = router.backwardResolveIndex(target->coord, radius);
            size_t approach_limit = short_work
                ? std::min({docking_expansions, *short_work, fixed_trace_budget})
                : std::min(docking_expansions, full_search_states_per_hop);
            if (branch_work)
                approach_limit = std::min(approach_limit, *branch_work);
            size_t approach_remaining = approach_limit;
            const int max_hops = held_driver ? 1 : short_work ? 2 : -1;
            // Search the exact suffix at the depth chosen by the placed trace.
            // Called by ground_from() for the bounded approach and its remaining-work retry.
            const auto request_landing = [&](int requested_depth)
            {
                return visitLanding({*target, pins, joints},
                    LandingAnchor{.tile = tile, .node = node, .source_local = driver_local},
                    {.max_depth = requested_depth, .radius = radius, .index = &index,
                        .expansions_left = &approach_remaining,
                        .compact_pass = compact_pass || held_driver,
                        .forward_origin = forward_origin});
            };
            const bool ordinary = max_hops < 0;
            const int first_depth = ordinary
                ? std::max(landing_span, static_cast<int>(fastSearchStep(tile.coord, target->coord)))
                : max_hops;
            auto docked = request_landing(first_depth);
            if (ordinary && !docked.success && approach_remaining && !router.routeStageSearchCancelled())
            {
                auto fallback = request_landing(max_hops);
                fallback.forward_pop_count += docked.forward_pop_count;
                fallback.backward_pop_count += docked.backward_pop_count;
                docked = std::move(fallback);
            }
            const size_t used = approach_limit - approach_remaining;
            docking_expansions -= used;
            if (branch_work)
                *branch_work -= used;
            if (trace_landing)
                std::cout << std::format(
                    "MOVING_LANDING from=({},{})/{} sink=({},{}) allowance={} used={} "
                    "connection_work_left={} forward_bounds={} connected={}\n",
                    tile.coord.x, tile.coord.y, node, target->coord.x, target->coord.y,
                    approach_limit, used, docking_expansions, forward_origin != nullptr, docked.success);
            if (short_work)
            {
                *short_work -= used;
                if (auto *diagnostic = RouteCongestionTrace::current)
                    diagnostic->stream() << std::format(
                        "SHORT_TAKEOFF_LANDING anchor=({},{})/{} sink=({},{}) expanded={} connected={}\n",
                        tile.coord.x, tile.coord.y, node, target->coord.x, target->coord.y,
                        used, docked.success);
            }
            ++docking_calls;
            forward_join += docked.forward_pop_count;
            backward_join += docked.backward_pop_count;
            if (!docked.success || docked.fragments.empty())
                continue;
            auto &first = docked.fragments.front();
            if (!driver_local && first.type == Wire::WIRE_CROSSBAR &&
                first.from == tile.coord && first.local == node)
            {
                first.pos = owned ? ROUTE_POS_FORK : ROUTE_POS_TRANSIT;
                first.owns_dst = !owned;
            }

            auto &last = docked.fragments.back();
            if (last.type != Wire::WIRE_TILE_PIN || !pins.testBit(last.local))
                continue;
            last = endpoint(*target, last.local);
            terminal = std::move(docked.fragments);
            return true;
        }

        return false;
    };

    // Ground this arrival to an input mapped to the same Crossbar.
    // Called by the forward trace and Takeoff checks in visitMovingConnection().
    auto probe = [&](Tile &tile, int dst, bool owned, std::vector<Wire> &terminal)
    {
        ++terminal_probes;
        return probe_terminal(tile, dst, owned, terminal);
    };

    // Check exact reverse Landing and stop the forward root when its branch allowance runs out.
    // Called by the placed forward trace and the continuation after an occupied Takeoff.
    const auto reverse_on_approach = [&](Tile &tile, fpga::CBNodeNameType type, int node,
                                         std::vector<Wire> &path, bool compact_pass = false,
                                         const Coord *forward_origin = nullptr,
                                         size_t *branch_work = nullptr, int landing_span = 0)
    {
        using Result = RouteEndpoints::ApproachResult;
        const bool driver_local = type == fpga::CB_NODE_LOCAL && path.empty();
        if (!driver_local && type != fpga::CB_NODE_DST)
            return Result::continue_trace;
        const auto within_approach = [&](const Tile *target)
        {
            return target && target->cb_type &&
                   withinSearchWindow(tile.coord, target->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        };
        if (!std::ranges::any_of(targets, within_approach))
            return Result::continue_trace;

        std::vector<Wire> terminal;
        const bool owns_arrival = !driver_local && tile.cb.dst_busy.nodes.testBit(node);
        if (driver_local && !docking_expansions)
            return Result::continue_trace;
        if (!ground_from(tile, node, owns_arrival, driver_local, terminal,
                         nullptr, compact_pass, forward_origin, nullptr, branch_work, landing_span))
        {
            if (!docking_expansions)
            {
                landing_budget_exhausted = true;
                return Result::budget_exhausted;
            }
            if (branch_work && !*branch_work)
                return Result::anchor_budget_exhausted;
            return driver_local || !std::ranges::all_of(targets, within_approach)
                ? Result::continue_trace : Result::failed;
        }
        path.insert(path.end(), std::make_move_iterator(terminal.begin()),
                    std::make_move_iterator(terminal.end()));
        return Result::connected;
    };

    // Finish a placed Moving input from a reached LOCAL on its Crossbar.
    // Called by landing_detail::appendReachedLanding() during the forward trace.
    auto local_probe = [&](Tile &tile, int local, std::vector<Wire> &terminal)
    {
        const auto pins = pins_for(tile);
        if (pins == NodeMask{})
            return false;
        const auto reserved = fpga::packedInputJointReservations(tile, task.to, task.to_port);
        return visitAllMaskedSearchNodes(*tile.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
        {
            if (!terminal_available(tile, pin) ||
                !appendLocalLanding(tile, local, pin, reserved, terminal))
                return false;
            terminal.push_back(endpoint(tile, pin));
            return true;
        });
    };

    // Selected per-connection summaries survive history eviction without
    // node-level logs.
    auto connection_event = [&](std::string event)
    {
        if (routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
            std::cout << event << '\n';
        router.rememberFailureDecision(std::move(event));
    };

    RouteSearchBudget::NodeProbeTimer trace_timer;
    // Poll the connection deadline across successive endpoint probes in this trace.
    // Called by visitMovingConnectionImpl() and its nested Landing and Takeoff searches.
    // Leave search work for endpoint relocation or the parent's next placement.
    const std::function<bool()> stop_trace = [&]
    {
        return router.route_stage_failed || InputRepairBudget::stopped() ||
               (trace_timer.due() && router.routeStageSearchCancelled());
    };
    const bool protected_endpoint = forward_probe == MovingForwardProbe::protected_endpoint;
    const bool has_relocation_fallback =
        (router.moving_trunks_stage && !isIOBEndpoint(*task.from)) ||
        (forward_probe != MovingForwardProbe::normal && !protected_endpoint);
    const bool moving_fanout = task.fanout &&
        router.route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX;
    const bool relocating_fanout = moving_fanout && has_relocation_fallback && !protected_endpoint;
    const bool reconnecting_moved_output = relocating_fanout &&
        router.moving_input_cells.contains(movingSourcePlacementOwner(task.from));
    const size_t forward_expansion_limit = has_relocation_fallback || protected_endpoint
        ? moving_trace_budget : 0;
    size_t forward_expansions_left = forward_expansion_limit;
    // Charge every placed trace phase against the same connection's forward allowance.
    // Called after immediate, deep and occupied Takeoff traces in visitMovingConnection().
    const auto charge_forward_work = [&](size_t expanded)
    {
        forward_expansions_left -= std::min(forward_expansions_left, expanded);
    };

    // Check whether every start lies beyond the short placement corridor.
    // Called by trace() and try_takeoff() when the connection can relocate a sink.
    // Each retained start has a different Crossbar coordinate.
    const auto all_starts_remote = [&](const RouteStartNodes &starts)
    {
        return !starts.empty() && std::ranges::none_of(starts, [&](const auto &start)
        {
            return withinSearchWindow(std::get<0>(start)->coord, sink_aim,
                                      2 * fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        });
    };

    using OccupiedJump = std::tuple<Tile *, int, Tile *, int>;
    std::vector<OccupiedJump> occupied_jumps;
    absl::flat_hash_set<OccupiedJump> seen_jumps;
    // Keep each paired lease seen by the ordinary driver trace once, in search order.
    // Called by TraceRouteForward::visitAllFastForward() while the endpoints are held.
    const auto record_blocked_jump = [&](Tile &from, int src, Tile &to, int dst)
    {
        if (occupied_jumps.size() < initial_moving_placement_states &&
            seen_jumps.emplace(&from, src, &to, dst).second)
            occupied_jumps.emplace_back(&from, src, &to, dst);
    };
    const TraceRouteForward::BlockedJump remember_jump = record_blocked_jump;
    // Probe the first JUMPs before reserving Landing work for competing Takeoffs.
    // Called for the retained tree, the driver Takeoff and post-cut retries in visitMovingConnection().
    auto trace = [&](const char *phase, const RouteStartNodes &starts,
                     const auto &start_prefixes, bool immediate_only = false,
                     TraceRouteForward traced = {}, size_t hop_limit = fixed_trace_budget, bool held_driver_trace = false)
    {
        terminal_probes = docking_calls = forward_join = backward_join = typed_landing =
            0;
        const auto started = scalepnr::ElapsedClock::now();
        connection_event(std::format(
            "CONNECTION_BEGIN phase={} net=\"{}\" anchors={} "
            "allow_complete_victim={} "
            "preemption_enabled={}",
            phase, task.net_name, starts.size(), allow_complete_victim,
            router.route_preemption_enabled));
        // Explicit net tracing retains decisions; coarse progress must not
        // build per-node owner tables or silently enable full traversal
        // diagnostics.
        const bool detailed =
            routeDebugMatches("SCALEPNR_DEBUG_FANOUT_NET", task.net_name) ||
            routeDebugMatches("SCALEPNR_DEBUG_ROUTE_NET", task.net_name) ||
            routeDebugMatches("SCALEPNR_DEBUG_FORWARD_NET", task.net_name);
        RouteEndpoints docking{probe, local_probe};
        docking.sink_depth = &terminal_depth;
        docking.search_cancel = &stop_trace;
        docking.terminal_tiles = targets;
        docking.sink_probe_mode = RouteEndpoints::SinkProbeMode::mapped_landing;
        size_t nearby_limit = traced.max_expansions;
        if (forward_expansion_limit)
        {
            // Keep the documented immediate driver probe after a spent retained allowance.
            nearby_limit = immediate_only && !forward_expansions_left
                ? fixed_trace_budget : forward_expansions_left;
        }
        const auto prefix_size = [&](size_t index) { return start_prefixes[index].count; };
        const bool first_probe = traced.expansions_used == 0;
        const bool top_level_trunk = !task.fanout &&
            router.route_progress_stage == MOVING_TRUNKS_STAGE_INDEX &&
            (!router.active_route_request || !router.active_route_request->previous);
        const bool starts_at_driver_outputs = !starts.empty() && std::ranges::all_of(starts,
            [](const auto &start) { return std::get<2>(start) == fpga::CB_NODE_LOCAL; });
        const bool share_branch_landing = !starts_at_driver_outputs && starts.size() > 1;
        size_t branch_landing_work = docking_expansions;
        TakeoffLandingBudget takeoff_landing;
        int landing_span = 0;
        const Coord *forward_origin = nullptr;
        // Remember each Forward start and give its Landing a share of the remaining work.
        // Called by visitForwardToPlacement() before starting each anchor.
        const auto prepare_anchor = [&](size_t index, size_t allowance)
        {
            forward_origin = &std::get<0>(starts[index])->coord;
            if (share_branch_landing)
                branch_landing_work = docking_expansions / (starts.size() - index);
            if (has_relocation_fallback && !protected_endpoint && !starts_at_driver_outputs &&
                !withinSearchWindow(*forward_origin, sink_aim,
                                    2 * fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
                return std::min(allowance, initial_moving_placement_states);
            return allowance;
        };
        // Keep the Forward start's bounds and charge Landing to the active branch or Takeoff.
        // Called by TraceRouteForward::finishApproach() during the deeper placed trace.
        docking.approach = [&](Tile &tile, CBNodeNameType type, int node, std::vector<Wire> &path)
        {
            using Result = RouteEndpoints::ApproachResult;
            auto *work = share_branch_landing ? &branch_landing_work : takeoff_landing.remaining;
            const auto result = reverse_on_approach(tile, type, node, path, false, forward_origin, work, landing_span);
            if (takeoff_landing.remaining && result == Result::anchor_budget_exhausted)
                return Result::failed;
            return result;
        };
        const bool single_driver_takeoff = starts.size() == 1 && starts_at_driver_outputs;
        const bool placed_takeoff = has_relocation_fallback && !protected_endpoint && single_driver_takeoff;
        const bool remote_relocatable_start = has_relocation_fallback && !protected_endpoint &&
            (single_driver_takeoff || !starts_at_driver_outputs) && all_starts_remote(starts);
        const bool short_trunk_takeoff = placed_takeoff && top_level_trunk &&
            withinSearchWindow(std::get<0>(starts.front())->coord, sink_aim,
                               fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        const Coord *held_driver = protected_endpoint && single_driver_takeoff &&
            withinSearchWindow(std::get<0>(starts.front())->coord, sink_aim,
                               fpga::ROUTE_DIRECTION_SWITCH_DISTANCE)
            ? &std::get<0>(starts.front())->coord : nullptr;
        size_t short_work = short_trunk_takeoff || held_driver ? full_search_states_per_hop : 0;
        // Try a bounded Forward continuation when a long arrival can leave through a LOCAL.
        // Called by the immediate first-Takeoff probe after compact Landing fails.
        const auto trace_local_bridge = [&](Tile &tile, int dst, std::vector<Wire> &terminal)
        {
            const size_t limit = std::min({short_work, docking_expansions,
                                           forward_expansions_left, fixed_trace_budget});
            if (!limit || (tile.cb_type->dst_local.get(dst).nodes &
                           ~blockedTransitLocals(tile)) == NodeMask{})
                return false;
            RouteEndpoints landing{probe_terminal, local_probe};
            landing.sink_depth = &terminal_depth;
            landing.search_cancel = &stop_trace;
            landing.terminal_tiles = targets;
            landing.require_mapped_last_anchor = true;
            landing.sink_probe_mode = RouteEndpoints::SinkProbeMode::nested;
            // Keep the short continuation within ten Tiles of the mapped sink.
            // Called by TraceRouteForward::finishApproach() during the typed continuation.
            landing.approach = [&](Tile &arrival, CBNodeNameType, int, std::vector<Wire> &)
            {
                using Result = RouteEndpoints::ApproachResult;
                return withinSearchWindow(arrival.coord, sink_aim,
                           2 * fpga::ROUTE_DIRECTION_SWITCH_DISTANCE)
                    ? Result::continue_trace : Result::failed;
            };
            TraceRouteForward suffix;
            suffix.docking = &landing;
            suffix.engine = RouteSearchEngine::moving_destination;
            suffix.max_expansions = limit;
            suffix.max_hops = 2;
            suffix.root_exclusions = tile.cb_type->dst_src.get(dst).nodes;
            RouteDiagnostic probe_diagnostic;
            if (auto *capture = RouteCongestionTrace::current)
            {
                probe_diagnostic.decisions = &capture->stream();
                suffix.diagnostic = &probe_diagnostic;
            }
            const bool connected = suffix.visitForward(&tile, CB_NODE_DST, dst, sink_aim, 1, true);
            short_work -= suffix.expansions_used;
            docking_expansions -= suffix.expansions_used;
            charge_forward_work(suffix.expansions_used);
            if (auto *diagnostic = RouteCongestionTrace::current)
                diagnostic->stream() << std::format(
                    "SHORT_TAKEOFF_LOCAL_BRIDGE anchor=({},{})/{} expanded={} connected={}\n",
                    tile.coord.x, tile.coord.y, dst, suffix.expanded, connected);
            if (connected)
            {
                // The enclosing Takeoff already supplies this typed arc's incoming DST.
                suffix.fragments.front().owns_from = false;
                terminal = std::move(suffix.fragments);
            }
            return connected;
        };
        bool takeoff_in_range = false;
        // Check whether a first JUMP reaches Landing and try direct or short connections.
        // Called by TraceRouteForward::visitAllFastForward() during the immediate Takeoff scan.
        RouteEndpoints nearby{[&](Tile &tile, int dst, bool owned, std::vector<Wire> &terminal)
        {
            ++terminal_probes;
            takeoff_in_range |= withinSearchWindow(tile.coord, sink_aim, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
            if (probe_terminal(tile, dst, owned, terminal))
                return true;
            if (!short_work)
                return false;
            if (held_driver)
                return ground_from(tile, dst, owned, false, terminal, &short_work,
                                   false, nullptr, held_driver);
            constexpr int window = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
            return !withinSearchWindow(tile.coord, sink_aim, window) &&
                   withinSearchWindow(tile.coord, sink_aim, 2 * window) &&
                   (ground_from(tile, dst, owned, false, terminal, &short_work) ||
                    trace_local_bridge(tile, dst, terminal));
        }, local_probe};
        nearby.search_cancel = &stop_trace;
        nearby.terminal_tiles = targets;
        nearby.sink_probe_mode = RouteEndpoints::SinkProbeMode::nested;
        nearby.allow_long_takeoff = short_trunk_takeoff || held_driver;
        // One-JUMP retained probes can finish only on a mapped input Crossbar.
        nearby.require_mapped_last_anchor = !starts_at_driver_outputs && !nearby.allow_long_takeoff;
        // A retained anchor may already have Landing. Check all such
        // anchors before any one of them starts consuming the search allowance.
        if (first_probe && (starts.size() > 1 || retained_anchor_only))
            for (size_t i = 0; i < starts.size(); ++i)
            {
                const auto [tile, node, type] = starts[i];
                if (type != fpga::CB_NODE_DST ||
                    std::ranges::find(targets, tile) == targets.end())
                    continue;
                if (stop_trace())
                {
                    traced.cancelled = true;
                    break;
                }
                if (visitLanding({nearby, traced.fragments},
                                 LandingArrival{.tile = *tile, .type = type, .node = node,
                                                .root_dst = tile->cb.dst_busy.nodes.testBit(node)}))
                {
                    traced.anchor = i;
                    traced.success = true;
                    break;
                }
            }
        if (!retained_anchor_only && first_probe && !traced.success &&
            !traced.cancelled && !starts.empty() && nearby_limit)
        {
            // Check the first physical exits before following any detour.
            // This also covers several exits from one mapped driver LOCAL.
            traced = visitForwardToPlacement(starts, nearby, nearby_limit,
                nullptr, {}, sink_aim, nullptr, nullptr, prefix_size,
                RouteSearchEngine::moving_destination, 1, forward_expansion_limit != 0);
            charge_forward_work(traced.expansions_used);
        }
        if (!traced.success && !traced.cancelled && !immediate_only)
        {
            size_t remaining = forward_expansion_limit
                ? forward_expansions_left : traced.max_expansions;
            const bool share_driver_landing = starts_at_driver_outputs &&
                (has_relocation_fallback || protected_endpoint);
            const bool bounded_driver_takeoff = share_driver_landing ||
                (starts_at_driver_outputs && (router.moving_trunks_stage || moving_fanout));
            if (remote_relocatable_start || (share_driver_landing && !protected_endpoint))
                remaining = std::min(remaining, initial_moving_placement_states);
            if (remaining == 0)
            {
                traced.cancelled = traced.budget_exhausted = true;
            }
            else
            {
                const bool bounded_retained_branch = !starts_at_driver_outputs;
                size_t first_jump_work = bounded_driver_takeoff || bounded_retained_branch || relocating_fanout
                    ? full_search_states_per_hop : 0;
                if (remote_relocatable_start)
                {
                    // Use the shallow scan's starts and arrivals to divide work before relocating.
                    // Divide the placed proof's work so early exits leave room for the others.
                    first_jump_work = std::clamp(
                        remaining / std::max<size_t>(1, traced.expansions_used),
                        size_t{1}, full_search_states_per_hop);
                }
                if (share_driver_landing)
                {
                    // Bound both directions of a distant placed probe before endpoint relocation.
                    if (remote_relocatable_start)
                        docking_expansions = std::min(docking_expansions, initial_moving_placement_states);
                    // If every first JUMP stops short of Landing, dividing by their
                    // count can starve the only branch that later reaches the sink.
                    const bool distant_trunk = top_level_trunk && remote_relocatable_start &&
                        targets.size() == 1 && first_probe && !takeoff_in_range;
                    // A distant branch can enter close to the sink but still need to
                    // leave and return across the approach square before reaching its LOCAL.
                    if (distant_trunk)
                        landing_span = 2 * fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
                    const size_t anchors = !distant_trunk && traced.expanded > starts.size()
                        ? traced.expanded - starts.size() : 1;
                    takeoff_landing.per_anchor = std::max<size_t>(1, docking_expansions / anchors);
                }
                auto deeper = visitForwardToPlacement(
                    starts, docking, remaining,
                    RouteCongestionTrace::current
                        ? &RouteCongestionTrace::current->stream()
                    : detailed ? &std::cout
                               : nullptr,
                    {}, sink_aim,
                    routeDebugMatches("SCALEPNR_AUDIT_FORWARD_NET", task.net_name)
                        ? &std::cout
                        : nullptr,
                    nullptr, prefix_size,
                    RouteSearchEngine::moving_destination, hop_limit, forward_expansion_limit != 0,
                    first_jump_work, prepare_anchor,
                    takeoff_landing.per_anchor ? &takeoff_landing : nullptr, false,
                    held_driver_trace && allow_complete_victim && router.route_preemption_enabled &&
                        router.canCutRoutes() ? &remember_jump : nullptr, held_driver_trace);
                charge_forward_work(deeper.expansions_used);
                deeper.expanded += traced.expanded;
                deeper.edge_checks += traced.edge_checks;
                deeper.failed_states += traced.failed_states;
                deeper.failure_cache_hits += traced.failure_cache_hits;
                deeper.snapshot_lookup_checks += traced.snapshot_lookup_checks;
                traced = std::move(deeper);
            }
        }
        connection_event(std::format(
            "CONNECTION_END phase={} net=\"{}\" elapsed_ms={} anchors={} "
            "expanded={} edge_checks={} forward_work_used={} forward_work_left={} "
            "terminal_probes={} docking_calls={} forward_join={} "
            "backward_join={} typed_landing={} docking_left={} fragments={} "
            "failed_states={} failure_cache_hits={} success={} cancelled={} budget_exhausted={} "
            "accepted_anchor={} snapshot_lookups={}",
            phase, task.net_name,
            std::chrono::duration_cast<std::chrono::milliseconds>(
                scalepnr::ElapsedClock::now() - started)
                .count(),
            starts.size(), traced.expanded, traced.edge_checks, traced.expansions_used,
            forward_expansions_left,
            terminal_probes, docking_calls, forward_join, backward_join, typed_landing,
            docking_expansions,
            traced.fragments.size(), traced.failed_states,
            traced.failure_cache_hits, traced.success, traced.cancelled, traced.budget_exhausted,
            traced.success ? static_cast<long long>(traced.anchor) : -1,
            traced.snapshot_lookup_checks));
        if (detailed || envFlagEnabled("SCALEPNR_ROUTE_MOVE_DETAIL"))
            PNR_LOG1("ROUT",
                     "Moving connection trace: net='{}', anchors={}, "
                     "expanded={}, success={}, cancelled={}",
                     task.net_name, starts.size(), traced.expanded,
                     traced.success, traced.cancelled);
        return traced;
    };

    bool suffix_leased = false;
    std::optional<std::uint64_t> local_landing_revision;
    absl::flat_hash_map<const Tile *, NodeMask> takeoff_suffix_arrivals;
    const Tile *checked_takeoff_source = nullptr;
    std::uint64_t takeoff_suffix_revision = 0;
    // Use the exhausted Landing component while its leases are current.
    // Called before scanning occupied Takeoffs from retained branches or driver LOCALs.
    const auto needs_direct_takeoff = [&]
    {
        return local_landing_revision == fpga::routeMutationRevision();
    };

    RouteDesign::TakeoffMoveAttempts takeoff_moves;
    // Prove the suffix before cutting an occupied Takeoff, screening held branches by known arrivals.
    // Called by visitMovingConnectionImpl() for retained branches and mapped driver LOCALs.
    auto try_takeoff = [&](const RouteStartNodes &starts, TraceRouteForward &result,
                           bool direct_probe, bool wider_corridor = false, bool screened_branch = false)
    {
        if (!router.route_preemption_enabled || !router.canCutRoutes() ||
            (forward_expansion_limit && !forward_expansions_left))
            return false;
        // Detect a spent transit allowance while keeping Moving Trunks' local Const proof available.
        // Called before the occupied Takeoff scan and before trying each exact anchor.
        const auto replacement_unavailable = [&]
        {
            return RouteReplacementBudget::exhausted() &&
                   !(router.moving_trunks_stage && allow_complete_victim);
        };
        if (replacement_unavailable())
        {
            if (!starts.empty())
                connection_event(std::format(
                    "CONNECTION_LIMIT phase=occupied_takeoff reason=replacement_exhausted net=\"{}\"",
                    task.net_name));
            return false;
        }
        const RouteTaskTiming timing("occupied Takeoff", task.net_name);
        const bool direct_landing_only = direct_probe || (!wider_corridor && needs_direct_takeoff());
        if (!direct_probe && direct_landing_only && !starts.empty())
            connection_event(std::format(
                "CONNECTION_LIMIT phase=occupied_takeoff reason=local_landing_component net=\"{}\"",
                task.net_name));
        RouteEndpoints docking{probe, local_probe};
        docking.sink_depth = &terminal_depth;
        docking.search_cancel = &stop_trace;
        docking.terminal_tiles = targets;
        docking.sink_probe_mode = RouteEndpoints::SinkProbeMode::mapped_landing;
        TraceRouteForward suffix;
        suffix.docking = &docking;
        suffix.engine = RouteSearchEngine::moving_destination;
        suffix.max_hops = fixed_trace_budget;
        if (wider_corridor)
            suffix.overshoot.tiles = held_route_overshoot_tiles;
        size_t work_limit = forward_expansion_limit ? forward_expansions_left : suffix.max_expansions;
        if (wider_corridor || (reconnecting_moved_output && !direct_landing_only && all_starts_remote(starts)))
            work_limit = std::min(work_limit, initial_moving_placement_states);
        size_t work_used = 0;
        size_t disconnected_arrivals = 0;
        for (bool short_probe : {true, false})
        {
            if (short_probe && (direct_landing_only || wider_corridor))
                continue;
            for (size_t anchor = 0; anchor < starts.size(); ++anchor)
            {
                if (work_used >= work_limit || replacement_unavailable() ||
                    (suffix.cancelled && !suffix.budget_exhausted))
                    break;
                const auto [tile, node, type] = starts[anchor];
                if (type == fpga::CB_NODE_DST && !router.fanout_preemption_enabled)
                    continue;
                // Use the ordinary reverse Landing in its own corridor and trace wider suffixes forward.
                // Called by TraceRouteForward as an ordinary Takeoff approaches the sink.
                if (!wider_corridor)
                    docking.approach = [&reverse_on_approach, short_probe, origin = tile->coord](
                        Tile &reached, fpga::CBNodeNameType kind, int entry, std::vector<Wire> &path)
                    {
                        return reverse_on_approach(reached, kind, entry, path, short_probe, &origin);
                    };
                if (!pnr::visitTakeoff(pnr::TakeoffJump{
                    {tile, type, node}, sink_aim, stop_trace,
                        [&](const Wire &takeoff, Tile &anchor)
                        {
                            const bool needs_terminal_anchor = direct_landing_only ||
                                (!wider_corridor && tile->cb.src_deadend.nodes.testBit(takeoff.jump));
                            if (work_used >= work_limit || replacement_unavailable() ||
                                (suffix.cancelled && !suffix.budget_exhausted) ||
                                (needs_terminal_anchor &&
                                 std::ranges::find(targets, &anchor) == targets.end()))
                                return TakeoffDecision::skip;
                            if (!wider_corridor && !direct_landing_only &&
                                (screened_branch || (tile == checked_takeoff_source && type == CB_NODE_LOCAL)) &&
                                takeoff_suffix_revision == fpga::routeMutationRevision())
                            {
                                const auto found = takeoff_suffix_arrivals.find(&anchor);
                                if (found == takeoff_suffix_arrivals.end() ||
                                    !found->second.testBit(takeoff.dst))
                                {
                                    ++disconnected_arrivals;
                                    return TakeoffDecision::skip;
                                }
                            }
                            std::vector<fpga::RouteCutNode> released;
                            if (!RouteDesign::preemptTakeoff(&router, takeoff, task,
                                    allow_complete_victim, &released))
                                return TakeoffDecision::skip;
                            // Give each exact anchor a short probe, then at
                            // most one hop's allowance from the shared work.
                            const size_t remaining = work_limit - work_used;
                            suffix.max_expansions = std::min(
                                remaining, short_probe ? fixed_trace_budget
                                                       : full_search_states_per_hop);
                            const bool grounded = direct_landing_only
                                ? probe_terminal(anchor, takeoff.dst,
                                    anchor.cb.dst_busy.nodes.testBit(takeoff.dst), suffix.fragments)
                                : suffix.visitForward(&anchor, fpga::CB_NODE_DST, takeoff.dst,
                                             sink_aim, 1, false, 0, &takeoff.from);
                            if (!direct_landing_only)
                                work_used += suffix.expansions_used;
                            if (!grounded || suffix.fragments.empty())
                                return TakeoffDecision::skip;
                            auto &first = suffix.fragments.front();
                            if (first.type == Wire::WIRE_ROUTE_EDGE)
                                first.owns_from = false;
                            else
                            {
                                first.pos = ROUTE_POS_TRANSIT;
                                first.owns_dst = true;
                            }

                            suffix.fragments.insert(suffix.fragments.begin(), takeoff);
                            if (type == fpga::CB_NODE_LOCAL)
                                prependSourceEndpoint(suffix.fragments, *task.from, task.from_port);
                            return commitPreparedRouteWithPreemption(suffix.fragments, released,
                                [&] { return RouteDesign::preemptTakeoff(
                                    &router, takeoff, task, allow_complete_victim,
                                    nullptr, false, false, suffix.fragments, {}, nullptr, &takeoff_moves); })
                                ? TakeoffDecision::accept : TakeoffDecision::reject;
                        }}))
                    continue;
                result.anchor = anchor;
                result.success = true;
                result.fragments = std::move(suffix.fragments);
                suffix_leased = true;
                charge_forward_work(work_used);
                return true;
            }
        }

        charge_forward_work(work_used);
        if (disconnected_arrivals)
            connection_event(std::format(
                "CONNECTION_SKIP phase=occupied_takeoff reason=disconnected_arrival net=\"{}\" arrivals={}",
                task.net_name, disconnected_arrivals));
        if (suffix.cancelled && !suffix.budget_exhausted)
            result.cancelled = true;
        return false;
    };

    enum class LandingCutPass { all, short_routes, reverse_routes, paired_routes };
    const bool held_trunk_input = router.route_progress_stage == MOVING_TRUNKS_STAGE_INDEX &&
        allow_complete_victim && router.moving_input_cells.contains(movingPlacementTarget(task.to));
    const bool held_paired_landing = held_trunk_input || (moving_fanout && held_fanout);
    bool paired_landing_checked = false;
    // Prove retained routes through occupied Landing and reuse ineligible final-cut decisions.
    // Called from the shallow held Fanout probe and after a failed retained component or deep trace.
    const auto try_retained_landing_cut = [&](TraceRouteForward &result, size_t &caller_work,
                                                LandingCutPass pass = LandingCutPass::all)
    {
        if (!router.route_preemption_enabled || !router.fanout_preemption_enabled ||
            !router.canCutRoutes() || stop_trace() || caller_work == 0)
            return false;
        const RouteTaskTiming timing("occupied retained Landing", task.net_name);
        const size_t initial_landing_work = caller_work;

        RouteAnchorOffsets retained;
        for (size_t index = 0; index < anchors.size(); ++index)
        {
            const auto [tile, node, kind] = anchors[index];
            if (tile && kind == CB_NODE_DST && tile->cb.dst_busy.nodes.testBit(node))
                retained.emplace(std::pair{tile, node}, index);
        }
        if (retained.empty())
            return false;

        enum class LandingApproach { shared_arrival, direct_jump, relay_jump, reverse_paired, reverse_short, reverse_transit };
        struct LandingHop
        {
            Tile &from;
            int dst;
            int src;
            Tile &anchor;
            int arrival;
            const LandingHop *next;
        };

        // Record one directed numeric arc in the suffix.
        // Called for each transit arc and physical jump after a retained anchor is found.
        const auto add_edge = [](std::vector<Wire> &fragments, Tile &from,
                                 CBNodeNameType from_kind, int from_node,
                                 Tile &to, CBNodeNameType to_kind, int to_node)
        {
            auto &wire = fragments.emplace_back();
            wire.type = Wire::WIRE_ROUTE_EDGE;
            wire.from = from.coord;
            wire.to = to.coord;
            wire.from_node_type = from_kind;
            wire.from_node = from_node;
            wire.to_node_type = to_kind;
            wire.to_node = to_node;
        };

        RouteSearchBudget budget{"fastSearchRetainedPairedLanding", initial_landing_work};
        auto &landing_work = budget.states_left;
        // A held input or fixed recovery may reach the occupied final JUMP only from the retained tree.
        size_t paired_work_left = !paired_landing_checked &&
            (held_paired_landing || pass == LandingCutPass::paired_routes)
            ? full_search_states_per_hop / 2 : 0;
        for (auto *target : targets)
        {
            if (!target || !target->cb_type || !landing_work || stop_trace())
                continue;
            const auto reserved = fpga::packedInputJointReservations(*target, task.to, task.to_port);
            const auto incoming_dsts = incomingDstMaskForRouteTile(*target);
            auto index = router.backwardResolveIndex(target->coord, fpga::ROUTE_DIAGNOSTIC_RADIUS);
            const auto nearest = std::ranges::min_element(retained, {}, [&](const auto &anchor)
            { return routeDistance(anchor.first.first->coord, target->coord); });
            // Rule out a wider route only after exhausting the optimistic predecessor graph.
            // Called by the occupied Landing retry before spending work on complete paths.
            // The bounds cover every retained root and the walk follows the actual numeric arcs.
            const auto may_reach_retained = [&](int arrival, int allowance)
            {
                const size_t limit = std::min(landing_work / 2, full_search_states_per_hop);
                Coord minimum = target->coord, maximum = target->coord;
                for (const auto &[anchor, offset] : retained)
                {
                    const auto at = anchor.first->coord;
                    minimum.x = std::min(minimum.x, at.x);
                    minimum.y = std::min(minimum.y, at.y);
                    maximum.x = std::max(maximum.x, at.x);
                    maximum.y = std::max(maximum.y, at.y);
                }
                const Coord margin{allowance, allowance};
                const RoutePlacementBounds bounds{minimum - margin, maximum + margin};
                absl::flat_hash_set<std::tuple<Tile *, CBNodeNameType, int>> visited;
                // Ignore path-specific leases and visit each reachable numeric node once.
                // Called from the selected Landing DST and recursively for its predecessors.
                const auto walk = [&](const auto &self, Tile &tile, CBNodeNameType type, int node) -> bool
                {
                    // At a DST, continue from each eligible predecessor Tile.
                    // Called by visitAllLocalNodes() while checking retained endpoints.
                    const auto enter = [&](CBNodeNameType type, int node)
                    {
                        if (type == CB_NODE_DST && retained.contains({&tile, node}))
                            return SearchStep::done;
                        const bool terminal = &tile == target && type == CB_NODE_DST && node == arrival;
                        if (!terminal && fpga::congestionNodeMask(tile.cb, type).testBit(node))
                            return SearchStep::stop;
                        if (visited.contains({&tile, type, node}))
                            return SearchStep::stop;
                        if (visited.size() >= limit || stop_trace() || !routeSearchHasStackRoom() ||
                            !RouteSearchBudget::enterSearch(&budget) || !InputRepairBudget::expand())
                            return SearchStep::done;
                        visited.emplace(&tile, type, node);
                        --landing_work;
                        countRouteSearchExpansion(RouteSearchEngine::backward_join);
                        if (type == CB_NODE_DST)
                        {
                            const auto sources = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, node}, true);
                            return sources && std::ranges::any_of(*sources, [&](const auto &source)
                            {
                                return source.tile && source.tile->cb_type && bounds.contains(source.tile->coord) &&
                                    !jumpOvershootsTarget(source.tile->coord, tile.coord, target->coord, allowance) &&
                                    self(self, *source.tile, CB_NODE_SRC, source.src);
                            }) ? SearchStep::done : SearchStep::stop;
                        }
                        return SearchStep::expand;
                    };
                    return visitAllLocalNodes(*tile.cb_type, LocalSearchDirection::input, type, node, enter);
                };
                return walk(walk, *target, CB_NODE_DST, arrival);
            };
            const bool joined = pins_for(*target).for_each_set_bit([&](int pin)
            {
                if (!terminal_available(*target, pin))
                    return false;
                struct ReverseEntryWork
                {
                    bool needs_deeper_search = true;
                    bool owners_checked = false;
                    bool needs_const_proof = false;
                    bool endpoint_move_tried = false;
                    std::vector<std::vector<Wire>> refused;
                };
                absl::flat_hash_set<std::tuple<int, int, int, int, int, int>> rejected_incoming_cuts;
                const auto &entries = localSearchEntries(*target->cb_type, pin);
                const auto reverse_candidate_count = pass == LandingCutPass::short_routes ? 0 :
                    std::ranges::count_if(entries, [&](const auto &entry)
                    {
                        return (target->cb.joint_busy.nodes.testBit(entry.joint) ||
                                target->cb.joint_busy.nodes.testBit(entry.joint2)) &&
                               incoming_dsts.testBit(entry.dst) &&
                               !retained.contains({target, entry.dst}) &&
                               terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2, reserved);
                    });
                const bool scan_short_first = reverse_candidate_count > 1;
                std::vector<ReverseEntryWork> reverse_work(scan_short_first ? entries.size() : 0);
                size_t short_work_left = 0, entry_work_limit = 0;
                // Validate owners before a reverse approach and share final SRC refusals across paired approaches.
                // Called for each eligible entry in the occupied Landing passes.
                const auto try_entry = [&](const fpga::CBType::TerminalEntry &entry,
                                           LandingApproach approach_kind, ReverseEntryWork &entry_work)
                {
                    const auto shared_anchor = retained.find({target, entry.dst});
                    if ((approach_kind == LandingApproach::shared_arrival) !=
                        (shared_anchor != retained.end()))
                        return false;
                    const bool busy_joint = target->cb.joint_busy.nodes.testBit(entry.joint) ||
                                            target->cb.joint_busy.nodes.testBit(entry.joint2);
                    const bool busy_dst = target->cb.dst_busy.nodes.testBit(entry.dst);
                    const bool direct_jump = approach_kind == LandingApproach::direct_jump;
                    const bool short_jumps = direct_jump || approach_kind == LandingApproach::relay_jump;
                    const bool reverse_paired = approach_kind == LandingApproach::reverse_paired;
                    if ((reverse_paired ? busy_joint || !busy_dst : !busy_joint && (!short_jumps || !busy_dst)) ||
                        !incoming_dsts.testBit(entry.dst) ||
                        !terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2, reserved))
                        return false;

                    const LandingTerminalPath landing{entry.dst, entry.joint, entry.joint2};
                    // Identify the exact occupied final JUMP and terminal path for this sink pin.
                    // Called by claim_landing(), try_anchor() and approach().
                    const auto incoming_cut_key = [&](Coord from, int src)
                    {
                        return std::tuple{from.x, from.y, src, entry.dst, entry.joint, entry.joint2};
                    };
                    // Prove each suffix and share relocation only across approaches to the same cut.
                    // Called for a shared arrival, a short paired proof, or an occupied JOINT trace.
                    const auto claim_landing = [&](size_t anchor, std::vector<Wire> &&fragments,
                                                     const fpga::RouteCutNode &incoming_cut,
                                                     bool incoming_busy, bool *endpoint_move_tried = nullptr)
                    {
                        const bool profile = routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name);
                        const auto started = scalepnr::ElapsedClock::now();
                        if (stop_trace() || RouteSearchBudget::expired(&budget))
                            return false;
                        const RouteSearchBudget::Pause pause{&budget};
                        // Keep the caller's relocation allowance scoped to the exact Landing cut.
                        // Called by claim_landing() for its preview and verified replacement.
                        const auto release_landing = [&](std::vector<fpga::RouteCutNode> *preview)
                        {
                            return router.preemptLandingTerminal(*target, pin, incoming_dsts, reserved, task,
                                landing, preview, allow_complete_victim, fragments,
                                incoming_busy ? &incoming_cut : nullptr, nullptr, endpoint_move_tried).dst >= 0;
                        };
                        std::vector<fpga::RouteCutNode> releases;
                        if (!release_landing(&releases))
                        {
                            // With an occupied final SRC, ownership eligibility depends only on the cut.
                            if (incoming_busy)
                                rejected_incoming_cuts.insert(incoming_cut_key(incoming_cut.tile, incoming_cut.node));
                            connection_event(std::format(
                                "RETAINED_LANDING_REJECT net=\"{}\" anchor={} incoming=({},{})/{} occupied_src={} anchor=({},{})/{}",
                                task.net_name, anchor, incoming_cut.tile.x, incoming_cut.tile.y, incoming_cut.node,
                                incoming_busy, target->coord.x, target->coord.y, entry.dst));
                            return false;
                        }

                        if (profile)
                            std::cout << "PAIRED_LANDING_PROOF net=" << task.net_name
                                      << " anchor=" << anchor << " incoming=("
                                      << incoming_cut.tile.x << ',' << incoming_cut.tile.y << ")/"
                                      << incoming_cut.node << " terminal=" << entry.dst
                                      << " releases=" << releases.size() << " preview_ms="
                                      << std::chrono::duration_cast<std::chrono::milliseconds>(
                                             scalepnr::ElapsedClock::now() - started).count()
                                      << std::endl;
                        const bool completed = commitPreparedRouteWithPreemption(fragments, releases,
                            [&] { return release_landing(nullptr); });
                        if (profile)
                            std::cout << "PAIRED_LANDING_PROOF_END net=" << task.net_name
                                      << " anchor=" << anchor << " completed=" << completed
                                      << " elapsed_ms="
                                      << std::chrono::duration_cast<std::chrono::milliseconds>(
                                             scalepnr::ElapsedClock::now() - started).count()
                                      << std::endl;
                        if (!completed)
                            return false;

                        result.anchor = anchor;
                        result.success = true;
                        result.cancelled = false;
                        result.fragments = std::move(fragments);
                        suffix_leased = true;
                        connection_event(std::format(
                            "RETAINED_LANDING_JOIN net=\"{}\" anchor={} incoming=({},{})/{} occupied_src={} anchor=({},{})/{} allowance={} states_used={}",
                            task.net_name, anchor, incoming_cut.tile.x, incoming_cut.tile.y, incoming_cut.node,
                            incoming_busy, target->coord.x, target->coord.y, entry.dst,
                            initial_landing_work, initial_landing_work - landing_work));
                        PNR_LOG1("ROUT",
                            "Moving retained occupied Landing: net='{}', fragments={}, dst=({},{})/{}",
                            task.net_name, result.fragments.size(),
                            target->coord.x, target->coord.y, entry.dst);
                        return true;
                    };

                    if (approach_kind == LandingApproach::shared_arrival)
                    {
                        if (!RouteSearchBudget::enterSearch(&budget))
                            return false;
                        --landing_work;
                        countRouteSearchExpansion(RouteSearchEngine::backward_join);
                        auto ingress = RouteEndpoints::compactIngress(*target, pin, entry);
                        ingress.suffix.front().pos = ROUTE_POS_FORK;
                        ingress.suffix.front().owns_dst = false;
                        ingress.suffix.back() = endpoint(*target, pin);
                        return claim_landing(shared_anchor->second, std::move(ingress.suffix),
                                               {target->coord, CB_NODE_SRC, -1}, false);
                    }

                    // Materialize the short proof including an optional occupied incoming SRC.
                    // Called by approach() at a retained arrival.
                    // Each hop contributes two directed graph edges to the ordered suffix.
                    const auto try_anchor = [&](size_t anchor, const LandingHop &path)
                    {
                        const LandingHop &last = path.next ? *path.next : path;
                        const auto incoming = incoming_cut_key(last.from.coord, last.src);
                        if (rejected_incoming_cuts.contains(incoming) ||
                            jumpOvershootsTarget(last.anchor.coord, last.from.coord, path.from.coord))
                            return false;
                        std::vector<Wire> fragments;
                        for (auto *hop = &path; hop; hop = hop->next)
                        {
                            add_edge(fragments, hop->from, CB_NODE_DST, hop->dst,
                                     hop->from, CB_NODE_SRC, hop->src);
                            add_edge(fragments, hop->from, CB_NODE_SRC, hop->src,
                                     hop->anchor, CB_NODE_DST, hop->arrival);
                        }
                        int node = entry.dst;
                        CBNodeNameType kind = CB_NODE_DST;
                        for (int joint : {entry.joint2, entry.joint})
                            if (joint >= 0)
                            {
                                add_edge(fragments, *target, kind, node, *target, CB_NODE_JOINT, joint);
                                node = joint;
                                kind = CB_NODE_JOINT;
                            }
                        add_edge(fragments, *target, kind, node, *target, CB_NODE_LOCAL, pin);
                        fragments.push_back(endpoint(*target, pin));
                        return claim_landing(anchor, std::move(fragments),
                            {last.from.coord, CB_NODE_SRC, last.src}, last.from.cb.src_busy.nodes.testBit(last.src));
                    };

                    // Join the occupied terminal to a retained DST while skipping refused incoming cuts.
                    // Called by the compact terminal probe and recursively for the free predecessor jump.
                    // Each resolved SRC has its own predecessor DSTs and live leases.
                    const auto approach = [&](const auto &self, Tile &anchor, int dst,
                                              const LandingHop *toward_terminal) -> bool
                    {
                        if ((toward_terminal && rejected_incoming_cuts.contains(
                                incoming_cut_key(toward_terminal->from.coord, toward_terminal->src))) ||
                            !landing_work || stop_trace() || !RouteSearchBudget::enterSearch(&budget))
                            return false;
                        --landing_work;
                        countRouteSearchExpansion(RouteSearchEngine::backward_join);
                        const auto sources = resolveBackwardSources(index,
                            {anchor.coord.x, anchor.coord.y, dst}, true);
                        if (!sources)
                            return false;
                        for (const auto &source : *sources)
                        {
                            auto *from = source.tile;
                            if (!from || !from->cb_type || from == &anchor ||
                                (toward_terminal && (from == &toward_terminal->anchor ||
                                    from->cb.src_busy.nodes.testBit(source.src))) ||
                                (!toward_terminal && rejected_incoming_cuts.contains(
                                    incoming_cut_key(from->coord, source.src))))
                                continue;
                            if (direct_jump)
                            {
                                // A direct proof can use only retained arrivals on this Crossbar.
                                for (auto retained_anchor = retained.lower_bound({from, 0});
                                     retained_anchor != retained.end() && retained_anchor->first.first == from;
                                     ++retained_anchor)
                                {
                                    const int predecessor = retained_anchor->first.second;
                                    if (!from->cb_type->dst_src.get(predecessor).nodes.testBit(source.src))
                                        continue;
                                    if (!landing_work || stop_trace() || !RouteSearchBudget::enterSearch(&budget))
                                        return false;
                                    --landing_work;
                                    countRouteSearchExpansion(RouteSearchEngine::backward_join);
                                    if (try_anchor(retained_anchor->second,
                                            LandingHop{*from, predecessor, source.src, anchor, dst, nullptr}))
                                        return true;
                                    if (rejected_incoming_cuts.contains(incoming_cut_key(from->coord, source.src)))
                                        break;
                                }
                                continue;
                            }
                            if (visitAllAdjacentLocalNodes(*from->cb_type, LocalSearchDirection::input, {CB_NODE_SRC, source.src},
                                    [&](CBNodeNameType kind, int predecessor)
                                    {
                                        if (kind != CB_NODE_DST)
                                            return false;
                                        if (!landing_work || stop_trace() || !RouteSearchBudget::enterSearch(&budget))
                                            return true;
                                        --landing_work;
                                        countRouteSearchExpansion(RouteSearchEngine::backward_join);
                                        const LandingHop hop{*from, predecessor, source.src, anchor, dst, toward_terminal};
                                        const auto anchor = retained.find({from, predecessor});
                                        if (anchor != retained.end())
                                            return toward_terminal && try_anchor(anchor->second, hop);
                                        return !toward_terminal && !from->cb.dst_busy.nodes.testBit(predecessor) &&
                                            self(self, *from, predecessor, &hop);
                                    }))
                                return result.success;
                        }
                        return false;
                    };
                    if (short_jumps)
                        return approach(approach, *target, entry.dst, nullptr);

                    if (reverse_paired)
                    {
                        const auto incoming = resolveBackwardSources(index,
                            {target->coord.x, target->coord.y, entry.dst}, true);
                        if (!incoming)
                            return false;
                        for (const auto &departure : *incoming)
                        {
                            if (!departure.tile || departure.tile == target)
                                continue;
                            auto &tile = *departure.tile;
                            const auto cut_key = incoming_cut_key(tile.coord, departure.src);
                            if (!paired_work_left || !landing_work || stop_trace())
                                return false;
                            if (!tile.cb_type || !tile.cb.src_busy.nodes.testBit(departure.src) ||
                                rejected_incoming_cuts.contains(cut_key))
                                continue;
                            const fpga::RouteCutNode cut{tile.coord, CB_NODE_SRC, departure.src};
                            std::vector<fpga::RouteCutNode> releases;
                            if (router.preemptLandingTerminal(*target, pin, incoming_dsts, reserved, task,
                                    landing, &releases, true, {}, &cut).dst < 0)
                            {
                                rejected_incoming_cuts.insert(cut_key);
                                continue;
                            }
                            const size_t pair_limit = full_search_states_per_hop / 4;
                            size_t pair_work = std::min({paired_work_left, landing_work, pair_limit});
                            const size_t initial_work = pair_work;
                            bool endpoint_move_tried = false;
                            // Hold the one contested JUMP and trace its free predecessors to a retained DST.
                            // Called by visitAllAdjacentLocalNodes() for the selected final SRC in try_entry().
                            // Every predecessor DST has a distinct incoming physical graph.
                            const auto trace_predecessor = [&](CBNodeNameType kind, int dst)
                            {
                                if (kind != CB_NODE_DST || (tile.cb.dst_busy.nodes.testBit(dst) &&
                                    !retained.contains({&tile, dst})))
                                    return false;
                                if (!pair_work || stop_trace() || !RouteSearchBudget::enterSearch(&budget))
                                    return true;
                                --pair_work;
                                countRouteSearchExpansion(RouteSearchEngine::backward_join);
                                auto ingress = RouteEndpoints::compactIngress(*target, pin, entry);
                                ingress.tile = &tile;
                                ingress.dst = dst;
                                ingress.nodes.push_back({&tile, CB_NODE_SRC, departure.src});
                                ingress.suffix.insert(ingress.suffix.begin(),
                                    TraceRouteBackward::EdgeBuilder{*target, entry.dst, departure}(dst, -1, -1));

                                RouteEndpoints endpoints;
                                endpoints.search_cancel = &stop_trace;
                                endpoints.placement_allowed = [](Tile &) { return false; };
                                TraceRouteBackward trace;
                                trace.docking = &endpoints;
                                trace.retained_anchors = &retained;
                                trace.engine = RouteSearchEngine::backward_join;
                                trace.moving_work_left = &pair_work;
                                trace.max_expansions = pair_work;
                                // Check the corridor and share one relocation attempt for this final JUMP.
                                // Called by TraceRouteBackward::visitAllFastBackward() at a retained anchor.
                                const auto accept = [&](size_t anchor, const std::vector<Wire> &path)
                                {
                                    const auto origin = std::get<0>(anchors[anchor])->coord;
                                    if (std::ranges::any_of(path, [&](const auto &wire)
                                        {
                                            return wire.from != wire.to &&
                                                trace.overshoot.rejects(origin, wire.from, wire.to, target->coord);
                                        }))
                                        return false;
                                    auto candidate = path;
                                    candidate.back() = endpoint(*target, pin);
                                    return claim_landing(anchor, std::move(candidate), cut, true, &endpoint_move_tried);
                                };
                                const TraceRouteBackward::RetainedCandidate accept_candidate{accept};
                                trace.accept_retained_candidate = &accept_candidate;
                                // Trace back from the selected predecessor with the final JUMP held in the ingress.
                                // Called for the ordinary and wider corridor of this paired Landing.
                                const auto run = [&]
                                {
                                    const RouteSearchBudget::Pause pause{&budget};
                                    return trace.visitBackward(*target, {}, nearest->first.first->coord, index,
                                        nullptr, &ingress, reserved, nullptr, placed_takeoff_probe_depth - 1);
                                };
                                const RouteTileVisit terminal_visit{target};
                                if (!terminal_visit.accepted)
                                    return false;
                                bool wider_anchor_seen = false;
                                trace.overshoot.wider_anchor_seen = &wider_anchor_seen;
                                if (!run().success && wider_anchor_seen && pair_work && !stop_trace())
                                {
                                    trace.overshoot = {.tiles = held_route_overshoot_tiles};
                                    run();
                                }
                                return result.success;
                            };
                            visitAllAdjacentLocalNodes(*tile.cb_type, LocalSearchDirection::input,
                                        {CB_NODE_SRC, departure.src}, trace_predecessor);
                            const size_t spent = initial_work - pair_work;
                            paired_work_left -= spent;
                            landing_work -= spent;
                            if (result.success)
                                return true;
                        }
                        return false;
                    }

                    if (!entry_work.owners_checked)
                    {
                        entry_work.owners_checked = true;
                        const auto cuts = landingTerminalCuts(*target, landing);
                        const auto owners = fpga::findNetRouteCutVictims(cuts);
                        entry_work.needs_const_proof = allow_complete_victim &&
                            std::ranges::any_of(owners, [](const auto &owner)
                            { return owner.net && owner.net->distributed_source; });
                        // The reverse suffix can reach this distinct arrival only through a free
                        // incoming SRC. Its transit choices cannot change the terminal owners.
                        std::vector<fpga::RouteCutNode> releases;
                        if (!entry_work.needs_const_proof && router.preemptLandingTerminal(*target, pin,
                                incoming_dsts, reserved, task, landing, &releases,
                                allow_complete_victim).dst < 0)
                        {
                            entry_work.needs_deeper_search = false;
                            return false;
                        }
                    }

                    // Stop trying suffixes that need a transit replacement after its work is spent.
                    // Called before and during the reverse Landing trace of this entry.
                    const auto transit_work_exhausted = [&]
                    {
                        return !entry_work.needs_const_proof && RouteReplacementBudget::exhausted();
                    };
                    // Stop this entry on exhaustion and propagate the connection's existing cancellation.
                    // Called by TraceRouteBackward and its wider retry below.
                    const std::function<bool()> stop_entry = [&]
                    {
                        return transit_work_exhausted() || stop_trace();
                    };
                    if (stop_entry())
                        return false;

                    auto ingress = RouteEndpoints::compactIngress(*target, pin, entry);
                    RouteEndpoints endpoints;
                    endpoints.search_cancel = &stop_entry;
                    endpoints.placement_allowed = [](Tile &) { return false; };
                    TraceRouteBackward trace;
                    trace.docking = &endpoints;
                    trace.retained_anchors = &retained;
                    trace.engine = RouteSearchEngine::backward_join;
                    const bool short_reverse = approach_kind == LandingApproach::reverse_short;
                    const bool profile = routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name);
                    size_t search_work = short_reverse
                        ? std::min(short_work_left, entry_work_limit) : landing_work;
                    bool wider_anchor_seen = false;
                    trace.overshoot.wider_anchor_seen = &wider_anchor_seen;
                    // Verify each free approach using the relocation allowance for this Landing entry.
                    // Called by TraceRouteBackward::visitAllFastBackward() before accepting a retained route.
                    const auto accept_candidate = [&](size_t anchor, const std::vector<Wire> &path)
                    {
                        if (path.empty() || std::ranges::any_of(entry_work.refused, [&](const auto &old)
                        {
                            return samePhysicalPath(old, path);
                        }))
                            return false;
                        auto candidate = path;
                        candidate.back() = endpoint(*target, pin);
                        if (claim_landing(anchor, std::move(candidate), {target->coord, CB_NODE_SRC, -1},
                                          false, &entry_work.endpoint_move_tried))
                            return true;
                        if (!transit_work_exhausted())
                            entry_work.refused.push_back(path);
                        return false;
                    };
                    const TraceRouteBackward::RetainedCandidate accept{accept_candidate};
                    trace.accept_retained_candidate = &accept;
                    while (search_work && landing_work && !stop_entry())
                    {
                        search_work = std::min(search_work, landing_work);
                        const size_t allowance = search_work;
                        trace.moving_work_left = &search_work;
                        trace.max_expansions = search_work;
                        if (profile)
                            connection_event(std::format(
                                "RETAINED_LANDING_REVERSE_BEGIN net=\"{}\" dst={} short={} overshoot={} work={}",
                                task.net_name, entry.dst, short_reverse, trace.overshoot.tiles, allowance));
                        BackwardTakeoffRoute suffix;
                        {
                            const RouteSearchBudget::Pause pause{&budget};
                            auto *decisions = routeDebugMatches("SCALEPNR_DEBUG_ROUTE_NET", task.net_name)
                                ? &std::cout : nullptr;
                            suffix = trace.visitBackward(*target, {}, nearest->first.first->coord,
                                index, decisions, &ingress, reserved, nullptr);
                            if (decisions)
                                *decisions << "RETAINED_LANDING_REVERSE dst=" << entry.dst
                                           << " overshoot=" << trace.overshoot.tiles
                                           << " expanded=" << suffix.expanded
                                           << " incoming=" << suffix.incoming_edges
                                           << " joined=" << suffix.completed_from_anchor << '\n';
                        }
                        const size_t spent = allowance - search_work;
                        landing_work -= spent;
                        if (short_reverse)
                            short_work_left -= spent;
                        if (profile)
                            connection_event(std::format(
                                "RETAINED_LANDING_REVERSE_END net=\"{}\" dst={} states_used={} joined={} replacement_exhausted={}",
                                task.net_name, entry.dst, spent, suffix.completed_from_anchor, transit_work_exhausted()));
                        if (!suffix.success || !suffix.completed_from_anchor || suffix.fragments.empty())
                        {
                            if (transit_work_exhausted())
                                break;
                            if (short_reverse)
                            {
                                entry_work.needs_deeper_search = suffix.expansion_limit_reached || wider_anchor_seen;
                                break;
                            }
                            if (trace.overshoot.tiles == route_overshoot_tiles && wider_anchor_seen)
                            {
                                if (!may_reach_retained(entry.dst, held_route_overshoot_tiles))
                                    break;
                                trace.overshoot.tiles = held_route_overshoot_tiles;
                                trace.overshoot.wider_anchor_seen = nullptr;
                                continue;
                            }
                            break;
                        }
                        return true;
                    }
                    return false;
                };
                for (const auto approach_kind : {LandingApproach::shared_arrival,
                                                LandingApproach::direct_jump,
                                                LandingApproach::relay_jump,
                                                LandingApproach::reverse_paired,
                                                LandingApproach::reverse_short,
                                                LandingApproach::reverse_transit})
                {
                    const bool short_reverse = approach_kind == LandingApproach::reverse_short;
                    const bool reverse_paired = approach_kind == LandingApproach::reverse_paired;
                    const bool reverse = reverse_paired || short_reverse || approach_kind == LandingApproach::reverse_transit;
                    if ((reverse && pass == LandingCutPass::short_routes) ||
                        (!reverse && pass == LandingCutPass::reverse_routes) ||
                        (!reverse_paired && pass == LandingCutPass::paired_routes) ||
                        (short_reverse && !scan_short_first) || (reverse_paired && !paired_work_left))
                        continue;
                    if (short_reverse)
                    {
                        // Give every eligible terminal a short reverse attempt before deepening any one.
                        short_work_left = std::min(landing_work / 2, full_search_states_per_hop);
                        entry_work_limit = std::min(full_search_states_per_hop / 8,
                            std::max(size_t{1}, short_work_left / static_cast<size_t>(reverse_candidate_count)));
                    }
                    for (size_t entry = 0; entry < entries.size(); ++entry)
                    {
                        if (!landing_work || stop_trace() || RouteSearchBudget::expired(&budget))
                            return false;
                        ReverseEntryWork single_entry;
                        auto &work = reverse && scan_short_first ? reverse_work[entry] : single_entry;
                        if (work.needs_deeper_search && try_entry(entries[entry], approach_kind, work))
                            return true;
                    }
                }
                return false;
            });
            if (joined)
            {
                caller_work = landing_work;
                return true;
            }
        }
        caller_work = landing_work;
        return false;
    };

    constexpr int retained_landing_radius = 12;
    enum class RetainedLandingProbe { typed, partial_trunk, same_crossbar, short_same_crossbar, short_detour, remote };
    bool nearby_landing_retried_wider = false;
    bool nearby_landing_exhausted = false;
    // Rejoin a retained DST through free Landing with bounded returns that can include remote branches.
    // Called after immediate branch and driver checks and after a nearby Forward attempt.
    const auto join_retained_landing = [&](TraceRouteForward &result, RetainedLandingProbe probe)
    {
        const RouteTaskTiming timing("retained Landing", task.net_name);
        const bool short_return = probe == RetainedLandingProbe::short_same_crossbar;
        const bool same_crossbar = short_return || probe == RetainedLandingProbe::same_crossbar;
        const bool short_detour = probe == RetainedLandingProbe::short_detour;
        const bool remote = probe == RetainedLandingProbe::remote;
        const bool bounded_trace = same_crossbar || short_detour || remote;
        const bool held_input = router.moving_input_cells.contains(movingPlacementTarget(task.to));
        const bool held_fanout_detour = short_detour && task.fanout && held_input;
        for (Tile *tile : targets)
        {
            if (!tile || !tile->cb_type || docking_expansions == 0 || stop_trace())
                continue;
            // Check that each retained DST is still leased and within the selected part of the grid.
            // Called when choosing anchors for a Landing probe.
            const auto eligible = [&](const auto &start, bool include_remote_detours)
            {
                const auto [anchor, dst, type] = start;
                if (type != fpga::CB_NODE_DST || !anchor->cb.dst_busy.nodes.testBit(dst))
                    return false;
                if (same_crossbar)
                    return anchor == tile;
                if (short_detour && anchor == tile)
                    return false;
                const bool nearby = withinSearchWindow(anchor->coord, tile->coord, retained_landing_radius);
                return remote ? !nearby : nearby || include_remote_detours;
            };
            if (bounded_trace && std::ranges::none_of(anchors, [&](const auto &start)
                { return eligible(start, false); }))
                continue;

            const auto reserved = fpga::packedInputJointReservations(*tile, task.to, task.to_port);
            NodeMask pins;
            pins_for(*tile).for_each_set_bit([&](int pin)
            {
                if (!terminal_available(*tile, pin))
                    return false;
                const bool free_compact = probe == RetainedLandingProbe::typed &&
                    std::ranges::any_of(localSearchEntries(*tile->cb_type, pin), [&](const auto &entry)
                    {
                        return !reserved.testBit(entry.joint) && !reserved.testBit(entry.joint2) &&
                            (tile->incoming_dst_nodes == NodeMask{} || tile->incoming_dst_nodes.testBit(entry.dst)) &&
                            canUseLocalInput(tile->cb, entry.dst, pin, {entry.joint, entry.joint2});
                    });
                if (!free_compact)
                    pins.setBit(pin);
                return false;
            });
            if (pins == NodeMask{})
                continue;

            RouteAnchorOffsets retained;
            fpga::Coord source_hint = tile->coord;
            int closest = std::numeric_limits<int>::max(), radius = retained_landing_radius;
            bool retained_on_sink_crossbar = false;
            for (size_t index = 0; index < anchors.size(); ++index)
            {
                const auto [anchor, dst, type] = anchors[index];
                if (anchor == tile && type == fpga::CB_NODE_DST && tile->cb.dst_busy.nodes.testBit(dst))
                    retained_on_sink_crossbar = true;
                if (!eligible(anchors[index], held_fanout_detour))
                    continue;
                retained.emplace(std::pair{anchor, dst}, index);
                if (!short_detour && !remote)
                    continue;
                const int distance = routeDistance(anchor->coord, tile->coord);
                radius = std::max(radius, distance + retained_landing_radius);
                if (distance < closest)
                {
                    closest = distance;
                    source_hint = anchor->coord;
                }
            }
            if (retained.empty())
                continue;

            auto index = router.backwardResolveIndex(tile->coord, radius);
            BackwardTakeoffRoute suffix;
            if (bounded_trace)
            {
                RouteEndpoints endpoints;
                endpoints.search_cancel = &stop_trace;
                TraceRouteBackward backward;
                backward.docking = &endpoints;
                backward.retained_anchors = &retained;
                backward.engine = RouteSearchEngine::backward_join;
                const size_t limit = short_detour || short_return ? full_search_states_per_hop
                                                   : 2 * initial_moving_placement_states;
                const size_t allowance = std::min(docking_expansions, limit);
                size_t remaining = allowance;
                backward.moving_work_left = &remaining;
                backward.max_expansions = std::min(remaining, full_search_states_per_hop);
                bool wider_anchor_seen = false;
                backward.overshoot.wider_anchor_seen = &wider_anchor_seen;
                // Backward subtracts the Landing depth before tracing the JUMPs.
                // Leave room for four JUMPs even when the input needs both JOINTs.
                constexpr size_t held_input_return_depth = 4;
                constexpr size_t held_fanout_depth = held_input_return_depth + 2;
                const size_t detour_hops = held_fanout_detour ? held_fanout_depth : 2;
                const size_t hop_limit = short_return ? held_input_return_depth :
                    short_detour ? detour_hops : std::numeric_limits<size_t>::max();
                // Leave room for later ingresses before deepening any one approach.
                constexpr size_t initial_ingress_work = full_search_states_per_hop / 16;
                const bool check_other_ingresses_first =
                    held_fanout_detour && allowance > initial_ingress_work;
                bool needs_deeper_probe = !check_other_ingresses_first;
                if (check_other_ingresses_first)
                {
                    const size_t initial_scan_work = allowance / 2;
                    size_t scan_left = initial_scan_work;
                    backward.moving_work_left = &scan_left;
                    backward.max_expansions = initial_ingress_work;
                    suffix = backward.visitBackward(*tile, pins, source_hint, index, nullptr, nullptr,
                                          reserved, nullptr, hop_limit);
                    const size_t scan_used = initial_scan_work - scan_left;
                    remaining -= scan_used;
                    // The typed Landing walk can also spend the initial state cap.
                    needs_deeper_probe = suffix.expansion_limit_reached || scan_used >= initial_ingress_work;
                    backward.moving_work_left = &remaining;
                    backward.max_expansions = remaining;
                }
                if (!suffix.success && needs_deeper_probe && remaining && !stop_trace())
                    suffix = backward.visitBackward(*tile, pins, source_hint, index, nullptr, nullptr,
                                          reserved, nullptr, hop_limit);
                const bool retry_with_overshoot = !suffix.success && wider_anchor_seen && remaining && !stop_trace();
                if (short_detour && retry_with_overshoot)
                    nearby_landing_retried_wider = true;
                if (retry_with_overshoot)
                {
                    backward.overshoot = {.tiles = held_route_overshoot_tiles};
                    backward.max_expansions = remaining;
                    const size_t wider_hop_limit = short_detour && held_input
                        ? std::max(held_input_return_depth, hop_limit) : hop_limit;
                    suffix = backward.visitBackward(*tile, pins, source_hint, index, nullptr, nullptr,
                                          reserved, nullptr, wider_hop_limit);
                }
                if (moving_fanout && short_detour && retained_on_sink_crossbar &&
                    !suffix.success && remaining && !stop_trace())
                {
                    // Check a short ordinary return from a nearby branch before
                    // searching for a longer return to the sink Crossbar itself.
                    constexpr size_t short_detour_hops = 4;
                    backward.overshoot = {};
                    backward.max_expansions = remaining;
                    suffix = backward.visitBackward(*tile, pins, source_hint, index, nullptr, nullptr,
                                          reserved, nullptr, short_detour_hops);
                }
                if (moving_fanout && short_detour && retry_with_overshoot &&
                    !suffix.success && remaining)
                {
                    // The reverse probe already checked the short return. Follow
                    // the nearby retained starts through the wider corridor.
                    const std::array<fpga::Tile *, 1> terminal_tiles{tile};
                    RouteEndpoints endpoint_search{probe_terminal, local_probe};
                    endpoint_search.sink_depth = &terminal_depth;
                    endpoint_search.terminal_tiles = terminal_tiles;
                    endpoint_search.search_cancel = &stop_trace;
                    TraceRouteForward forward;
                    forward.docking = &endpoint_search;
                    forward.engine = RouteSearchEngine::moving_destination;
                    forward.overshoot = {.tiles = held_route_overshoot_tiles};
                    constexpr size_t wider_return_hops = 6;
                    forward.max_hops = wider_return_hops;
                    for (size_t i = 0; i < anchors.size() && remaining && !stop_trace(); ++i)
                    {
                        const auto [anchor, node, type] = anchors[i];
                        if (!eligible(anchors[i], false) ||
                            !withinSearchWindow(anchor->coord, tile->coord,
                                                fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
                            continue;
                        forward.max_expansions = forward_expansion_limit
                            ? std::min(remaining, forward_expansions_left) : remaining;
                        if (forward.max_expansions == 0)
                            break;
                        const bool found = forward.visitForward(anchor, type, node, tile->coord, prefixes[i].count);
                        remaining -= std::min(remaining, forward.expansions_used);
                        charge_forward_work(forward.expansions_used);
                        if (found)
                        {
                            suffix.success = suffix.completed_from_anchor = true;
                            suffix.anchor_id = i;
                            suffix.fragments = std::move(forward.fragments);
                            break;
                        }
                    }
                    suffix.expanded = allowance - remaining;
                }
                if (short_detour && !suffix.success && remaining == 0)
                    nearby_landing_exhausted = true;
                docking_expansions -= allowance - remaining;
                connection_event(std::format(
                    "CONNECTION_END phase={} net=\"{}\" states_used={} wider_retry={} success={}",
                    short_return ? "short_retained_crossbar_landing" :
                        same_crossbar ? "retained_crossbar_landing" : short_detour
                        ? "nearby_retained_landing" : "remote_retained_landing",
                    task.net_name, allowance - remaining, retry_with_overshoot, suffix.success));
            }
            else
            {
                suffix = visitLanding({*tile, pins, reserved},
                    retained,
                    {.max_depth = movingSourceSearchDepth(), .radius = retained_landing_radius,
                        .index = &index, .cancel = stop_trace,
                        .max_expansions = docking_expansions});
                docking_expansions -= std::min(docking_expansions, suffix.expanded);
            }
            if (!suffix.success || !suffix.completed_from_anchor || suffix.fragments.empty() ||
                suffix.fragments.back().type != Wire::WIRE_TILE_PIN || stop_trace())
                continue;
            suffix.fragments.back() = endpoint(*tile, suffix.fragments.back().local);
            if (!commitPreparedRoute(suffix.fragments))
                continue;
            suffix_leased = true;
            result.success = true;
            result.cancelled = result.budget_exhausted = false;
            result.anchor = suffix.anchor_id;
            result.fragments = std::move(suffix.fragments);
            PNR_LOG1("ROUT", "Moving retained Landing: net='{}', anchors={}, expanded={}, fragments={}",
                     task.net_name, retained.size(), suffix.expanded, result.fragments.size());
            return true;
        }
        return false;
    };

    // Identify a mapped sink that has both nearby and remote retained arrivals.
    // Called when selecting the search order for a placed Fanout in visitMovingConnection().
    // Each mapped sink has its own distances to the leased arrivals.
    const auto has_near_and_remote_anchors = [&]
    {
        return std::ranges::any_of(targets, [&](const Tile *target)
        {
            if (!target || !target->cb_type)
                return false;
            bool near = false, remote = false;
            for (const auto &[anchor, dst, type] : anchors)
            {
                if (type != CB_NODE_DST || !anchor->cb.dst_busy.nodes.testBit(dst))
                    continue;
                if (withinSearchWindow(anchor->coord, target->coord, retained_landing_radius))
                    near = true;
                else
                    remote = true;
                if (near && remote)
                    return true;
            }
            return false;
        });
    };

    RouteStartNodes source_starts;
    decltype(prefixes) source_prefixes;
    enum class PlacedLanding
    {
        may_reach_start,
        retained_disconnected,
        forward_disconnected,
        disconnected,
    };
    const bool bound_held_trunk_fanout = task.fanout && held_input_placement &&
        router.route_progress_stage == MOVING_TRUNKS_STAGE_INDEX;
    // Check free reachability and apply the fixed driver's Forward bounds without excluding a backward route.
    // Called before the retained Fanout trace and before a separate Takeoff from a mapped output.
    const auto check_placed_landing = [&](const Tile *held_source = nullptr,
                                            bool forward_only = false)
    {
        auto &device = fpga::Device::current();
        auto index = router.backwardResolveIndex(sink_aim,
            std::max(device.size_width, device.size_height));
        absl::flat_hash_set<std::tuple<Tile *, CBNodeNameType, int, LandingLinks, Tile *>> visited;
        const size_t limit = std::min(docking_expansions, disconnected_placement
            ? fixed_trace_budget : full_search_states_per_hop);
        const bool bounded_forward_source = held_source && targets.size() == 1;
        if (bounded_forward_source)
        {
            checked_takeoff_source = nullptr;
            takeoff_suffix_arrivals.clear();
        }
        const int margin = bounded_forward_source ? route_overshoot_tiles
            : fpga::ROUTE_DIRECTION_SWITCH_DISTANCE + held_route_overshoot_tiles;
        RoutePlacementBounds corridor{sink_aim, sink_aim};
        // Enclose each endpoint that a fixed placement trace can use.
        // Called for the placed input Crossbars and eligible retained or driver starts.
        const auto include_in_corridor = [&](Coord at)
        {
            corridor.minimum.x = std::min(corridor.minimum.x, at.x);
            corridor.minimum.y = std::min(corridor.minimum.y, at.y);
            corridor.maximum.x = std::max(corridor.maximum.x, at.x);
            corridor.maximum.y = std::max(corridor.maximum.y, at.y);
        };
        if (held_source)
            include_in_corridor(held_source->coord);
        else
        {
            for (const Tile *target : targets)
                if (target && target->cb_type)
                    include_in_corridor(target->coord);
            for (const auto &start : anchors)
                include_in_corridor(std::get<0>(start)->coord);
            for (const auto &start : source_starts)
                include_in_corridor(std::get<0>(start)->coord);
        }
        const Coord jump_margin{held_route_overshoot_tiles, held_route_overshoot_tiles};
        const RoutePlacementBounds jump_corridor{corridor.minimum - jump_margin,
                                                 corridor.maximum + jump_margin};
        corridor.minimum = corridor.minimum - Coord{margin, margin};
        corridor.maximum = corridor.maximum + Coord{margin, margin};
        RouteSearchBudget budget{"placedLandingComponent", limit};
        bool source_reachable = false;
        bool has_physical_predecessor = false;
        bool may_route_backward = false;
        bool excluded_local_link = false;
        std::string_view component_end = "exhausted";
        Coord component_tile{-1, -1};
        int component_node = -1;
        // Identify the numeric node that made the component scan stop.
        // Called by the component walk on a reachable start or a search limit.
        const auto record_component_end = [&](std::string_view why, const Tile &tile, int node)
        {
            component_end = why;
            component_tile = tile.coord;
            component_node = node;
            return true;
        };
        // Check each eligible input with the same component search used by fixed Takeoffs.
        // Called by the placed Landing check for each mapped input Tile.
        const auto reachable_or_incomplete = std::ranges::any_of(targets, [&](Tile *input)
        {
            if (!input || !input->cb_type)
                return false;
            auto &input_tile = *input;
            const auto reserved_joints = fpga::packedInputJointReservations(input_tile, task.to, task.to_port);
            // Stop at an eligible retained endpoint, a held driver or the search limit.
            // Called by visitAllBackwardComponentNodes() while checking placed Landing.
            const auto enter = [&](Tile &tile, CBNodeNameType type, int node, LandingLinks links, size_t)
            {
                // An occupied DST can still be the first arrival if its Takeoff proves the cut.
                if (bounded_forward_source && type == CB_NODE_DST)
                    takeoff_suffix_arrivals[&tile].setBit(node);
                if (!held_source && type == CB_NODE_DST &&
                    retained_anchors.contains({tile.coord.x, tile.coord.y, node}))
                {
                    record_component_end("retained_dst", tile, node);
                    return SearchStep::done;
                }
                if (type == CB_NODE_LOCAL &&
                    std::ranges::find(source_starts, RouteStartNodes::value_type{&tile, node, type}) !=
                        source_starts.end())
                {
                    if (held_source)
                    {
                        record_component_end("held_driver", tile, node);
                        return SearchStep::done;
                    }
                    source_reachable = true;
                }
                // A direction switch near the sink can reach the blocked pair from its DST first.
                if (&tile == &input_tile && type == CB_NODE_DST && tile.cb.dst_busy.nodes.testBit(node) &&
                    allow_complete_victim && router.route_preemption_enabled && router.canCutRoutes())
                    visitBackwardPhysicalSources(index, tile.coord, type, node,
                        [&](Coord at, CBNodeNameType previous, int from)
                        {
                            auto *source = device.getTile(at.x, at.y);
                            if (previous == CB_NODE_SRC && source && source->cb.src_busy.nodes.testBit(from))
                                record_blocked_jump(*source, from, tile, node);
                        });
                const auto visit = std::tuple{&tile, type, node, links, &input_tile};
                if (congestionNodeMask(tile.cb, type).testBit(node) ||
                    (&tile == &input_tile && type == CB_NODE_JOINT && reserved_joints.testBit(node)) ||
                    (type == CB_NODE_LOCAL && tile.isPinNodeLeased(node)) || visited.contains(visit))
                    return SearchStep::stop;
                if (!budget.states_left || !routeSearchHasStackRoom() || stop_trace() ||
                    !RouteSearchBudget::enterSearch(&budget) || !InputRepairBudget::expand())
                {
                    record_component_end("search_limit", tile, node);
                    return SearchStep::done;
                }
                --budget.states_left;
                visited.insert(visit);
                countRouteSearchExpansion(RouteSearchEngine::backward_join);
                return SearchStep::expand;
            };
            // Apply the placed endpoint corridor to this branch's physical link.
            // Called by visitAllBackwardComponentNodes() with a private copy of the parent link status.
            const auto follow = [&](const LocalSearchNode &from, Coord at, CBNodeNameType previous,
                                    LandingLinks &links)
            {
                has_physical_predecessor = true;
                const bool outside = !corridor.contains(at);
                if (outside && (forward_only || held_source))
                {
                    excluded_local_link |= previous == CB_NODE_LOCAL;
                    may_route_backward |= !forward_only && (bounded_forward_source || previous != CB_NODE_SRC);
                    return SearchStep::stop;
                }
                if (previous == CB_NODE_SRC)
                {
                    if (links == LandingLinks::remote_local)
                    {
                        record_component_end("jump_behind_remote_local", *from.tile, from.node);
                        return SearchStep::done;
                    }
                    if (outside || (links == LandingLinks::jumps &&
                        ((bound_held_trunk_fanout && !held_source && !jump_corridor.contains(at)) ||
                         jumpOvershootsTarget(at, from.tile->coord, input_tile.coord, held_route_overshoot_tiles))))
                        return SearchStep::stop;
                }
                else if (outside)
                    links = LandingLinks::remote_local;
                else if (links == LandingLinks::jumps)
                    links = LandingLinks::dedicated_local;
                return SearchStep::expand;
            };
            return visitAllSearchNodes(*input_tile.cb_type, CB_NODE_LOCAL, pins_for(input_tile), [&](int pin)
            {
                return terminal_available(input_tile, pin) &&
                       visitAllBackwardComponentNodes(index, {input, CB_NODE_LOCAL, pin}, LandingLinks::jumps, enter, follow);
            });
        });
        docking_expansions -= visited.size();
        if (trace_landing || routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
            std::cout << std::format(
                "PLACED_LANDING_COMPONENT net=\"{}\" sink=({},{}) end={} at=({},{})/{} "
                "states={} source_reachable={} held_source={} "
                "bounds=({},{})-({},{})\n",
                task.net_name, sink_aim.x, sink_aim.y, component_end, component_tile.x, component_tile.y,
                component_node, visited.size(), source_reachable, held_source != nullptr,
                corridor.minimum.x, corridor.minimum.y, corridor.maximum.x, corridor.maximum.y);
        if (reachable_or_incomplete || stop_trace() || RouteSearchBudget::expired(&budget))
            return PlacedLanding::may_reach_start;
        if (bounded_forward_source && !excluded_local_link && index.completeTopology())
        {
            checked_takeoff_source = held_source;
            takeoff_suffix_revision = fpga::routeMutationRevision();
        }
        if (!held_source && !has_physical_predecessor && index.completeTopology())
            local_landing_revision = fpga::routeMutationRevision();
        if (held_source)
        {
            connection_event(std::format(
                "CONNECTION_SKIP phase=source_exit reason=disconnected_landing net=\"{}\" expanded={}",
                task.net_name, visited.size()));
            return may_route_backward ? PlacedLanding::forward_disconnected : PlacedLanding::disconnected;
        }
        connection_event(std::format(
            "CONNECTION_SKIP phase=retained_tree reason=disconnected_landing net=\"{}\" anchors={} expanded={}",
            task.net_name, anchors.size(), visited.size()));
        if (source_reachable)
            return PlacedLanding::retained_disconnected;
        connection_event(std::format(
            "CONNECTION_SKIP phase=source_exit reason=disconnected_landing net=\"{}\"",
            task.net_name));
        return PlacedLanding::disconnected;
    };

    // Find live driver LOCALs for a legal in-place Takeoff once for this connection.
    // Called by the immediate Fanout probe and the later driver trace in visitMovingConnection().
    const auto gather_source_starts = [&]
    {
        // Add a usable driver LOCAL once when constructing the Takeoff starts.
        // Called for retained roots and mapped outputs in visitMovingConnection().
        const auto add_source_start = [&](Tile *tile, int local)
        {
            const RouteStartNodes::value_type start{tile, local, fpga::CB_NODE_LOCAL};
            if (!tile || !tile->cb_type || local < 0 ||
                std::ranges::find(source_starts, start) != source_starts.end() ||
                sourceLocalOwnedByDifferentEndpoint(
                    *tile, local, *task.from, task.from_port, task.net))
                return;
            source_starts.push_back(start);
            source_prefixes.emplace_back();
        };

        if (task.fanout)
        {
            // The connected tree also includes its driver LOCAL. Like ordinary
            // Fanouts, try a second Takeoff after its retained anchors fail.
            auto &device = fpga::Device::current();
            for (const auto &prefix : prefixes)
            {
                const auto *route = prefix.storage();
                if (!route || route->empty())
                    continue;
                const Wire &root = route->front();
                const int local = root.type == Wire::WIRE_ROUTE_EDGE
                                      ? root.from_node : root.local;
                add_source_start(device.getTile(root.from.x, root.from.y), local);
            }
        }
        for (auto *tile : routeTileCandidates(*task.from, task.from_port, true))
            if (tile && tile->cb_type)
                routeTileEndpointNodes(*tile, *task.from, task.from_port, true)
                    .for_each_set_bit([&](int local)
                    {
                        add_source_start(tile, local);
                        return false;
                    });
    };

    // Find the unique mapped driver Crossbar even when it offers several output LOCALs.
    // Called by the placed and held Takeoff proofs and the source component check.
    const auto mapped_driver_crossbar = [&]() -> Tile *
    {
        if (source_starts.empty())
            return nullptr;
        auto *tile = std::get<0>(source_starts.front());
        return std::ranges::all_of(source_starts, [&](const auto &start)
        {
            return std::get<0>(start) == tile;
        }) ? tile : nullptr;
    };

    // Check whether the mapped driver and sink admit a bounded remote Backward proof.
    // Called before trying the driver Takeoff and the held component check.
    const auto mapped_driver_is_remote = [&](const Tile *source)
    {
        return source && targets.size() == 1 &&
               !withinSearchWindow(source->coord,
                                   targets.front()->coord, ROUTE_DIRECTION_SWITCH_DISTANCE);
    };

    const RouteStartNodes *result_starts = &anchors;
    const auto *result_prefixes = &prefixes;
    const bool probe_nearby_source = task.fanout && has_relocation_fallback;
    const bool routing_trunk = router.moving_trunks_stage ||
        router.route_progress_stage == MOVING_TRUNKS_STAGE_INDEX;
    const bool resume_retained_prefix = !task.fanout && has_relocation_fallback &&
        routing_trunk &&
        !anchors.empty() && task.net->findRouteBinding(task.from, task.to, task.from_port,
                                                       task.to_port, task.net_name).index < task.net->routes.size();
    const bool reconnecting_moved_input = !task.fanout && held_input_placement;
    bool source_gathered = false;
    auto placed_landing = PlacedLanding::may_reach_start;
    if (reconnecting_moved_input)
    {
        gather_source_starts();
        source_gathered = true;
        placed_landing = check_placed_landing(nullptr, true);
    }
    if (placed_forward_tried && !probe_distant_input_backward &&
        placed_landing != PlacedLanding::disconnected)
        return false;
    if (disconnected_placement)
    {
        *disconnected_placement = placed_landing == PlacedLanding::disconnected;
        if (!*disconnected_placement)
            return false;
    }
    // Recognize a moved input reachable by a free direct JUMP from its mapped driver.
    // Called for the mapped output LOCALs before choosing the retained trace.
    // Each output SRC can resolve to different Tiles and incoming DSTs.
    const auto can_try_immediate_moved_input = [&](const auto &start)
    {
        const auto *source = std::get<0>(start);
        const int local = std::get<1>(start);
        if (withinSearchWindow(source->coord, sink_aim, ROUTE_DIRECTION_SWITCH_DISTANCE))
            return true;

        return visitTakeoff(TakeoffDirectArrivals{
            *source, local, sink_aim - source->coord,
            [&](int, const TileJumpTarget &jump)
        {
            auto *sink = jump.tile;
            if (!sink || !sink->cb_type || std::ranges::find(targets, sink) == targets.end() ||
                sink->cb.dst_busy.nodes.testBit(jump.dst_node))
                return false;
            const auto inputs = pins_for(*sink) & sink->cb_type->dst_local.get(jump.dst_node).nodes;
            return visitAllSearchNodes(*sink->cb_type, CB_NODE_LOCAL, inputs,
                                    [&](int pin) { return terminal_available(*sink, pin); });
        }});
    };
    const bool immediate_moved_input = reconnecting_moved_input && !anchors.empty() &&
        std::ranges::any_of(source_starts, can_try_immediate_moved_input);
    const bool try_driver_before_deep_retained = reconnecting_moved_input && !immediate_moved_input &&
        !anchors.empty() && mapped_driver_is_remote(mapped_driver_crossbar());
    const bool probe_nearby_retained = probe_nearby_source || resume_retained_prefix || immediate_moved_input;
    const auto retained_phase = retained_anchor_only ? "retained_anchor" :
        probe_nearby_retained ? "retained_nearby" : "retained_tree";
    // Leave enough work to trace the driver Takeoff after the retained scan.
    const size_t takeoff_limit = protected_endpoint ? forward_expansion_limit : initial_moving_placement_states;
    size_t driver_takeoff_allowance = task.fanout && !retained_anchor_only && !anchors.empty()
        ? std::min(forward_expansion_limit / 2, takeoff_limit) : 0;
    forward_expansions_left -= driver_takeoff_allowance;
    // Reserve part of the shared Landing allowance for the independent driver Takeoff.
    const bool share_placed_landing = relocating_fanout && !router.moving_trunks_stage &&
        !router.route_preemption_enabled && !anchors.empty();
    size_t driver_landing_reserve = share_placed_landing
        ? std::min(docking_expansions, 2 * full_search_states_per_hop) : 0;
    docking_expansions -= driver_landing_reserve;
    size_t retained_cut_work = 0;
    // Check whether the enclosing move holds the candidate sink or its packing cluster.
    // Called before occupied Landing and before a wider free Takeoff.
    const auto held_moved_input = [&]
    {
        return forward_probe == MovingForwardProbe::before_endpoint_relocation &&
               (router.moving_input_cells.contains(movingPlacementTarget(task.to)) ||
                (router.active_route_request && router.active_route_request->previous &&
                 enclosingMoveUsesPlacementFrom(router, destinationMoveCluster(*task.to))));
    };
    // Preserve the retained Landing allowance until the free mapped driver has been tried.
    // Called when the retained free search fails in visitMovingConnection().
    const auto try_occupied_retained_landing = [&](TraceRouteForward &trace_result)
    {
        if (!source_starts.empty() && placed_landing != PlacedLanding::disconnected &&
            (moving_fanout || reconnecting_moved_input ||
             (router.moving_trunks_stage && held_moved_input())))
            retained_cut_work = docking_expansions;
        else
            try_retained_landing_cut(trace_result, docking_expansions);
    };

    TraceRouteForward result;
    // Keep the mapped input LOCALs the sink can still lease.
    // Called by try_mapped_takeoff() and try_held_partial_takeoff().
    // Each pin's lease and packing reservation must be checked independently.
    const auto placed_input_pins = [&](Tile &target)
    {
        NodeMask available_pins;
        pins_for(target).for_each_set_bit([&](int pin)
        {
            if (terminal_available(target, pin))
                available_pins.setBit(pin);
            return false;
        });
        return available_pins;
    };

    // Keep the complete route under its exact driver start and mapped input pin.
    // Called by try_mapped_takeoff() and try_held_partial_takeoff().
    const auto finish_placed_takeoff = [&](Tile &target, BackwardTakeoffRoute &route)
    {
        if (!route.success || route.fragments.empty())
            return false;
        route.fragments.back() = endpoint(target, route.fragments.back().local);
        result = {};
        result.fragments = std::move(route.fragments);
        result.anchor = route.anchor_id;
        result.success = true;
        return true;
    };

    // Prove a held route using ordinary tracing and publish it only with all replacements.
    // Called by try_held_landing_joint() and try_held_jump_replacement().
    // A JUMP owns two separate masks and a JOINT owns one.
    const auto try_held_cut = [&](Tile &target, size_t &remaining, const std::vector<RouteCutNode> &cuts)
    {
        if (!remaining || stop_trace())
            return false;
        // Only the selected nodes are available to this speculative trace.
        // Restore them before checking owners or publishing any change.
        TraceRouteForward candidate;
        {
            for (const auto &cut : cuts)
                RouteEndpoints::terminalMask(*Device::current().getTile(cut.tile.x, cut.tile.y), cut.type)
                    .clearBit(cut.node);
            projecting_cut = true;
            // Restore both sides of a JUMP or the single Landing JOINT even on cancellation.
            // Called on scope exit in try_held_cut().
            // The leased nodes have distinct Tiles and masks.
            const on_return restore([&]
            {
                projecting_cut = false;
                for (const auto &cut : cuts)
                    RouteEndpoints::terminalMask(*Device::current().getTile(cut.tile.x, cut.tile.y), cut.type)
                        .setBit(cut.node);
            });
            RouteEndpoints endpoints{probe_terminal, local_probe};
            endpoints.sink_depth = &terminal_depth;
            endpoints.terminal_tiles = targets;
            endpoints.search_cancel = &stop_trace;
            candidate = visitForwardToPlacement(source_starts, endpoints, remaining, nullptr, {},
                target.coord, nullptr, nullptr, {}, RouteSearchEngine::forward_join, fixed_trace_budget, true);
        }
        remaining -= std::min(remaining, candidate.expansions_used);
        if (routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
            std::cout << std::format("HELD_CUT net=\"{}\" type={} node={} states={} success={} fragments={}\n",
                task.net_name, int(cuts.front().type), cuts.front().node, candidate.expansions_used,
                candidate.success, candidate.fragments.size());
        if (!candidate.success || stop_trace())
            return false;
        for (const auto &cut : cuts)
            if (!routeUsesNode(candidate.fragments, *Device::current().getTile(cut.tile.x, cut.tile.y),
                               cut.type, cut.node, false, false))
                return false;
        prependSourceEndpoint(candidate.fragments, *task.from, task.from_port);
        if (!commitHeldRouteReplacement(router, task, candidate.fragments, cuts))
            return false;
        result = std::move(candidate);
        suffix_leased = true;
        return true;
    };

    // Check one occupied Landing JOINT at a time against the live input reservations.
    // Called by visitMovingConnectionImpl() after a held input fails to connect.
    const auto try_held_landing_joint = [&](Tile &target, size_t &work_left, size_t allowance)
    {
        if (result.success || !allow_complete_victim || !router.route_preemption_enabled ||
            !router.canCutRoutes() || !allowance || stop_trace())
            return false;
        const auto reserved = packedInputJointReservations(target, task.to, task.to_port);
        const auto cuts = occupiedHeldLandingJoints(target, placed_input_pins(target), reserved, stop_trace);
        size_t remaining = allowance;
        cuts.for_each_set_bit([&](int joint)
        {
            return !remaining || stop_trace() ||
                   try_held_cut(target, remaining, {{target.coord, CB_NODE_JOINT, joint}});
        });
        work_left -= allowance - remaining;
        connection_event(std::format(
            "CONNECTION_END phase=held_landing_joint net=\"{}\" states_used={} success={}",
            task.net_name, allowance - remaining, result.success));
        return result.success;
    };

    // Consider only paired JUMPs seen by the trace and owned by replaceable transit routes.
    // Called by visitMovingConnectionImpl() for held trunks and Fanouts.
    // Each JUMP has distinct owners and requires a separate proof before transferring its leases.
    const auto try_held_jump_replacement = [&](Tile &target, size_t &work_left)
    {
        if (result.success || result.timed_out || occupied_jumps.empty() || !work_left ||
            stop_trace() || RouteReplacementBudget::exhausted())
            return false;
        const size_t allowance = std::min(work_left, initial_moving_placement_states);
        size_t remaining = allowance;
        for (const auto &[from, src, to, dst] : occupied_jumps)
        {
            if (!remaining || stop_trace() || RouteReplacementBudget::exhausted())
                break;
            if (!from->cb.src_busy.nodes.testBit(src) || !to->cb.dst_busy.nodes.testBit(dst))
                continue;
            const std::vector<RouteCutNode> cuts{{from->coord, CB_NODE_SRC, src}, {to->coord, CB_NODE_DST, dst}};
            if (!std::ranges::all_of(cuts, [](const RouteCutNode &cut)
                {
                    auto &tile = *Device::current().getTile(cut.tile.x, cut.tile.y);
                    const auto owners = findNetOwnersByNode(tile, cut.type, cut.node);
                    return !owners.empty() && std::ranges::none_of(owners, [&](const NetRouteRef &owner)
                    {
                        const auto &binding = owner.net->routes[owner.binding_index];
                        return bindingToTile(binding, tile) || bindingFromTile(binding, tile);
                    });
                }))
                continue;
            if (try_held_cut(target, remaining, cuts))
                break;
        }
        work_left -= allowance - remaining;
        connection_event(std::format(
            "CONNECTION_END phase=held_jump_replacement net=\"{}\" states_used={} success={}",
            task.net_name, allowance - remaining, result.success));
        return result.success;
    };

    enum class MappedTakeoffProbe
    {
        ordinary, prefer_wide, wide_only, allow_nearby, wider_after_probe,
        nearby_wider_arrivals, remote_wider_arrivals
    };
    bool wider_takeoff_untried = false;
    bool full_wider_fanout_takeoff_tried = false;
    std::optional<uint64_t> exhausted_ordinary_takeoff_revision;
    // Prove a free mapped Takeoff, retry wider first or later JUMPs, and report unfinished wider work.
    // Called for held sinks, moved inputs, distant placed Trunks and before occupied Takeoff in visitMovingConnection().
    // Each mapped input LOCAL must be checked against its driver-specific packing reservation.
    const auto try_mapped_takeoff = [&](size_t &search_work,
                                       MappedTakeoffProbe probe = MappedTakeoffProbe::ordinary,
                                       size_t hop_limit = std::numeric_limits<size_t>::max())
    {
        auto *source = mapped_driver_crossbar();
        if (!source || targets.size() != 1 || !search_work)
            return false;
        const bool remote_driver = mapped_driver_is_remote(source);
        const bool nearby_wider_arrivals = probe == MappedTakeoffProbe::nearby_wider_arrivals;
        const bool remote_wider_arrivals = probe == MappedTakeoffProbe::remote_wider_arrivals;
        const bool wider_arrival_probe = nearby_wider_arrivals || remote_wider_arrivals;
        if ((nearby_wider_arrivals && remote_driver) || (remote_wider_arrivals && !remote_driver) ||
            (wider_arrival_probe && stop_trace()) ||
            (!remote_driver && !wider_arrival_probe && probe != MappedTakeoffProbe::wide_only &&
             probe != MappedTakeoffProbe::allow_nearby))
            return false;
        auto &target = *targets.front();
        NodeMask output;
        for (const auto &start : source_starts)
            output.setBit(std::get<1>(start));
        const std::array takeoffs{FixedDriverTakeoff{source, output}};
        const bool wide_takeoff = remote_wider_arrivals || probe == MappedTakeoffProbe::wider_after_probe ||
            ((probe == MappedTakeoffProbe::prefer_wide || probe == MappedTakeoffProbe::wide_only ||
              nearby_wider_arrivals) &&
             placedTakeoffNeedsExtraOvershoot(takeoffs.front(), target.coord, task.fanout));
        if ((probe == MappedTakeoffProbe::wide_only || nearby_wider_arrivals) && !wide_takeoff)
            return false;
        const bool short_trunk_probe = hop_limit != std::numeric_limits<size_t>::max();
        const bool wider_fanout_takeoff = moving_fanout && wide_takeoff && !short_trunk_probe && !wider_arrival_probe;
        if (wider_fanout_takeoff && full_wider_fanout_takeoff_tried)
            return false;
        const bool full_ordinary_takeoff = task.fanout && !wide_takeoff && !short_trunk_probe &&
            !wider_arrival_probe && search_work >= full_search_states_per_hop;
        if (full_ordinary_takeoff && exhausted_ordinary_takeoff_revision == fpga::routeMutationRevision())
        {
            connection_event(std::format(
                "CONNECTION_SKIP phase=source_backward reason=unchanged_takeoff_exhausted net=\"{}\"",
                task.net_name));
            return false;
        }
        const RouteTaskTiming timing("mapped Takeoff", task.net_name);
        const auto available_pins = placed_input_pins(target);
        auto index = router.backwardResolveIndex(target.coord, radius);
        const auto reserved = fpga::packedInputJointReservations(target, task.to, task.to_port);
        if (wider_arrival_probe)
        {
            const size_t before = search_work;
            const bool shallow_suffix = hop_limit != std::numeric_limits<size_t>::max();
            const size_t suffix_hops = shallow_suffix ? hop_limit : placed_takeoff_probe_depth;
            const size_t suffix_states = remote_wider_arrivals ? 2 * full_search_states_per_hop
                : shallow_suffix ? 3 * full_search_states_per_hop / 2 : full_search_states_per_hop / 2;
            const size_t ingress_states = shallow_suffix && !remote_wider_arrivals
                ? full_search_states_per_hop / 2 : full_search_states_per_hop;
            auto route = visitPlacedTakeoffArrivals(source_starts, target, available_pins, reserved,
                index, search_work, stop_trace, PlacedTakeoffArrivalPass::wider_corridor,
                suffix_hops, suffix_states, ingress_states);
            connection_event(std::format(
                "CONNECTION_END phase={} net=\"{}\" states_used={} success={}",
                remote_wider_arrivals ? "source_remote_fanout_arrivals" : "source_nearby_wider_arrivals",
                task.net_name, before - search_work, route.success));
            return finish_placed_takeoff(target, route);
        }
        RouteEndpoints endpoints;
        endpoints.search_cancel = &stop_trace;
        endpoints.placement_allowed = [](Tile &) { return false; };
        TraceRouteBackward backward;
        backward.docking = &endpoints;
        backward.fixed_driver_tiles = takeoffs;
        backward.fixed_driver_position = source->coord;
        backward.engine = RouteSearchEngine::backward_join;
        if (short_trunk_probe)
            search_work = std::min(search_work, initial_moving_placement_states);
        const size_t allowance = std::min(search_work, full_search_states_per_hop);
        // A later Forward pass can leave this same full Backward Takeoff scheduled again.
        full_wider_fanout_takeoff_tried |= wider_fanout_takeoff && allowance == full_search_states_per_hop;
        const bool wider_first_jump = task.fanout && !short_trunk_probe && !wide_takeoff &&
            remote_driver && placedTakeoffNeedsExtraOvershoot(takeoffs.front(), target.coord, task.fanout);
        const bool reserve_wider = held_route_overshoot_tiles > route_overshoot_tiles &&
            (wider_first_jump || (held_fanout && !short_trunk_probe && !wide_takeoff && remote_driver));
        const size_t wider_work = reserve_wider ? allowance / 2 : 0;
        size_t remaining = allowance - wider_work;
        bool wider_anchor_seen = wider_first_jump;
        backward.overshoot = wide_takeoff
            ? RouteOvershoot{.tiles = held_route_overshoot_tiles}
            : RouteOvershoot{.wider_anchor_seen = &wider_anchor_seen};
        const size_t ingress_limit = short_trunk_probe ? full_search_states_per_hop / 8 : allowance;
        backward.max_expansions = std::min(allowance, ingress_limit);
        backward.moving_work_left = &remaining;
        auto route = backward.visitBackward(target, available_pins, source->coord, index, nullptr, nullptr,
                                  reserved, nullptr, hop_limit, ingress_limit);
        const bool narrow_limit_reached = route.expansion_limit_reached;
        remaining += wider_work;
        if (!route.success && !stop_trace())
        {
            const size_t available = short_trunk_probe
                ? search_work - (allowance - remaining) : remaining;
            // A later wider JUMP can need a retry even without reserved first-JUMP work.
            const bool wider_suffix = short_trunk_probe ||
                (!wider_first_jump && held_fanout && wider_anchor_seen);
            if ((wider_first_jump || wider_suffix) && available)
            {
                size_t wider_remaining = available;
                const auto pass = wider_suffix ? PlacedTakeoffArrivalPass::wider_corridor
                    : PlacedTakeoffArrivalPass::wider_first_jump;
                const size_t suffix_hops = short_trunk_probe ? placed_takeoff_probe_depth
                    : placed_takeoff_probe_depth - 1;
                route = visitPlacedTakeoffArrivals(source_starts, target, available_pins, reserved,
                    index, wider_remaining, stop_trace, pass, suffix_hops);
                const size_t used = available - wider_remaining;
                if (short_trunk_probe)
                    search_work -= used;
                else
                    remaining = wider_remaining;
                connection_event(std::format(
                    "CONNECTION_END phase=source_wider_arrivals net=\"{}\" states_used={} wider_suffix={} success={}",
                    task.net_name, used, wider_suffix, route.success));
            }
        }
        const size_t wider_retry_allowance = remaining;
        const bool retry_with_overshoot = !short_trunk_probe && !route.success && wider_anchor_seen &&
            remaining && !stop_trace();
        if (retry_with_overshoot)
        {
            backward.overshoot = {.tiles = held_route_overshoot_tiles};
            backward.max_expansions = remaining;
            // The wider corridor admits additional arrivals. Give each forward
            // join the short probe allowance so later DSTs can still be tried.
            route = backward.visitBackward(target, available_pins, source->coord, index, nullptr, nullptr, reserved, nullptr,
                                 hop_limit, full_search_states_per_hop / 8);
        }
        wider_takeoff_untried = !route.success && wider_anchor_seen &&
            ((!retry_with_overshoot && (short_trunk_probe || !remaining)) ||
             (reserve_wider && !remaining && wider_retry_allowance < allowance));
        // A later phase may try the same endpoints again with the full allowance.
        // Keep retries available after a cutoff or a change in the live route leases.
        if (full_ordinary_takeoff && !route.success && !narrow_limit_reached &&
            !route.expansion_limit_reached && !wider_takeoff_untried && remaining && !stop_trace())
            exhausted_ordinary_takeoff_revision = fpga::routeMutationRevision();
        search_work -= allowance - remaining;
        connection_event(std::format(
            "CONNECTION_END phase=source_backward net=\"{}\" states_used={} wide_takeoff={} wider_retry={} success={} wider_untried={}",
            task.net_name, allowance - remaining, wide_takeoff, retry_with_overshoot, route.success,
            wider_takeoff_untried));
        return finish_placed_takeoff(target, route);
    };

    bool placed_takeoff_tried = false;
    if (probe_distant_input_backward && placed_landing != PlacedLanding::disconnected)
    {
        if (stop_trace() || !try_mapped_takeoff(docking_expansions, MappedTakeoffProbe::wider_after_probe))
            return false;

        result_starts = &source_starts;
        result_prefixes = &source_prefixes;
    }

    if (nearby_wider_only)
    {
        gather_source_starts();
        size_t work = full_search_states_per_hop / 4;
        if (!try_mapped_takeoff(work, MappedTakeoffProbe::nearby_wider_arrivals))
            return false;
        result_starts = &source_starts;
        result_prefixes = &source_prefixes;
    }
    if (!result.success && placed_landing == PlacedLanding::may_reach_start)
    {
        result = trace(try_driver_before_deep_retained ? "retained_nearby" : retained_phase, anchors, prefixes,
                       try_driver_before_deep_retained || probe_nearby_retained || retained_anchor_only);
        if (try_driver_before_deep_retained && !result.success && !result.cancelled)
        {
            placed_takeoff_tried = true;
            // Finish the wider placed proof before the deep retained trace can spend more work.
            if (try_mapped_takeoff(docking_expansions) ||
                (wider_takeoff_untried &&
                 try_mapped_takeoff(forward_expansions_left, MappedTakeoffProbe::wider_after_probe)))
            {
                result_starts = &source_starts;
                result_prefixes = &source_prefixes;
            }
            else if (!probe_nearby_retained)
                result = trace(retained_phase, anchors, prefixes, false, std::move(result));
        }
    }
    else if (!result.success)
    {
        result = trace(retained_phase, anchors, prefixes, true);
        if (!result.success && !result.cancelled)
            try_occupied_retained_landing(result);
    }
    if (retained_anchor_only && !result.success)
        return false;

    // Try a remote held Fanout's mapped first arrivals before tracing the retained branches deeply.
    // Called after the shallow retained passes in visitMovingConnectionImpl().
    const auto try_held_driver_arrivals = [&]
    {
        const bool remote_trunk_input = bound_held_trunk_fanout && all_starts_remote(anchors);
        if ((!moving_fanout && !remote_trunk_input) || targets.size() != 1 || anchors.empty() ||
            !docking_expansions ||
            !router.moving_input_cells.contains(movingPlacementTarget(task.to)))
            return false;
        const auto *current_route = findBoundRoute(task.net, task.from, task.to, task.from_port,
                                                  task.to_port, task.net_name);
        if (remote_trunk_input)
        {
            if (current_route && !current_route->empty())
                return false;
        }
        else if (!current_route || current_route->empty() || routeIsComplete(*current_route))
            return false;
        if (!source_gathered)
        {
            gather_source_starts();
            source_gathered = true;
        }
        if (source_starts.empty() || std::ranges::any_of(source_starts, [&](const auto &start)
            {
                return withinSearchWindow(std::get<0>(start)->coord, sink_aim,
                                          fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
            }))
            return false;

        auto &target = *targets.front();
        auto index = router.backwardResolveIndex(target.coord, radius);
        const auto pins = placed_input_pins(target);
        const auto reserved = fpga::packedInputJointReservations(target, task.to, task.to_port);
        const size_t before = docking_expansions;
        const auto pass = remote_trunk_input ? PlacedTakeoffArrivalPass::wider_corridor
                                             : PlacedTakeoffArrivalPass::in_corridor;
        const size_t hop_limit = remote_trunk_input ? 2 * placed_takeoff_probe_depth
                                                    : placed_takeoff_probe_depth;
        const size_t work_limit = remote_trunk_input ? initial_moving_placement_states
                                                     : full_search_states_per_hop / 2;
        auto route = visitPlacedTakeoffArrivals(source_starts, target, pins, reserved, index,
            docking_expansions, stop_trace, pass, hop_limit, work_limit);
        connection_event(std::format(
            "CONNECTION_END phase=source_held_arrivals net=\"{}\" states_used={} success={}",
            task.net_name, before - docking_expansions, route.success));
        return finish_placed_takeoff(target, route);
    };
    if (!result.success && !result.cancelled && !result.timed_out && try_held_driver_arrivals())
    {
        result_starts = &source_starts;
        result_prefixes = &source_prefixes;
    }

    bool source_nearby_tried = false;
    bool tried_held_remote_takeoff = false;
    size_t remote_landing_work = 0;
    if (probe_nearby_retained && placed_landing == PlacedLanding::may_reach_start &&
        !result.success && !result.cancelled)
    {
        if (probe_nearby_source || immediate_moved_input)
        {
            // Try a free one-JUMP Takeoff before the deeper retained search.
            if (!source_gathered)
            {
                gather_source_starts();
                source_gathered = true;
            }
            if (!source_starts.empty())
            {
                auto nearby = trace("source_nearby", source_starts, source_prefixes, true);
                source_nearby_tried = true;
                if (nearby.success || nearby.cancelled)
                {
                    result = std::move(nearby);
                    result_starts = &source_starts;
                    result_prefixes = &source_prefixes;
                }
            }
        }
        const bool retained_on_sink = targets.size() == 1 &&
            std::ranges::any_of(anchors, [&](const auto &start)
            {
                const auto [tile, dst, type] = start;
                return tile == targets.front() && type == CB_NODE_DST &&
                       tile->cb.dst_busy.nodes.testBit(dst);
            });
        // Try shallow returns and the fixed driver before a deep return to the sink Crossbar.
        // Called after the short approaches to other retained Crossbars are exhausted.
        const auto join_same_crossbar = [&]
        {
            const bool can_try_driver = probe_nearby_source && retained_on_sink &&
                mapped_driver_is_remote(mapped_driver_crossbar()) &&
                docking_expansions >= 2 * full_search_states_per_hop;
            if (can_try_driver)
            {
                if (join_retained_landing(result, RetainedLandingProbe::short_same_crossbar))
                    return true;
                if (!stop_trace() && docking_expansions >= full_search_states_per_hop)
                {
                    placed_takeoff_tried = true;
                    if (try_mapped_takeoff(docking_expansions))
                    {
                        result_starts = &source_starts;
                        result_prefixes = &source_prefixes;
                        return true;
                    }
                }
            }
            return join_retained_landing(result, RetainedLandingProbe::same_crossbar);
        };
        // With preemption disabled a disconnected input cannot use any retained detour.
        // Check each reachable node once before enumerating paths through the same JOINTs.
        const bool check_free_input = !result.success && !result.cancelled && probe_nearby_source &&
            held_input_placement && !router.route_preemption_enabled && !anchors.empty() && docking_expansions;
        bool landing_component_spent = false;
        // Check whether any retained branch or driver can reach the input.
        // Called once in visitMovingConnectionImpl() before or after the shallow return probes.
        const auto check_component = [&]
        {
            const size_t before = docking_expansions;
            placed_landing = check_placed_landing();
            landing_component_spent = before - docking_expansions >= full_search_states_per_hop;
        };
        if (check_free_input)
        {
            check_component();
            if (placed_landing == PlacedLanding::disconnected)
                return false;
        }
        if (!result.success && !result.cancelled)
            join_retained_landing(result, RetainedLandingProbe::short_detour);
        if (!result.success && !result.cancelled && reconnecting_moved_output &&
            router.route_preemption_enabled)
        {
            if (try_mapped_takeoff(docking_expansions, MappedTakeoffProbe::nearby_wider_arrivals,
                                   placed_takeoff_probe_depth - 1))
            {
                result_starts = &source_starts;
                result_prefixes = &source_prefixes;
            }
        }
        if (!result.success && !result.cancelled && !join_same_crossbar())
        {
            if (!check_free_input && probe_nearby_source && !anchors.empty() && docking_expansions)
                check_component();

            bool joined_placed_takeoff = false;
            if (placed_landing != PlacedLanding::disconnected && task.fanout && held_moved_input())
            {
                if (router.moving_trunks_stage)
                    joined_placed_takeoff = try_mapped_takeoff(docking_expansions);
                else if (moving_fanout && nearby_landing_exhausted &&
                         mapped_driver_is_remote(mapped_driver_crossbar()) &&
                         docking_expansions >= full_search_states_per_hop)
                {
                    // Use the existing wider Takeoff proof before the deep retained scan.
                    tried_held_remote_takeoff = true;
                    joined_placed_takeoff = try_mapped_takeoff(docking_expansions, MappedTakeoffProbe::wide_only);
                }
            }
            auto *placed_driver = mapped_driver_crossbar();
            const bool free_top_level_probe = router.active_route_request &&
                !router.active_route_request->previous && !router.route_preemption_enabled;
            if (!joined_placed_takeoff && relocating_fanout && free_top_level_probe &&
                landing_component_spent && placed_landing == PlacedLanding::may_reach_start &&
                !placed_takeoff_tried && mapped_driver_is_remote(placed_driver))
            {
                // Check the remote driver's free wider exit with its reserved Landing work.
                joined_placed_takeoff = try_mapped_takeoff(driver_landing_reserve,
                                                         MappedTakeoffProbe::wide_only);
            }

            auto *placed_takeoff_work = moving_fanout && protected_endpoint ? &driver_takeoff_allowance
                : free_top_level_probe ? &driver_landing_reserve : nullptr;
            if (!joined_placed_takeoff && nearby_landing_retried_wider &&
                placed_landing != PlacedLanding::disconnected && !placed_takeoff_tried &&
                placed_takeoff_work && *placed_takeoff_work && placed_driver && !mapped_driver_is_remote(placed_driver))
            {
                // Check the mapped driver with its reserved work before a deep scan of the retained branches.
                placed_takeoff_tried = true;
                joined_placed_takeoff = (placed_takeoff_work == &driver_landing_reserve &&
                    try_mapped_takeoff(*placed_takeoff_work, MappedTakeoffProbe::nearby_wider_arrivals)) ||
                    try_mapped_takeoff(*placed_takeoff_work, MappedTakeoffProbe::allow_nearby);
            }
            if (joined_placed_takeoff)
            {
                result_starts = &source_starts;
                result_prefixes = &source_prefixes;
            }
            else if (placed_landing != PlacedLanding::may_reach_start)
            {
                const auto *current = findBoundRoute(task.net, task.from, task.to, task.from_port,
                                                     task.to_port, task.net_name);
                const bool held_remote_fanout = task.fanout && allow_complete_victim &&
                    router.route_preemption_enabled && router.fanout_preemption_enabled &&
                    router.canCutRoutes() && targets.size() == 1 && !source_starts.empty() &&
                    (!current || current->empty()) &&
                    router.moving_input_cells.contains(movingPlacementTarget(task.to)) &&
                    std::ranges::none_of(source_starts, [&](const auto &start)
                    {
                        return withinSearchWindow(std::get<0>(start)->coord, sink_aim,
                                                  fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
                    });
                if (!held_remote_fanout)
                    try_occupied_retained_landing(result);
                else if (!try_retained_landing_cut(result, docking_expansions, LandingCutPass::short_routes) &&
                         !stop_trace())
                {
                    const size_t allowance = std::min(docking_expansions / 2, full_search_states_per_hop / 4);
                    size_t driver_work = allowance;
                    if (driver_work)
                    {
                        const RouteReplacementBudget replacement_budget(allowance, RouteReplacementBudget::Limit::cap);
                        const bool routed = probePlacedDriverLanding(router, task, &driver_work);
                        docking_expansions -= allowance - driver_work;
                        connection_event(std::format(
                            "CONNECTION_END phase=source_occupied_landing net=\"{}\" states_used={} success={}",
                            task.net_name, allowance - driver_work, routed));
                        if (routed)
                            return true;
                    }
                    try_retained_landing_cut(result, docking_expansions, LandingCutPass::reverse_routes);
                }
            }
            else
            {
                // A retained DST outside the nearby radius can offer free Landing
                // after the nearby reverse search spends its work or needs wider bounds.
                const bool nested_request = router.active_route_request &&
                                            router.active_route_request->previous;
                const bool remote_landing_first = relocating_fanout &&
                    ((free_top_level_probe && (nearby_landing_retried_wider || nearby_landing_exhausted)) ||
                     (nested_request && nearby_landing_exhausted));
                const bool nearby_first = probe_nearby_source && !remote_landing_first &&
                    has_near_and_remote_anchors();
                const bool remote_branches_only = probe_nearby_source && !source_starts.empty() &&
                    !anchors.empty() && std::ranges::all_of(anchors, [&](const auto &start)
                    {
                        const auto [anchor, node, kind] = start;
                        return kind == CB_NODE_DST && std::ranges::none_of(targets, [&](const Tile *tile)
                        {
                            return tile && withinSearchWindow(anchor->coord, tile->coord,
                                                              retained_landing_radius);
                        });
                    });
                // Give the selected remote Landing its turn if Forward would reserve all remaining work.
                const bool remote_before_reserve = remote_landing_first && !remote_branches_only &&
                    docking_expansions && docking_expansions <= full_search_states_per_hop;
                const bool joined_remote = remote_before_reserve &&
                    join_retained_landing(result, RetainedLandingProbe::remote);
                // Keep the remaining work for the Forward suffix after the selected reverse probe.
                const size_t forward_landing = std::min(docking_expansions, full_search_states_per_hop);
                docking_expansions -= forward_landing;
                const bool joined = joined_remote || join_retained_landing(result, resume_retained_prefix
                    ? RetainedLandingProbe::partial_trunk : RetainedLandingProbe::typed) ||
                    (!remote_before_reserve && !nearby_first && !remote_branches_only &&
                     join_retained_landing(result, RetainedLandingProbe::remote));
                docking_expansions += forward_landing;
                const bool check_remote_takeoff = relocating_fanout && free_top_level_probe &&
                    landing_component_spent && has_near_and_remote_anchors();
                if (!joined && !placed_takeoff_tried &&
                    (try_mapped_takeoff(driver_landing_reserve, MappedTakeoffProbe::nearby_wider_arrivals) ||
                     (check_remote_takeoff &&
                      try_mapped_takeoff(driver_landing_reserve, MappedTakeoffProbe::remote_wider_arrivals,
                                         3 * placed_takeoff_probe_depth / 2))))
                {
                    result_starts = &source_starts;
                    result_prefixes = &source_prefixes;
                }
                if (!result.success && !result.cancelled && task.fanout && held_trunk_input && retained_on_sink)
                {
                    try_retained_landing_cut(result, docking_expansions, LandingCutPass::paired_routes);
                    paired_landing_checked = true;
                }
                if (!joined && !result.success)
                {
                    const size_t cut_allowance = !anchors.empty() &&
                        router.route_preemption_enabled && router.fanout_preemption_enabled && router.canCutRoutes()
                        ? std::min(docking_expansions, full_search_states_per_hop / 4) : 0;
                    const size_t free_allowance = docking_expansions - cut_allowance;
                    const size_t remote_allowance = remote_branches_only
                        ? free_allowance - std::min(free_allowance, forward_landing)
                        : nearby_first ? std::min(free_allowance, full_search_states_per_hop) : 0;
                    docking_expansions -= cut_allowance + remote_allowance;
                    result = trace("retained_tree", anchors, prefixes, false, std::move(result));
                    const bool spent_free_landing = !docking_expansions && landing_budget_exhausted;
                    if (remote_branches_only)
                        remote_landing_work = remote_allowance + std::exchange(docking_expansions, 0);
                    else
                        docking_expansions += remote_allowance;
                    if (nearby_first && !result.success && !result.timed_out)
                        join_retained_landing(result, RetainedLandingProbe::remote);
                    docking_expansions += cut_allowance;
                    if (!result.success && !result.timed_out && cut_allowance &&
                        (!result.cancelled || result.budget_exhausted ||
                         (spent_free_landing && !InputRepairBudget::stopped())))
                        try_occupied_retained_landing(result);
                }
            }
        }
    }

    const bool retained_takeoff_allowed = !result.cancelled;
    if (!result.success && retained_takeoff_allowed && !retained_cut_work)
        try_takeoff(anchors, result, false);

    forward_expansions_left += driver_takeoff_allowance;
    const bool retained_limit_reached = task.fanout && result.budget_exhausted;
    const bool remote_moved_input = reconnecting_moved_input && !anchors.empty() &&
        mapped_driver_is_remote(mapped_driver_crossbar());
    const bool retained_landing_exhausted = (task.fanout || remote_moved_input) && landing_budget_exhausted;
    // A displaced output can have no surviving trunk after its driver moves.
    // The enclosing move still holds its endpoint in that case.
    const bool sink_held_by_parent = !result.success &&
        (protected_endpoint ||
         (task.fanout && !has_relocation_fallback && router.active_route_request &&
          enclosingMoveUsesPlacementFrom(router, destinationMoveCluster(*task.to), true)));
    // A bounded placed probe can trace past the first JUMP using its reserved work.
    const bool immediate_source_only = retained_limit_reached && !driver_takeoff_allowance &&
                                       !sink_held_by_parent && !protected_endpoint;
    if (!result.success &&
        (placed_landing != PlacedLanding::disconnected || reconnecting_moved_input ||
         (router.route_preemption_enabled && router.canCutRoutes())) &&
        (!result.cancelled || retained_limit_reached || retained_landing_exhausted) &&
        !result.timed_out &&
        !router.routeStageSearchCancelled() &&
        (!immediate_source_only || !source_nearby_tried))
    {
        if (!source_gathered)
            gather_source_starts();
        // A second Takeoff starts at the output LOCAL and reaches different
        // Landing approaches than the retained branches.
        if (task.fanout)
            docking_expansions = share_placed_landing
                ? docking_expansions + driver_landing_reserve : landing_allowance;
        size_t occupied_takeoff_landing = !immediate_source_only && !source_starts.empty() &&
            router.route_preemption_enabled && router.canCutRoutes()
            ? std::min(docking_expansions, full_search_states_per_hop / 4) : 0;
        docking_expansions -= occupied_takeoff_landing;
        landing_budget_exhausted = false;
        const auto *source_crossbar = mapped_driver_crossbar();
        const bool single_remote_connection = mapped_driver_is_remote(source_crossbar);
        const bool nearby_held_takeoff = source_crossbar && targets.size() == 1 &&
            !single_remote_connection && (immediate_moved_input || (protected_endpoint && anchors.empty()));
        // Reaching a retained DST gives a branch a chance to route. A separate
        // free Takeoff from the driver cannot cross that DST's existing lease.
        const bool check_fanout_takeoff = probe_nearby_source && source_crossbar && !sink_held_by_parent;
        const auto source_landing = placed_landing != PlacedLanding::disconnected &&
            ((sink_held_by_parent && single_remote_connection) || check_fanout_takeoff) && docking_expansions
            ? check_placed_landing(source_crossbar, !single_remote_connection) : placed_landing;
        const bool free_source_disconnected = source_landing == PlacedLanding::disconnected;
        const bool free_forward_disconnected = free_source_disconnected ||
            source_landing == PlacedLanding::forward_disconnected;
        // A spent retained search cannot cancel the driver's reserved occupied Takeoff.
        if (free_forward_disconnected)
            result = {};
        // Check short detours only when the sink's Landing range is within reach.
        constexpr int short_trunk_hops = 4;
        const bool displaced_output_trunk = forward_probe == MovingForwardProbe::displaced_output_trunk;
        const bool nearby_displaced_trunk = displaced_output_trunk && !task.fanout &&
            anchors.empty() && single_remote_connection &&
            withinSearchWindow(source_crossbar->coord, targets.front()->coord,
                               2 * ROUTE_DIRECTION_SWITCH_DISTANCE);
        const bool distant_placed_trunk = (routing_trunk || displaced_output_trunk) &&
            !task.fanout && anchors.empty() &&
            has_relocation_fallback && !protected_endpoint && single_remote_connection &&
            (displaced_output_trunk || !router.active_route_request || !router.active_route_request->previous) &&
            !withinSearchWindow(source_crossbar->coord, targets.front()->coord,
                                2 * ROUTE_DIRECTION_SWITCH_DISTANCE);
        if (distant_placed_trunk && !free_source_disconnected && !stop_trace() &&
            shortTakeoffCanReachLanding(router, source_starts, targets, short_trunk_hops))
            try_mapped_takeoff(docking_expansions, MappedTakeoffProbe::ordinary, short_trunk_hops);

        const int short_takeoff_hops = movingSourceSearchDepth();
        if (!result.success && (nearby_held_takeoff || sink_held_by_parent || check_fanout_takeoff ||
                                remote_moved_input) &&
            !free_source_disconnected && (nearby_held_takeoff ||
             shortTakeoffCanReachLanding(router, source_starts, targets, short_takeoff_hops)))
        {
            // Use this probe to check the wider JUMP observed at the narrow limit.
            auto takeoff_probe = MappedTakeoffProbe::ordinary;
            if (nearby_held_takeoff)
                takeoff_probe = MappedTakeoffProbe::allow_nearby;
            else if (wider_takeoff_untried)
                takeoff_probe = MappedTakeoffProbe::wider_after_probe;
            // A held input can use Forward work for its separate Takeoff after retained Landing stops.
            auto &takeoff_work = remote_moved_input && retained_landing_exhausted
                ? forward_expansions_left : docking_expansions;
            const bool joined = (!placed_takeoff_tried || wider_takeoff_untried) &&
                try_mapped_takeoff(takeoff_work, takeoff_probe);
            if (!joined && sink_held_by_parent && task.fanout)
                result = trace("source_short_detour", source_starts, source_prefixes,
                               false, {}, short_takeoff_hops);
        }
        // Use the held input's remaining Forward work for a wider Takeoff the narrow proof could not try.
        if (remote_moved_input && wider_takeoff_untried && !free_source_disconnected &&
            !result.success && !stop_trace())
            try_mapped_takeoff(forward_expansions_left, MappedTakeoffProbe::wider_after_probe);

        // Check a paired arrival or an occupied JOINT at the placed input LOCAL.
        // Called before a remote placed driver probes occupied Landing.
        // Each available LOCAL has its own compact Landing entries and packed reservations.
        const auto has_occupied_landing = [&](bool paired)
        {
            auto &tile = *targets.front();
            const auto reserved = fpga::packedInputJointReservations(tile, task.to, task.to_port);
            const auto incoming = incomingDstMaskForRouteTile(tile);
            return pins_for(tile).for_each_set_bit([&](int pin)
            {
                return terminal_available(tile, pin) &&
                    std::ranges::any_of(localSearchEntries(*tile.cb_type, pin), [&](const auto &entry)
                    {
                        const bool busy_dst = tile.cb.dst_busy.nodes.testBit(entry.dst);
                        return incoming.testBit(entry.dst) &&
                            (paired ? busy_dst : !busy_dst &&
                                (tile.cb.joint_busy.nodes.testBit(entry.joint) ||
                                 tile.cb.joint_busy.nodes.testBit(entry.joint2))) &&
                            terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2, reserved);
                    });
            });
        };
        const bool held_fanout_without_free_ingress = task.fanout &&
            router.moving_trunks_stage &&
            router.fanout_preemption_enabled && free_forward_disconnected &&
            (router.moving_input_cells.contains(movingSourcePlacementOwner(task.from)) ||
             router.moving_input_cells.contains(movingPlacementTarget(task.to)));
        const bool held_trunk_without_free_ingress = probe_held_input_trunk && free_forward_disconnected;
        const bool held_destination_without_free_ingress = task.fanout &&
            router.route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX &&
            router.fanout_preemption_enabled && held_fanout && free_forward_disconnected;
        const bool held_trunk = anchors.empty() && (protected_endpoint || distant_placed_trunk);
        if (!result.success && single_remote_connection && allow_complete_victim &&
            occupied_takeoff_landing && !stop_trace() &&
            (((held_fanout_without_free_ingress || held_trunk_without_free_ingress) &&
              has_occupied_landing(true)) ||
             ((held_trunk || held_destination_without_free_ingress) && has_occupied_landing(false))))
        {
            const size_t before = occupied_takeoff_landing;
            const bool routed = probePlacedDriverLanding(router, task, &occupied_takeoff_landing);
            connection_event(std::format(
                "CONNECTION_END phase=source_occupied_landing net=\"{}\" states_used={} success={}",
                task.net_name, before - occupied_takeoff_landing, routed));
            if (routed)
                return true;
        }
        const bool immediate_source_probe = immediate_source_only ||
            (reconnecting_moved_input && placed_landing == PlacedLanding::disconnected);
        const bool remote_held_trunk = protected_endpoint && !task.fanout && anchors.empty() &&
            single_remote_connection && !withinSearchWindow(source_crossbar->coord, targets.front()->coord,
                                                           2 * ROUTE_DIRECTION_SWITCH_DISTANCE);
        const bool trace_held_driver = remote_held_trunk || displaced_output_trunk ||
            (task.fanout && (held_fanout || held_moved_input()));
        // Only a legal cut can bridge a proven disconnection. Keep the immediate
        // Takeoff probe available to a moved input that still owns its endpoint.
        const bool can_probe_cut = trace_held_driver && allow_complete_victim &&
            router.route_preemption_enabled && router.canCutRoutes();
        if (!result.success && (!free_forward_disconnected || immediate_source_probe || can_probe_cut) &&
            (!sink_held_by_parent || !router.routeStageSearchCancelled()))
        {
            const bool immediate = immediate_source_probe && !can_probe_cut;
            result = trace(immediate ? "source_nearby" : "source_exit", source_starts, source_prefixes,
                           immediate, {}, fixed_trace_budget, trace_held_driver);
        }
        if (remote_held_trunk && free_forward_disconnected)
            try_held_landing_joint(*targets.front(), forward_expansions_left,
                                   3 * forward_expansions_left / 4);
        // Try the known wider first JUMP before moving this trunk's nearby sink.
        if (nearby_displaced_trunk && !result.success && !result.timed_out &&
            !free_source_disconnected && !stop_trace())
            try_mapped_takeoff(docking_expansions, MappedTakeoffProbe::wide_only);
        if (remote_held_trunk)
            try_held_jump_replacement(*targets.front(), docking_expansions);
        if (distant_placed_trunk && !result.success && !result.timed_out &&
            !free_source_disconnected && docking_expansions && !stop_trace())
        {
            auto &target = *targets.front();
            auto index = router.backwardResolveIndex(target.coord, radius);
            const auto reserved = fpga::packedInputJointReservations(target, task.to, task.to_port);
            const size_t before = docking_expansions;
            // Leave room for the physical span and one local detour within the same state allowance.
            const size_t distance = routeSquareDistance(source_crossbar->coord, target.coord);
            constexpr size_t direction_window = ROUTE_DIRECTION_SWITCH_DISTANCE;
            const size_t span_hops = (distance + direction_window - 1) / direction_window;
            const size_t suffix_hops = placed_takeoff_probe_depth +
                std::max(placed_takeoff_probe_depth, span_hops);
            const auto pins = placed_input_pins(target);
            auto route = visitPlacedTakeoffArrivals(source_starts, target, pins, reserved,
                index, docking_expansions, stop_trace, PlacedTakeoffArrivalPass::wider_corridor,
                suffix_hops, 3 * full_search_states_per_hop / 2, full_search_states_per_hop / 2);
            connection_event(std::format(
                "CONNECTION_END phase=source_remote_wider_arrivals net=\"{}\" suffix_hops={} states_used={} success={}",
                task.net_name, suffix_hops, before - docking_expansions, route.success));
            finish_placed_takeoff(target, route);
        }
        if (!result.success && !result.timed_out && !stop_trace() &&
            moving_fanout && !tried_held_remote_takeoff)
        {
            const bool displaced_output = forward_probe == MovingForwardProbe::before_endpoint_relocation &&
                router.moving_input_cells.contains(movingSourcePlacementOwner(task.from));
            const bool held_input = held_moved_input();
            // The Forward Landing limit can leave a nearby input's free Takeoff untried.
            if (held_input && !docking_expansions && landing_budget_exhausted &&
                !free_source_disconnected && !single_remote_connection)
                try_mapped_takeoff(forward_expansions_left, MappedTakeoffProbe::allow_nearby);
            else if (displaced_output)
                try_mapped_takeoff(forward_expansions_left, MappedTakeoffProbe::wide_only);
            else if (held_input)
                try_mapped_takeoff(docking_expansions, MappedTakeoffProbe::wide_only);
            else if (relocating_fanout && wider_takeoff_untried && !free_source_disconnected)
                try_mapped_takeoff(forward_expansions_left, MappedTakeoffProbe::wider_after_probe);
        }
        result_starts = &source_starts;
        result_prefixes = &source_prefixes;
        const bool free_landing_spent = !docking_expansions && landing_budget_exhausted;
        docking_expansions += occupied_takeoff_landing;
        // The free tree trace can spend its Landing allowance before checking a
        // busy branch exit. Use the fixed driver's remaining work for that proof.
        const bool missed_branch_takeoff = moving_fanout && forward_probe == MovingForwardProbe::normal &&
            retained_landing_exhausted && !retained_takeoff_allowed && !result.cancelled &&
            !anchors.empty() && docking_expansions;
        const bool check_branch_takeoff = (retained_cut_work && retained_takeoff_allowed) || missed_branch_takeoff;
        // The free tree can exhaust its Forward share while the held input still has
        // Landing work. Spend remaining driver work only on first arrivals reached
        // by the completed reverse check. The driver bounds need not cover every branch.
        const bool check_held_branch = !check_branch_takeoff && moving_fanout && protected_endpoint &&
            retained_limit_reached && !retained_takeoff_allowed && !result.cancelled && checked_takeoff_source &&
            takeoff_suffix_revision == fpga::routeMutationRevision() && docking_expansions;
        // Fixed recovery can reach this point without the held input's Landing pass.
        // Use the driver's unspent work to prove the final JUMP from a retained branch.
        const bool check_fixed_landing = !retained_cut_work && moving_fanout && !held_fanout &&
            forward_probe == MovingForwardProbe::normal && allow_complete_victim &&
            !result.cancelled && !anchors.empty() && docking_expansions;
        if (!result.success && !result.timed_out && !stop_trace() &&
            ((retained_cut_work && try_retained_landing_cut(result, retained_cut_work)) ||
             (check_fixed_landing && try_retained_landing_cut(result, docking_expansions, LandingCutPass::paired_routes)) ||
             ((check_branch_takeoff || check_held_branch) &&
              try_takeoff(anchors, result, false, false, check_held_branch))))
        {
            result_starts = &anchors;
            result_prefixes = &prefixes;
        }

        if (!immediate_source_only && !result.success && !result.timed_out &&
            !router.routeStageSearchCancelled() && !InputRepairBudget::stopped())
        {
            const bool can_continue_takeoff = !result.cancelled ||
                (free_landing_spent && occupied_takeoff_landing);
            // The wider free proof uses Forward work independently of the occupied Landing allowance.
            const bool probe_mapped_takeoff = router.moving_trunks_stage && !task.fanout &&
                anchors.empty() && !sink_held_by_parent &&
                (occupied_takeoff_landing || wider_takeoff_untried) &&
                (!router.active_route_request || !router.active_route_request->previous);
            if (probe_mapped_takeoff &&
                (can_continue_takeoff || (free_landing_spent && wider_takeoff_untried)))
                try_mapped_takeoff(forward_expansions_left, wider_takeoff_untried
                    ? MappedTakeoffProbe::wider_after_probe : MappedTakeoffProbe::prefer_wide);
            // A physical exit into the sink Crossbar can Ground without
            // spending the forward work needed for a remote suffix.
            if (!result.success && can_continue_takeoff)
            {
                if (!try_takeoff(source_starts, result, true) && !needs_direct_takeoff())
                    try_takeoff(source_starts, result, false);
                // A remote displaced output also needs the occupied Takeoff check before moving its sink.
                if (!result.success && (remote_held_trunk || (displaced_output_trunk && distant_placed_trunk)) &&
                    forward_expansions_left && !stop_trace())
                {
                    const auto before = forward_expansions_left;
                    const bool joined = try_takeoff(source_starts, result, false, true);
                    connection_event(std::format(
                        "CONNECTION_END phase=source_wider_occupied_takeoff net=\"{}\" states_used={} success={}",
                        task.net_name, before - forward_expansions_left, joined));
                }
            }
        }
    }

    // When all retained branches are distant, try the free driver Takeoff before
    // looking for a long Landing route back to those DSTs.
    if (!result.success && remote_landing_work && !result.timed_out && !stop_trace())
    {
        docking_expansions = remote_landing_work;
        if (join_retained_landing(result, RetainedLandingProbe::remote))
        {
            result_starts = &anchors;
            result_prefixes = &prefixes;
        }
    }

    // Only preemption can change the available paths after tracing the placed driver.
    if (!result.success && !result.timed_out && task.fanout && (held_fanout || held_moved_input()) &&
        targets.size() == 1 && !stop_trace())
    {
        auto *driver = mapped_driver_crossbar();
        auto &target = *targets.front();
        auto &work = docking_expansions >= forward_expansions_left ? docking_expansions : forward_expansions_left;
        if (driver && driver != &target &&
            (try_held_jump_replacement(target, work) ||
             try_held_landing_joint(target, work, std::min(work, initial_moving_placement_states))))
        {
            result_starts = &source_starts;
            result_prefixes = &source_prefixes;
        }
    }

    if (!result.success && protected_endpoint && !task.fanout && anchors.empty() && targets.size() == 1 &&
        allow_complete_victim && router.route_preemption_enabled && router.canCutRoutes() && !stop_trace() &&
        Device::current().routeTile(*task.from->tile) == targets.front())
    {
        auto &tile = *targets.front();
        const auto pins = placed_input_pins(tile);
        const auto outputs = localTrunkOutputNodes(tile, *task.from->tile, *task.from, task.from_port, task.from->pos);
        // Offer each mapped LOCAL to the held input without requiring a JUMP from the driver.
        // Called from visitMovingConnectionImpl() once the ordinary placed probes fail.
        outputs.for_each_set_bit([&](int local)
        {
            if (stop_trace())
                return true;
            if (tile.cb.local_busy.nodes.testBit(local) || tile.isPinNodeLeased(local) ||
                sourceLocalOwnedByDifferentEndpoint(tile, local, *task.from, task.from_port, task.net) ||
                !replaceHeldLocalLanding(router, task, tile, local, pins, result.fragments))
                return false;
            result.anchor = source_starts.size();
            source_starts.emplace_back(&tile, local, CB_NODE_LOCAL);
            source_prefixes.emplace_back();
            result.success = suffix_leased = true;
            result_starts = &source_starts;
            result_prefixes = &source_prefixes;
            return true;
        });
    }

    if (!result.success || result.fragments.empty())
        return false;
    const auto &selected = (*result_prefixes)[result.anchor];
    const size_t count = selected.count;
    const auto *prefix = selected.storage();
    const auto &[start_tile, start_node, start_type] = (*result_starts)[result.anchor];
    if (count && (!prefix || count > prefix->size() || (*prefix)[count - 1].to != start_tile->coord ||
                  movingBranchAnchorDst((*prefix)[count - 1]) != start_node))
    {
        if (suffix_leased)
            fpga::releaseRouteLeases(result.fragments);
        return false;
    }
    if (!suffix_leased)
    {
        if (start_type == fpga::CB_NODE_LOCAL)
            prependSourceEndpoint(result.fragments, *task.from, task.from_port);
        if (!commitPreparedRoute(result.fragments))
            return false;
    }

    auto *binding = prefix && count
        ? findNetRouteBinding(*task.net, *task.from, *task.to, task.from_port, task.to_port, task.net_name)
        : nullptr;
    auto *existing = binding ? fpga::routeBindingStorage(*binding) : nullptr;
    if (existing && prefix == existing)
    {
        // This connection owns its own prefix. A fork here would lose its parent
        // as soon as attachNetRoute replaced the old binding.
        const size_t index = binding - task.net->routes.data();
        if (count < existing->size() && !fpga::truncateNetRoute(*task.net, index, count))
        {
            fpga::releaseRouteLeases(result.fragments);
            return false;
        }
        fpga::leaseRebuiltArrival(existing->back(), result.fragments.front());
        existing->insert(existing->end(), result.fragments.begin(), result.fragments.end());
        fpga::registerNetRouteTiles(*task.net, *existing, index);
    }
    else
    {
        if (prefix && count)
            result.fragments.insert(result.fragments.begin(), fpga::forkAfter((*prefix)[count - 1]));
        const size_t storage = task.to->wires.size();
        task.to->wires.push_back(std::move(result.fragments));
        const size_t index = fpga::attachNetRoute(*task.net, *task.to, storage, task.from, task.to,
                                                  task.from_port, task.to_port, task.net_name);
        fpga::registerNetRouteTiles(*task.net, task.to->wires[storage], index);
    }
    router.route_changed = router.route_progress = true;
    ++router.route_stats.completed;
    ++router.route_stats.cont_completed;
    task.search.clear();
    router.fanout_branch_indexes.clear();
    return true;
}

// Finish a placed Moving connection and preserve Landing work for alternate approaches.
// Called by RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(),
// and RouteDesign::routeTaskOrFail().
// Also called by SourceInputFixture.h, destination_prefix_output.cpp, fanout_gap_replay.cpp,
// moving_input_crossbar_replay.cpp, moving_terminal_ownership.cpp and 2.2_trace_forward.cpp,
// 7.14_moving_checks_later_landing_before_detour.cpp, 7.15_moving_branches_from_inter_tile_jump.cpp,
// 7.17_moving_checks_single_anchor_exits.cpp, 7.20_moving_validates_retained_prefix_once.cpp,
// 7.21_moving_keeps_driver_probe_after_retained_limit.cpp, 7.25_moving_claims_typed_landing_arrival.cpp,
// 7.30_moving_grounds_occupied_takeoff_before_detour.cpp, 7.38_moving_checks_occupied_takeoffs_before_deep_trace.cpp,
// 7.39_moving_rejoins_retained_branch_through_typed_landing.cpp,
// 7.40_moving_rejoins_retained_generic_trunk.cpp, 7.41_moving_skips_disconnected_retained_landing.cpp,
// 7.42_moving_preserves_requester_landing_joint.cpp, 7.43_moving_joins_paired_landing_from_retained_relay.cpp,
// 7.44_moving_checks_placed_fanout_source.cpp, 7.45_moving_backtracks_from_failed_landing.cpp,
// 7.46_moving_tries_later_retained_takeoff.cpp, 7.47_moving_held_fanout_tries_later_driver_takeoff.cpp,
// 7.51_moving_remote_fanout_leaves_work_for_relocation.cpp, 7.53_moving_checks_later_occupied_takeoff.cpp,
// 7.61_moving_bounds_placed_retained_departures.cpp, 7.63_moving_rejects_foreign_prefix_arrival.cpp,
// 7.64_moving_shares_landing_between_branches.cpp, 7.67_moving_bounds_landing_before_remote_sink_move.cpp,
// 7.68_moving_nested_trunk_uses_occupied_landing.cpp, 7.69_moving_preserves_forward_work_for_driver_takeoff.cpp,
// 7.70_moving_keeps_occupied_takeoff_after_landing_limit.cpp, 7.73_moving_tries_driver_before_single_remote_reverse.cpp,
// 8.14_moving_trunks_check_short_landing_after_long_takeoff.cpp, 8.15_moving_trunks_check_typed_takeoff_return.cpp,
// 8.16_moving_trunks_try_takeoff_after_expensive_anchor.cpp, 8.24_moving_grounds_occupied_takeoff_before_typed_chains.cpp,
// 8.32_moving_remote_trunk_leaves_work_for_driver_move.cpp, 8.34_moving_bounds_remote_nested_input_probe.cpp,
// 8.51_moving_checks_direct_takeoff_for_nearby_input.cpp, 8.53_moving_checks_three_jump_return_for_held_fanout.cpp,
// and 9.1_const_preemption_replacement.cpp.
bool visitMovingConnection(RouteDesign &router, RouteDesign::RouteTask &task,
                           bool allow_complete_victim, MovingForwardProbe probe)
{
    return visitMovingConnectionImpl(router, task, allow_complete_victim, probe, nullptr);
}

// Finish immediate or occupied approaches after ruling out a free continuation.
// Called by RouteDesign::routeNetTaskImpl(); an inconclusive check leaves the ordinary continuation available.
std::optional<bool> visitMovingInputBeforeContinuation(RouteDesign &router,
    RouteDesign::RouteTask &task, MovingForwardProbe probe)
{
    bool disconnected_placement = false;
    if (visitMovingConnectionImpl(router, task, true, probe, &disconnected_placement))
        return true;
    if (disconnected_placement)
        return false;
    return std::nullopt;
}

// An admitted connection cannot disappear merely because its placement is missing.
// Called by RouteDesign::moveInputSources(), RouteDesign::sinkMoving() and RouteDesign::driverMoving().
// Each input carries its own route state and endpoint failure details.
//
// Pending-chunk inputs were filtered when these tasks were collected.
static std::string
movingInputEndpointFailure(const std::vector<RouteDesign::RouteTask> &inputs)
{
    for (const auto &input : inputs)
    {
        if (!input.net || !input.from || !input.to || !input.to->tile.peer ||
            (!input.net->distributed_source && !input.from->tile.peer))
        {
            auto placement = [](rtl::Inst *inst)
            {
                if (!inst)
                    return std::string("<null>");
                if (!inst->tile.peer)
                    return std::string("<unplaced>");
                return std::format("({},{})/{}", inst->tile->coord.x,
                                   inst->tile->coord.y, inst->pos);
            };

            return std::format(
                "invalid endpoint for admitted input '{}' from='{}'/'{}' "
                "placement={} "
                "pending={} completed={} to='{}'/'{}' placement={} pending={} "
                "distributed={} void={}",
                input.net_name, instNameForDump(input.from), input.from_port,
                placement(input.from), input.from && input.from->pnr_pending,
                input.from && input.from->pnr_completed,
                instNameForDump(input.to), input.to_port, placement(input.to),
                input.to && input.to->pnr_pending,
                input.net && input.net->distributed_source,
                input.net &&
                    netEndpointIsVoid(*input.net, input.to, input.to_port));
        }

    }

    return {};
}

// Required physical source trees must coexist throughout an input transaction.
// Nested scopes remove only their own keys, preserving their parent's routes.
struct InputRouteProtection
{
    RouteDesign &router;
    std::vector<std::string> inserted;

    // Protect a physical driver port from preemption while routing inputs.
    // Called by InputRouteProtection::InputRouteProtection() and RouteDesign::moveInputSources().
    void protect(rtl::Inst *driver, const std::string &port)
    {
        auto key = sourceRouteKey(driver, port);
        if (!key.empty() &&
            router.preemption_protected_source_keys.insert(key).second)
            inserted.push_back(std::move(key));
    }

    // Protect the source ports connected to this instance during input routing.
    // No in-tree callers.
    // Input source identity is obtained by following each connected port.
    InputRouteProtection(RouteDesign &r, rtl::Inst &inst) : router(r)
    {
        for (auto &conn : inst.conns)
        {
            if (!conn.port_ref.peer)
                continue;
            rtl::Conn *driver = conn.port_ref->type == rtl::Port::PORT_IN
                                    ? conn.follow()
                                    : &conn;
            if (!driver || !driver->inst_ref.peer || !driver->port_ref.peer)
                continue;
            protect(driver->inst_ref.peer, driver->port_ref->makeName());
        }

    }

    // Protect the driver ports of the specified input tasks.
    // Called by RouteDesign::moveInputSources().
    // Each input task protects a distinct driver and port pair.
    InputRouteProtection(RouteDesign &r,
                         const std::vector<RouteDesign::RouteTask> &inputs)
        : router(r)
    {
        for (const auto &input : inputs)
            protect(input.from, input.from_port);
    }

    // Remove the source protections installed by this scope.
    // Called on scope exit in RouteDesign::moveInputSources().
    // Only the keys inserted by this particular scope can be removed.
    ~InputRouteProtection()
    {
        for (const auto &key : inserted)
            router.preemption_protected_source_keys.erase(key);
    }

};

} // namespace pnr::route_detail

// Retire the same physical endpoints that recursive routing considers complete.
// Called by RouteDesign::dropCompletedMovingTasks(), with calls in moving_completed_retirement.cpp.
// Each task's completion must be checked against its current binding.
//
// Normalize surviving tasks too, before eligibility checks or later dispatch.
size_t RouteDesign::retireCompletedMovingTasks(std::vector<RouteTask> &tasks)
{
    if (!tech || tasks.empty())
        return 0;
    for (RouteTask &task : tasks)
        canonicalizeRouteTaskSource(task);
    size_t dropped =
        pnr::removeCompletedMovingTasks(tasks, [&](const RouteTask &task)
                                        { return routeTaskIsComplete(task); });
    deduplicateRouteTasks(tasks);
    return dropped;
}

// Recognize the empty binding of a Generic trunk whose source tree is gone.
// Called by routeMovingConnections() and routeTaskOrFail().
bool RouteDesign::movingTrunkWasReleased(const RouteTask &task) const
{
    if (task.fanout || !task.from)
        return false;
    const auto *route = findBoundRoute(task.net, task.from, task.to, task.from_port,
                                       task.to_port, task.net_name);
    return route && route->empty() &&
           !sourceTreeHasCompleteExit(*task.from, task.from_port);
}

// Check whether a driver cluster has neither a committed nor a free Takeoff for this physical output.
// Called by routeMovingConnections(), routeTaskOrFail(), driverMoving() and the Moving regressions.
// Sibling bindings can hold the same Takeoff on different nets, which the busy masks cannot identify.
bool RouteDesign::movingSourceNeedsRelocation(const RouteTask &task) const
{
    if (!task.from || !task.from->tile.peer || !task.from->cell_ref.peer)
    {
        return false;
    }

    const std::vector<Wire> *route =
        findBoundRoute(task.net, task.from, task.to, task.from_port,
                       task.to_port, task.net_name);
    bool has_committed_takeoff = routeHasFabricFragments(route);
    if (isGeneratedPassthroughInst(task.from))
    {
        // The route uses the adapter's output, while relocation moves its packed owner.
        auto *owner = movingSourcePlacementOwner(task.from);
        if (owner == task.from || isGeneratedPassthroughInst(owner) ||
            owner->tile.peer != task.from->tile.peer)
            return false;
    }

    // A moved or unstarted suffix need not contain the driver's takeoff. It
    // belongs to the physical source tree, possibly under another logical net.
    // Partial sibling prefixes count too: Moving detaches sinks while retaining
    // committed source routing. Requiring a complete sibling would lose those.
    auto net_has_takeoff = [&](const rtl::Net *net)
    {
        if (!net)
        {
            return false;
        }

        for (const rtl::NetRouteBinding &binding : net->routes)
        {
            if (samePhysicalSource(binding.from, binding.from_port, task.from,
                                   task.from_port) &&
                binding.owner &&
                binding.route_index < binding.owner->wires.size() &&
                routeHasFabricFragments(
                    &binding.owner->wires[binding.route_index]))
            {
                return true;
            }

        }

        return false;
    };

    if (!has_committed_takeoff)
    {
        has_committed_takeoff = net_has_takeoff(task.net);
    }

    if (!has_committed_takeoff)
    {
        auto indexed =
            source_route_nets.find(sourceRouteKey(task.from, task.from_port));
        if (indexed != source_route_nets.end())
        {
            for (const rtl::Net *net : indexed->second)
            {
                if (net != task.net && net_has_takeoff(net))
                {
                    has_committed_takeoff = true;
                    break;
                }

            }

        }

        else if (rtl::Module *module = parentModule(*task.from))
        {
            // Legacy callers may attach bindings without populating the index.
            for (const auto &net : module->nets)
            {
                if (&net != task.net && net_has_takeoff(&net))
                {
                    has_committed_takeoff = true;
                    break;
                }

            }

        }

    }

    if (has_committed_takeoff)
    {
        // Its occupied takeoff is reusable; do not demand another unused exit.
        return false;
    }

    NodeMask output_nodes = task.from->tile->getOutputPinNodes(
        task.from->cell_ref->type, task.from_port, task.from->pos);
    if (output_nodes == NodeMask{})
    {
        return false;
    }

    std::vector<Tile *> route_tiles =
        routeTileCandidates(*task.from, task.from_port, true);
    bool has_free_takeoff = anyFreeRoutableOutputCandidate(
        route_tiles, *task.from, task.from_port, output_nodes, task.net);
    return pnr::movingSourceNeedsRelocation(has_committed_takeoff,
                                            has_free_takeoff);
}

// Check whether moving this source tree would disturb a finished instance.
// No in-tree callers.
bool RouteDesign::sourceTreeTouchesFinishedInst(
    rtl::Net &seed_net, rtl::Inst *from, const std::string &from_port) const
{
    if (!moving_stage || !from)
    {
        return false;
    }

    auto indexed = source_route_nets.find(sourceRouteKey(from, from_port));
    if (indexed == source_route_nets.end())
    {
        for (const rtl::NetRouteBinding &binding : seed_net.routes)
        {
            if (samePhysicalSource(binding.from, binding.from_port, from,
                                   from_port) &&
                (movingInstIsFinished(move_finished_insts, binding.from) ||
                 movingInstIsFinished(move_finished_insts, binding.to)))
            {
                return true;
            }

        }

        return false;
    }

    for (const rtl::Net *net : indexed->second)
    {
        if (!net)
        {
            continue;
        }

        for (const rtl::NetRouteBinding &binding : net->routes)
        {
            if (!samePhysicalSource(binding.from, binding.from_port, from,
                                    from_port))
            {
                continue;
            }

            if (movingInstIsFinished(move_finished_insts, binding.from) ||
                movingInstIsFinished(move_finished_insts, binding.to))
            {
                return true;
            }

        }

    }

    return false;
}

// Keep unfinished connections from a move that changed live placements.
// Called by keepUnfinishedMovedConnections().
// Each binding has its own endpoint identity and completion state, which require individual checks.
static void appendUnfinishedMovedTasks(
    RouteDesign &router, std::vector<RouteDesign::RouteTask> &tasks,
    std::span<const RouteDesign::RouteTask> affected)
{
    for (const auto &task : affected)
        if (!router.routeTaskIsComplete(task))
            appendUniqueRouteTask(tasks, task);
}

// Carry unfinished bindings and the deepest failure across placement attempts.
// Called by RouteDesign::moveSinkAndReconnect() and RouteDesign::routeWithDriverMoving().
static void keepUnfinishedMovedConnections(
    RouteDesign &router, RouteDesign::MovingConnectionFailure &failure,
    RouteDesign::MovingConnectionFailure &&current,
    std::span<const RouteDesign::RouteTask> inputs,
    std::span<const RouteDesign::RouteTask> outputs)
{
    const auto complete = [&](const auto &task) { return router.routeTaskIsComplete(task); };
    std::erase_if(failure.unfinished_inputs, complete);
    std::erase_if(failure.unfinished_outputs, complete);
    appendUnfinishedMovedTasks(router, failure.unfinished_inputs, current.unfinished_inputs);
    appendUnfinishedMovedTasks(router, failure.unfinished_outputs, current.unfinished_outputs);
    appendUnfinishedMovedTasks(router, failure.unfinished_inputs, inputs);
    appendUnfinishedMovedTasks(router, failure.unfinished_outputs, outputs);
    failure.published_move |= current.published_move;
    if (current.task || !failure.task || complete(*failure.task))
    {
        failure.task = std::move(current.task);
        failure.reason = std::move(current.reason);
    }
}

// Finish retained child connections once the new placement's incident connections are routed.
// Called by RouteDesign::moveSinkAndReconnect() and RouteDesign::routeWithDriverMoving().
static bool finishUnfinishedMovedConnections(
    RouteDesign &router, RouteDesign::MovingConnectionFailure &prior, std::string *reason,
    RouteDesign::MovingConnectionFailure &current, bool *needs_child_moves)
{
    if (prior.unfinished_inputs.empty() && prior.unfinished_outputs.empty())
        return true;
    if (!router.moveInputSources(prior.unfinished_inputs, reason, current, false, {}, needs_child_moves))
        return false;

    const InputRouteProtection protected_inputs(router, prior.unfinished_inputs);
    return router.rerouteMovedOutputs(prior.unfinished_outputs, reason, current, needs_child_moves, false);
}

// Record only the leases and Takeoff nodes that prevented a complete input assignment.
// Used by placementInputsCanGround() for one driver packing choice in driverMoving().
struct DriverInputRefusal
{
    PlacementLandingNodes busy;
    PlacementLandingNodes takeoff;
    std::vector<LocalSearchNode> remote_busy;
    uint64_t revision = 0;
    bool skipped_transit = false;
};

// Find compatible input Landings that leave room for the required transit replacements.
// Called by sinkMoving(), driverMoving() and MovingInputLandings::allocate().
static bool placementInputsCanGround(
    RouteDesign &router, Tile &resource, std::span<const fpga::ElementPackingChoice> placements,
    Tile &selected_crossbar, const PlacementLandingNodes *selected_nodes,
    const RouteDesign::RouteTask *trigger = nullptr,
    std::span<const fpga::RouteCutNode> releases = {},
    std::span<const RouteDesign::RouteTask> live_inputs = {},
    const std::function<bool(std::span<const InputLandingAllocation>)> &confirm = {},
    bool allow_transit_cuts = false, bool *skipped_transit = nullptr,
    std::unique_ptr<DriverInputRefusal> *refusal = nullptr,
    size_t *placement_work = nullptr)
{
    auto *tile = Device::current().routeTile(resource);
    if (!tile || !tile->cb_type)
        return !confirm || confirm({});

    // A packing candidate owns its refusal. Verify the recorded blockers
    // before rebuilding input pin mappings and constant reservations.
    constexpr std::array landing_node_types{CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST};
    PlacementLandingNodes live;
    for (const auto kind : landing_node_types)
        live[kind] = fpga::congestionNodeMask(tile->cb, kind);
    live[CB_NODE_LOCAL] |= tile->pin_state.leased_nodes;
    for (const auto &released : releases)
        if (released.tile == tile->coord)
            live[released.type].clearBit(released.node);

    // A different reverse path can release a temporary lease without publishing a route.
    // Check both masks again even when the routing revision is unchanged.
    // A failed free-only probe is inconclusive if the next pass allows transit cuts.
    // A failed probe that already allowed cuts rules out both passes.
    if (!selected_nodes || tile != &selected_crossbar)
        refusal = nullptr;
    if (refusal && *refusal && (skipped_transit || !(*refusal)->skipped_transit) &&
        (*refusal)->revision == fpga::routeMutationRevision() &&
        std::ranges::all_of((*refusal)->remote_busy, [](const LocalSearchNode &node)
        {
            return fpga::congestionNodeMask(node.tile->cb, node.type).testBit(node.node) ||
                   (node.type == CB_NODE_LOCAL && node.tile->isPinNodeLeased(node.node));
        }) &&
        std::ranges::all_of(landing_node_types, [&](auto kind)
        {
            return ((*refusal)->busy[kind] & ~live[kind]) == NodeMask{} &&
                   ((*refusal)->takeoff[kind] & ~(*selected_nodes)[kind]) == NodeMask{};
        }))
    {
        if (skipped_transit)
            *skipped_transit |= (*refusal)->skipped_transit;
        return false;
    }

    struct Input
    {
        rtl::Conn *driver;
        const RouteDesign::RouteTask *task;
        NodeMask pins;
        NodeMask local_roots;
        NodeMask reserved_joints;
        int constant;
        size_t landing_order;
    };
    auto &type = *tile->cb_type;
    type.ensureDerivedMasks();
    std::vector<Input> inputs;
    absl::flat_hash_map<rtl::Conn *, size_t> signal_order;
    rtl::Conn *trigger_driver = nullptr;
    for (const auto &placement : placements)
        for (auto &conn : placement.inst->conns)
        {
            if (!conn.port_ref.peer || conn.port_ref->type != rtl::Port::PORT_IN)
                continue;
            auto *driver = conn.follow();
            if (!driver || !driver->port_ref.peer || !driver->inst_ref.peer)
                continue;
            const auto port = conn.port_ref->makeName();
            const RouteDesign::RouteTask *input_task = nullptr;
            if (confirm)
            {
                const auto input = std::ranges::find_if(live_inputs, [&](const auto &task)
                {
                    return task.to == placement.inst && task.to_port == port &&
                           !router.routeTaskIsComplete(task);
                });
                if (input == live_inputs.end())
                    continue;
                input_task = &*input;
            }
            if (trigger && placement.inst == trigger->to && port == trigger->to_port)
            {
                trigger_driver = driver;
                continue;
            }
            const auto pins = routeTileEndpointNodesAt(*tile, resource, *placement.inst,
                                                       placement.pos, port, false);
            if (pins == NodeMask{})
                continue;
            auto *net = findNetByDesignator(*placement.inst, conn.port_ref->designator);
            if (net && net->designatorIsVoid(conn.port_ref->designator))
                continue;
            int constant = 0;
            if (net && net->distributed_source)
                constant = net->distributed_one ? -2 : -1;
            else if (driver->port_ref->is_global)
            {
                const int literal = driver->port_ref->designator;
                if ((literal != -2 && literal != -1) ||
                    (type.constant_one_nodes == NodeMask{} && type.constant_zero_nodes == NodeMask{}))
                    continue;
                constant = literal;
            }

            NodeMask roots;
            if (constant)
                roots = constant == -2 ? type.constant_one_nodes : type.constant_zero_nodes;
            else
            {
                if (router.tech && router.tech->check_clocked(placement.inst->cell_ref->type,
                                                             conn.port_ref->name))
                    continue;
                auto &source = *driver->inst_ref;
                const auto output = driver->port_ref->makeName();
                const auto packed = std::ranges::find(placements, &source, &fpga::ElementPackingChoice::inst);
                roots = packed == placements.end() ? routeTileEndpointNodes(*tile, source, output, true)
                    : routeTileEndpointNodesAt(*tile, resource, source, packed->pos, output, true);
            }
            const auto order = signal_order.try_emplace(driver, signal_order.size()).first->second;
            inputs.push_back({driver, input_task, pins, roots,
                              fpga::packedInputJointReservations(*tile, placement.inst, port), constant, order});
        }
    if (inputs.empty())
        return !confirm || confirm({});

    // Moving Trunks can exhaust the check on flexible pins before reaching a constrained pin.
    // For Fanouts keep the signal order used by MovingInputLandings::allocate() so a
    // placement does not depend on checking the same inputs in a different order.
    // Use the same ranking in placement checks and the actual Landing allocation.
    // The fixed retrace has already leased the trigger when allocation runs.
    // Repeated signals keep their original grouping so their pins can share a path.
    NodeMask shared_direct_dsts;
    if (router.route_progress_stage == MOVING_TRUNKS_STAGE_INDEX &&
        (trigger || refusal || confirm) && selected_nodes && tile == &selected_crossbar && inputs.size() > 1 &&
        inputs.size() == signal_order.size() && type.backward_masks)
    {
        const auto available = tile->incoming_dst_nodes & ~live[CB_NODE_DST] & ~(*selected_nodes)[CB_NODE_DST];
        NodeMask seen_direct_dsts;
        for (auto &input : inputs)
        {
            NodeMask direct;
            input.pins.for_each_set_bit([&](int pin)
            {
                direct |= type.backward_masks->local_dsts.get(pin).nodes;
                return false;
            });
            input.landing_order = countSetBits(direct & available);
            if (allow_transit_cuts && !input.constant)
            {
                shared_direct_dsts |= seen_direct_dsts & direct;
                seen_direct_dsts |= direct;
            }
        }
    }
    // Keep pins of the same signal consecutive so their tentative paths may share nodes.
    std::stable_sort(inputs.begin(), inputs.end(), [&](const Input &left, const Input &right)
    {
        return std::pair{left.driver != trigger_driver, left.landing_order} <
               std::pair{right.driver != trigger_driver, right.landing_order};
    });

    const auto &device = Device::current();
    const auto index = router.backwardResolveIndex(tile->coord, std::max(device.size_width, device.size_height));
    const NodeMask &incoming_dsts = tile->incoming_dst_nodes;
    size_t input_work = moving_trace_budget;
    size_t &work_left = placement_work ? *placement_work : input_work;
    // Owner identity and transit eligibility stay fixed during one packing preview.
    // Sibling reservations vary on each recursive path and are checked separately.
    struct InputAvailability
    {
        PlacementLandingNodes checked, usable;
        NodeMask transit_cuts;
    };
    std::vector<InputAvailability> availability(inputs.size());
    const bool profile_landing = confirm && router.active_route_request &&
        routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", router.active_route_request->request.net_name);
    DriverInputRefusal rejected;
    bool interrupted = false;
    bool independent_check_interrupted = false;
    RouteSearchBudget::ProbeTimer placement_timer;
    // Check the remaining input work on every probe and poll the stage timer periodically.
    // Called by ground_next(), try_paths() and visitAllDedicatedInputs() for this packing candidate.
    const auto stopped = [&]
    {
        return independent_check_interrupted || !work_left ||
               (confirm && allow_transit_cuts && RouteReplacementBudget::exhausted()) ||
               (placement_timer.due() && router.routeStageSearchCancelled());
    };
    // Repeated signals can share a path. In that case a different choice
    // can help a later pin even if it did not conflict with this one.
    const bool distinct_signals = inputs.size() == signal_order.size();
    std::vector<InputLandingAllocation> selected;
    if (confirm)
        selected.reserve(inputs.size());
    size_t refused_replacements = 0;
    PlacementLandingNodes conflicts;
    // Assign one compatible Landing per input, backtracking across alternatives.
    // Called for the first input and after selecting each subsequent input path.
    const auto ground_next = [&](const auto &self, size_t next, size_t end,
                                 const PlacementLandingNodes &other_signals,
                                 const PlacementLandingNodes &same_signal, PlacementLandingNodes &blocked) -> bool
    {
        if (next == end)
        {
            if (!confirm || confirm(selected))
                return true;
            // The replacement sees every selected Landing lease. A free input
            // may have claimed the only bypass for an occupied sibling's DST.
            ++refused_replacements;
            blocked = other_signals;
            return false;
        }
        if (stopped())
            return false;
        if (!routeSearchHasStackRoom())
        {
            interrupted = true;
            independent_check_interrupted = selected_nodes == nullptr;
            return false;
        }
        const auto &input = inputs[next];
        bool independent_failure = false;
        auto &[checked, usable, transit_cuts] = availability[next];
        // Identify unavailable nodes while checking other paths, leases and eligible transit cuts.
        // Called by the compact and typed paths for the current input.
        const auto available = [&](const LocalSearchNode &node)
        {
            const auto kind = node.type;
            const int id = node.node;
            if (refusal && (*selected_nodes)[kind].testBit(id))
                rejected.takeoff[kind].setBit(id);
            if (other_signals[kind].testBit(id))
            {
                blocked[kind].setBit(id);
                return false;
            }
            if ((kind == CB_NODE_JOINT && input.reserved_joints.testBit(id)) ||
                (kind == CB_NODE_LOCAL && tile->input_local_reservations.contains(id) &&
                 !fpga::inputLocalReservedByDriver(*tile, id, input.driver)))
                return false;
            if (same_signal[kind].testBit(id) || !live[kind].testBit(id))
                return true;
            if (checked[kind].testBit(id))
                return usable[kind].testBit(id);
            checked[kind].setBit(id);
            const bool free = fpga::allNetOwnersMatch(*tile, kind, id,
                [&](const fpga::NetRouteRef &owner)
                {
                    if (input.constant)
                        return owner.net->distributed_source && owner.net->distributed_one == (input.constant == -2);
                    auto &binding = owner.net->routes[owner.binding_index];
                    if (rtl::sameRouteSource(binding.from, binding.from_port,
                        input.driver->inst_ref.peer, input.driver->port_ref->makeName()))
                        return true;

                    // A moved sink can need an occupied DST for a different input.
                    // Preview the same options as allocate(), which must prove every
                    // replacement before committing any cuts.
                    const bool cuttable = (allow_transit_cuts || (!confirm && !trigger)) &&
                        kind == CB_NODE_DST && router.moving_trunks_stage &&
                        router.route_preemption_enabled && router.canCutRoutes() &&
                        owner.net->routeCanBePreempted() && !owner.net->distributed_source &&
                        !bindingGroundsInTile(binding, *tile) &&
                        !preemptionOwnerIsProtected(&router, *owner.net, binding) &&
                        fpga::canPreemptNetRouteFromNodes(*owner.net, owner.binding_index,
                                                       {{tile->coord, kind, id}});
                    if (cuttable && skipped_transit)
                    {
                        *skipped_transit = true;
                        return false;
                    }
                    if (cuttable && allow_transit_cuts)
                        transit_cuts.setBit(id);
                    return cuttable;
                });
            if (free)
                usable[kind].setBit(id);
            else if (refusal)
                rejected.busy[kind].setBit(id);
            return free;
        };

        // Hold a path's resources while checking the remaining inputs.
        // Called by the compact and typed searches for each complete local path.
        // Each node kind has its own masks for reservations and failed suffixes.
        const auto accept = [&](const PlacementLandingNodes &path, int pin)
        {
            auto held = path;
            for (const auto kind : landing_node_types)
                held[kind] |= same_signal[kind];
            if (confirm)
                selected.push_back({input.task, tile, pin, path, path[CB_NODE_DST] & transit_cuts});
            PlacementLandingNodes downstream;
            bool success;
            if (next + 1 < end && inputs[next + 1].driver == input.driver)
                success = self(self, next + 1, end, other_signals, held, downstream);
            else
            {
                for (const auto kind : landing_node_types)
                    held[kind] |= other_signals[kind];
                success = self(self, next + 1, end, held, {}, downstream);
            }
            if (!success && distinct_signals)
            {
                // If the failed suffix never needed a node held by this
                // path, changing this path cannot make that suffix viable.
                bool obstructed = false;
                for (const auto kind : landing_node_types)
                {
                    obstructed |= (downstream[kind] & path[kind]) != NodeMask{};
                    blocked[kind] |= downstream[kind] & ~path[kind];
                }
                independent_failure = !obstructed;
            }
            if (confirm)
                selected.pop_back();
            return success;
        };

        const bool can_cut = allow_transit_cuts && !skipped_transit && !input.constant;
        // Try this input's free paths before paths that need a transit replacement.
        // Called by ground_next() under the same allowance for both passes.
        const auto try_paths = [&](int pin, bool occupied)
        {
            // Distinguish a usable DST from one that requires a transit replacement.
            // Called by the compact and typed Landing paths in the current pass.
            const auto available_in_pass = [&](const LocalSearchNode &node)
            {
                return available(node) && (node.type != CB_NODE_DST || !can_cut ||
                    transit_cuts.testBit(node.node) == occupied);
            };
            if (independent_failure || stopped() || !available({tile, CB_NODE_LOCAL, pin}))
                return false;
            if (!input.constant)
            {
                // A lower numbered DST reached through JOINTs may be the only
                // free direct Landing for a later input. Try this pin's own
                // direct arrival before asking for a transit replacement.
                int direct = -1;
                if (can_cut && !occupied && type.backward_masks)
                {
                    const auto free_dsts = type.backward_masks->local_dsts.get(pin).nodes & incoming_dsts &
                        ~live[CB_NODE_DST] & ~other_signals[CB_NODE_DST];
                    // Equally constrained inputs can still compete for the same arrivals.
                    // Leave those DSTs for siblings when this pin has a private alternative.
                    const auto exclusive = free_dsts & ~shared_direct_dsts;
                    direct = (exclusive != NodeMask{} ? exclusive : free_dsts).firstSetBit();
                }
                // Check one compact Landing and reserve its nodes while assigning the other inputs.
                // Called by try_paths() for the preferred direct arrival and remaining entries.
                const auto try_entry = [&](const fpga::CBType::TerminalEntry &entry)
                {
                    if (!work_left)
                        return false;
                    --work_left;
                    if (!incoming_dsts.testBit(entry.dst) || !available_in_pass({tile, CB_NODE_DST, entry.dst}) ||
                        (entry.joint >= 0 && !available({tile, CB_NODE_JOINT, entry.joint})) ||
                        (entry.joint2 >= 0 && !available({tile, CB_NODE_JOINT, entry.joint2})))
                        return false;
                    PlacementLandingNodes path;
                    path[CB_NODE_LOCAL].setBit(pin);
                    path[CB_NODE_DST].setBit(entry.dst);
                    path[CB_NODE_JOINT].setBit(entry.joint);
                    path[CB_NODE_JOINT].setBit(entry.joint2);
                    return accept(path, pin);
                };
                if (direct >= 0 && try_entry({static_cast<uint16_t>(direct)}))
                    return true;
                for (const auto &entry : localSearchEntries(type, pin))
                {
                    if (independent_failure || !work_left)
                        return false;
                    if (entry.dst == direct && entry.joint < 0)
                        continue;
                    if (try_entry(entry))
                        return true;
                }
            }

            // A dedicated LOCAL link can be one edge of a disconnected chain.
            // Follow it within the wider held-input bounds before accepting this site.
            auto &driver = *input.driver->inst_ref;
            const auto output = input.driver->port_ref->makeName();
            const Coord from = driver.tile.peer ? driver.tile->coord : tile->coord;
            const Coord to = tile->coord;
            const Coord margin{held_route_overshoot_tiles, held_route_overshoot_tiles};
            const RoutePlacementBounds bounds{
                Coord{std::min(from.x, to.x), std::min(from.y, to.y)} - margin,
                Coord{std::max(from.x, to.x), std::max(from.y, to.y)} + margin};
            absl::flat_hash_set<std::tuple<const Tile *, CBNodeNameType, int>> visited;
            bool assigned = false;
            // Offer Landing only at an incoming DST, a driver output or a local constant.
            // Called by visitAllDedicatedInputs() for each predecessor of this candidate input.
            const auto enter = [&](const LocalNodePath &path)
            {
                if (stopped())
                    return SearchStep::done;
                --work_left;
                const auto &node = path.node;
                const bool external = node.tile != tile;
                if (node.type == CB_NODE_DST)
                {
                    // Only the candidate Crossbar's compact paths were tried above.
                    if (input.constant || !node.tile->incoming_dst_nodes.testBit(node.node) ||
                        (!external && RouteEndpoints::compactEndpointPath(path)))
                        return SearchStep::stop;
                }
                else if (occupied || node.type != CB_NODE_LOCAL ||
                         !(external ? routeTileEndpointNodes(*node.tile, driver, output, true)
                                    : input.local_roots).testBit(node.node))
                    return SearchStep::expand;

                // Only the local suffix is leased here. The subsequent input
                // route still has to reach it without blocking a sibling.
                PlacementLandingNodes used;
                for (auto *part = &path; part; part = part->parent)
                    if (part->node.tile == tile)
                        used[part->node.type].setBit(part->node.node);
                const auto started = profile_landing ? scalepnr::ElapsedClock::now()
                                                     : scalepnr::ElapsedClock::time_point{};
                assigned = accept(used, pin);
                if (profile_landing)
                {
                    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                        scalepnr::ElapsedClock::now() - started).count();
                    if (us >= 1000)
                        std::cerr << std::format("MOVING_LANDING_CHILD net=\"{}\" input={} pin={} node={}/{} "
                                                 "elapsed_us={} accepted={}\n",
                                                 router.active_route_request->request.net_name,
                                                 next, pin, int(node.type), node.node, us, assigned);
                }
                if (assigned || independent_failure)
                    return SearchStep::done;
                // Another local suffix can share this remote entry and leave
                // different resources for the other inputs.
                if (external)
                    visited.clear();
                return node.type == CB_NODE_DST ? SearchStep::stop : SearchStep::expand;
            };
            // Check dedicated links and remember the off-Tile nodes that blocked this assignment.
            // Called by visitAllDedicatedInputs() before visiting a predecessor inside or outside the candidate Crossbar.
            const auto available_predecessor = [&](const LocalNodePath &, const LocalSearchNode &node)
            {
                if (node.tile == tile)
                    return available_in_pass(node);
                auto &remote = *node.tile;
                if (input.constant || occupied || !bounds.contains(remote.coord) ||
                    !visited.emplace(&remote, node.type, node.node).second ||
                    (node.type == CB_NODE_JOINT && fpga::packedInputJointReservations(remote).testBit(node.node)) ||
                    (node.type == CB_NODE_LOCAL && inputLocalReserved(remote, node.node) &&
                     !fpga::inputLocalReservedByDriver(remote, node.node, input.driver)))
                    return false;
                if (!fpga::congestionNodeMask(remote.cb, node.type).testBit(node.node) &&
                    (node.type != CB_NODE_LOCAL || !remote.isPinNodeLeased(node.node)))
                    return true;
                // A dedicated link can end at a temporarily leased node on another Tile.
                // Recheck that blocker on the next approach to this packing position.
                const bool shared = fpga::allNetOwnersMatch(remote, node.type, node.node, [&](const fpga::NetRouteRef &owner)
                {
                    const auto &binding = owner.net->routes[owner.binding_index];
                    return rtl::sameRouteSource(binding.from, binding.from_port, &driver, output);
                });
                if (!shared && refusal)
                    rejected.remote_busy.push_back(node);
                return shared;
            };
            const LocalPathSearch search{
                .enter = enter,
                .available = available_predecessor,
                .exhausted = +[](const LocalNodePath &) {},
                .count_root = false,
                .stopped = stopped,
                .check_joint_deadends = false,
                // A DST can start searches for every remaining input and prove their transit cuts.
                // Their own timers and the enclosing connection deadline stay active.
                .dst_callback_runs_nested_search = next + 1 < end || bool(confirm),
                .interrupted = selected_nodes ? &interrupted : &independent_check_interrupted,
                .assign_sibling_inputs = next + 1 < end,
            };
            visitAllDedicatedInputs(index, index.radius, search, {{tile, CB_NODE_LOCAL, pin}, nullptr});
            return assigned;
        };
        const auto before = refused_replacements;
        if (input.pins.for_each_set_bit([&](int pin) { return try_paths(pin, false); }))
            return true;
        // Once this input fits a complete assignment for free, vary its free
        // paths without adding another cut to the failed replacement.
        return can_cut && refused_replacements == before && !stopped() && input.pins.for_each_set_bit(
            [&](int pin) { return try_paths(pin, true); });
    };

    if (!selected_nodes)
    {
        for (size_t next = 0; next < inputs.size() && !stopped(); ++next)
        {
            // An input of the trigger's signal may reuse the exact Landing once it is selected.
            if (inputs[next].driver == trigger_driver)
                continue;
            if (!ground_next(ground_next, next, next + 1, {}, {}, conflicts) && !stopped())
            {
                if (trigger && routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", trigger->net_name))
                    std::cout << "INDEPENDENT_LANDING_REJECT site=(" << resource.coord.x << ','
                              << resource.coord.y << ")/" << trigger->to->pos << " pin="
                              << inputs[next].pins.firstSetBit() << " work="
                              << moving_trace_budget - work_left << '\n';
                return false;
            }
        }
        // If the check exhausted its work, continue with the exact compatibility test.
        return true;
    }

    const PlacementLandingNodes empty;
    const bool applies = tile == &selected_crossbar;
    const bool same = inputs.front().driver == trigger_driver;
    const bool success = ground_next(ground_next, 0, inputs.size(),
        applies && !same ? *selected_nodes : empty, applies && same ? *selected_nodes : empty, conflicts);
    if (refusal && !success && !interrupted && !stopped())
    {
        rejected.revision = fpga::routeMutationRevision();
        rejected.skipped_transit = skipped_transit && *skipped_transit;
        *refusal = std::make_unique<DriverInputRefusal>(std::move(rejected));
    }
    return success;
}

class MovingInputLandings
{
    using Claim = InputLandingClaim;
    MovingRollback::LandingScope checkpoint;
    // Every claim remains in its owning moveInputSources() stack frame.
    inline static thread_local MovingInputLandings *current = nullptr;
    RouteDesign &router;
    MovingInputLandings *previous;
    std::span<const RouteDesign::RouteTask> displaced_outputs;
    std::vector<Claim> claims;
    static constexpr std::array types{CB_NODE_LOCAL, CB_NODE_JOINT, CB_NODE_SRC, CB_NODE_DST};

    // Claim the still-free nodes of one proved Landing while retaining any same-signal leases.
    // Called by allocate() and reclaimShared() after an input is routed.
    void lease(Claim &claim)
    {
        for (const auto type : types)
        {
            auto &busy = RouteEndpoints::terminalMask(*claim.path.tile, type);
            claim.leased[type] |= claim.path.nodes[type] & ~busy;
            busy |= claim.leased[type];
        }
        if (!claim.pin_leased)
            claim.pin_leased = claim.path.tile->leasePinNode(claim.path.pin);
    }

    // Release this path's provisional leases, including any owned by a same-signal sibling.
    // Called by handoff() and HeldInputHandoff().
    // A shared path can intersect leases acquired by several packed inputs.
    void releaseOverlappingLeases(const InputLandingAllocation &path)
    {
        for (auto &claim : claims)
        {
            if (claim.path.tile != path.tile)
                continue;
            for (const auto type : types)
            {
                const auto overlap = claim.leased[type] & path.nodes[type];
                RouteEndpoints::terminalMask(*claim.path.tile, type) &= ~overlap;
                claim.leased[type] &= ~overlap;
            }
            if (claim.pin_leased && claim.path.pin == path.pin)
            {
                claim.path.tile->pin_state.leased_nodes.clearBit(claim.path.pin);
                claim.pin_leased = false;
            }
        }
    }

public:
    // Make this call's reservations visible to its recursive descendants.
    // Called by RouteDesign::moveInputSources().
    MovingInputLandings(RouteDesign &router, std::span<const RouteDesign::RouteTask> outputs)
        : router(router), previous(current), displaced_outputs(outputs)
    {
        current = this;
    }

    // Identify feedback that an enclosing move must reconnect before it can return success.
    // Called by RouteDesign::driverMoving() when the driver stays at its original site.
    // Each recursive call owns a different output list identified by net, endpoints and ports.
    static bool enclosingMoveReconnects(const RouteDesign &router, const RouteDesign::RouteTask &input)
    {
        for (auto *frame = current; frame; frame = frame->previous)
            if (&frame->router == &router && std::ranges::any_of(frame->displaced_outputs,
                [&](const auto &output) { return sameRouteTask(output, input); }))
                return true;
        return false;
    }

    // Release the remaining claims, including any restored after nested placement failures.
    // Called on exit from RouteDesign::moveInputSources().
    ~MovingInputLandings()
    {
        current = previous;
        for (auto &claim : claims)
            claim.release();
    }

    // Allocate provisional Landings under one trace budget and release rejected claims.
    // Called by RouteDesign::moveInputSources() after Const inputs have been committed.
    bool allocate(std::span<const RouteDesign::RouteTask> inputs)
    {
        std::vector<Tile *> resources;
        std::vector<fpga::RouteCutNode> cuts;
        const RouteDesign::RouteTask *requester = nullptr;
        for (const auto &input : inputs)
            if (!router.routeTaskIsComplete(input) && input.to && input.to->tile.peer &&
                std::ranges::find(resources, input.to->tile.peer) == resources.end())
                resources.push_back(input.to->tile.peer);

        const bool outer_trunk = router.route_progress_stage == MOVING_TRUNKS_STAGE_INDEX &&
            router.active_route_request && !router.active_route_request->previous;
        const RouteReplacementBudget landing_work(outer_trunk ? moving_trace_budget : initial_moving_placement_states,
                                                   RouteReplacementBudget::Limit::cap);
        // Prove all affected transit routes together under one allowance for the placement.
        // Called by select_resource() once every input has a provisional Landing.
        // The diagnostic lists the distinct physical nodes submitted to the replacement search.
        const auto prove = [&]
        {
            if (!requester)
                return true;
            if (RouteReplacementBudget::exhausted())
                return false;
            size_t fallback = 0;
            const size_t before = RouteReplacementBudget::workLeft(fallback);
            const bool replaced = router.replacePreemptedRoutes(*requester, cuts, {});
            if (router.active_route_request &&
                routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", router.active_route_request->request.net_name))
            {
                std::cout << "MOVING_INPUT_TRANSIT net=" << std::quoted(router.active_route_request->request.net_name)
                          << " cuts=" << cuts.size() << " replaced=" << replaced
                          << " states=" << before - RouteReplacementBudget::workLeft(fallback)
                          << " limit=" << before << " budget_exhausted=" << RouteReplacementBudget::exhausted();
                for (const auto &cut : cuts)
                    std::cout << " (" << cut.tile.x << ',' << cut.tile.y << ")/DST_" << cut.node;
                std::cout << '\n';
            }
            if (replaced)
                reclaimShared();
            return replaced;
        };

        // Select compatible paths for each moved resource before publishing a replacement.
        // Called by allocate() and recursively from confirm() for the next resource.
        // Each resource has separate input mappings and packing choices.
        const auto select_resource = [&](const auto &self, size_t index) -> bool
        {
            if (index == resources.size())
                return prove();
            if (!routeSearchHasStackRoom() || router.routeStageSearchCancelled())
                return false;
            auto *resource = resources[index];
            auto *crossbar = Device::current().routeTile(*resource);
            if (!crossbar)
                return self(self, index + 1);
            std::vector<fpga::ElementPackingChoice> placements;
            for (const auto &input : inputs)
                if (input.to && input.to->tile.peer == resource &&
                    std::ranges::find(placements, input.to, &fpga::ElementPackingChoice::inst) == placements.end())
                    placements.push_back({input.to, input.to->pos});

            const PlacementLandingNodes unused;
            bool found_free = false;
            // Hold this group's free nodes until every replacement succeeds or this choice unwinds.
            // Called by placementInputsCanGround() for each compatible set of input paths.
            // Each claim owns different leases and must release only its own nodes on failure.
            const auto confirm = [&](std::span<const InputLandingAllocation> selected)
            {
                const auto first_claim = claims.size();
                const auto first_cut = cuts.size();
                const auto *previous = requester;
                for (const auto &path : std::views::reverse(selected))
                {
                    path.transit_cuts.for_each_set_bit([&](int dst)
                    {
                        requester = path.input;
                        cuts.push_back({path.tile->coord, CB_NODE_DST, dst});
                        return false;
                    });
                    auto &claim = claims.emplace_back(Claim{path, {}});
                    lease(claim);
                }
                found_free |= cuts.size() == first_cut;
                if (self(self, index + 1))
                    return true;
                while (claims.size() > first_claim)
                {
                    claims.back().release();
                    claims.pop_back();
                }
                cuts.resize(first_cut);
                requester = previous;
                return false;
            };
            if (placementInputsCanGround(router, *resource, placements, *crossbar, &unused,
                                         nullptr, {}, inputs, confirm))
                return true;
            return !found_free && router.moving_trunks_stage && router.route_preemption_enabled &&
                   router.canCutRoutes() && !RouteReplacementBudget::exhausted() &&
                   placementInputsCanGround(router, *resource, placements, *crossbar, &unused,
                                            nullptr, {}, inputs, confirm, true);
        };
        return select_resource(select_resource, 0);
    }

    // Transfer this input's leases to its synchronous route search, including same-signal sharing.
    // Called by RouteDesign::moveInputSources() immediately before routing the owning input.
    void handoff(const RouteDesign::RouteTask &input)
    {
        const auto mine = std::ranges::find_if(claims, [&](const Claim &claim)
        { return claim.path.input == &input; });
        if (mine == claims.end())
            return;
        releaseOverlappingLeases(mine->path);
        claims.erase(mine);
    }

    // Reclaim the unconsumed parts of shared Landings before another input starts.
    // Called by allocate(), HeldInputHandoff and RouteDesign::moveInputSources().
    // Each pending input can hold different leases.
    void reclaimShared()
    {
        if (std::ranges::any_of(claims, &Claim::handed_to_nested_route))
            return;
        for (auto &claim : claims)
            lease(claim);
    }

    class HeldInputHandoff
    {
        MovingInputLandings *owner = nullptr;
        const RouteDesign::RouteTask *input = nullptr;

    public:
        // Protect an enclosing reservation before lending it to the same input in a child move.
        // Called by RouteDesign::rerouteMovedOutputs() while the enclosing input loop is still active.
        // Each enclosing call owns a distinct set of reservations that must be searched in stack order.
        HeldInputHandoff(RouteDesign &router, const RouteDesign::RouteTask &output, bool held_sink)
        {
            if (!held_sink)
                return;
            for (auto *scope = current; scope && &scope->router == &router; scope = scope->previous)
            {
                const auto claim = std::ranges::find_if(scope->claims, [&](const Claim &candidate)
                {
                    const auto &pending = *candidate.path.input;
                    return !candidate.handed_to_nested_route && pending.net == output.net &&
                           pending.to == output.to && pending.to_port == output.to_port &&
                           pending.net_name == output.net_name;
                });
                if (claim == scope->claims.end())
                    continue;
                owner = scope;
                input = claim->path.input;
                owner->checkpoint.beforeHandoff(owner->claims);
                claim->handed_to_nested_route = true;
                owner->releaseOverlappingLeases(claim->path);
                router.rememberFailureDecision(std::format(
                    "MOVING_HELD_INPUT_HANDOFF net=\"{}\"", output.net_name));
                break;
            }
        }

        HeldInputHandoff(const HeldInputHandoff &) = delete;
        HeldInputHandoff &operator=(const HeldInputHandoff &) = delete;

        // Return unused leases or keep the route just attached by the nested call.
        // Called on scope exit in RouteDesign::rerouteMovedOutputs().
        ~HeldInputHandoff()
        {
            if (!owner)
                return;
            const auto claim = std::ranges::find_if(owner->claims, [&](const Claim &candidate)
            { return candidate.path.input == input; });
            if (owner->router.routeTaskIsComplete(*input))
                owner->claims.erase(claim);
            else
                claim->handed_to_nested_route = false;
            owner->reclaimShared();
        }
    };
};

// The second pass can move neighbors to complete placements found in the first.
// Preserve their priority over sites that also need a transit replacement.
struct RouteDesign::SinkLandingOrder
{
    bool skipped_transit = false;
    size_t held_trigger_routes = 0;
    std::optional<Coord> first_held_site;
    absl::flat_hash_set<uint64_t> free_sites;
    absl::flat_hash_set<uint64_t> connected_input_sites;

    struct RejectedOutput
    {
        uint64_t site;
        std::vector<std::tuple<rtl::Inst *, Tile *, int>> placement;
        std::vector<Wire> trigger;

        // Match every moved endpoint, including passthroughs, and the leased input path.
        // Called by sinkMoving() before repeating an output proof with child moves enabled.
        // Each physical arc and each endpoint slot can change the available output paths.
        bool matches(std::span<rtl::Inst *const> endpoints, std::span<const Wire> path) const
        {
            if (placement.size() != endpoints.size())
                return false;
            for (size_t i = 0; i < endpoints.size(); ++i)
            {
                auto *cell = endpoints[i];
                const auto &[member, tile, pos] = placement[i];
                if (member != cell || cell->tile.peer != tile || cell->pos != pos)
                    return false;
            }
            return std::ranges::equal(trigger, path, samePhysicalFragment);
        }
    };
    std::optional<std::vector<RejectedOutput>> rejected_outputs;
};

class MovingCandidateTiming
{
    using Clock = scalepnr::ElapsedClock;
    Clock::time_point last;
    const char *endpoint;
    Coord at;
    int pos;
    std::optional<bool> held;

  public:
    // Save the trial position before a rejected placement can restore the old cell.
    // Called by finish_reached_sink(), finish_placement() and reconnect_driver() when profiling.
    MovingCandidateTiming(const char *endpoint, const rtl::Inst *cell, std::optional<bool> held)
        : last(Clock::now()), endpoint(endpoint), at(cell->tile.peer->coord), pos(cell->pos), held(held)
    {
    }

    // Measure the fixed retrace, publication, incident routing and rollback in separate intervals.
    // Called by finish_reached_sink(), publish_move(), finish_placement() and reconnect_driver().
    void report(std::string_view phase, std::string_view reason = {})
    {
        const auto now = Clock::now();
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(now - last).count();
        std::cout << std::format("MOVING_CANDIDATE endpoint={} site=({},{})/{} held={} phase={} us={} reason={}\n",
            endpoint, at.x, at.y, pos, !held ? "unspecified" : *held ? "true" : "false", phase, us, reason);
        last = now;
    }
};

#ifndef TIMEOUT_CONTROL_IGNORE_IN_FIRST_MOVING_ATTEMPT
#define TIMEOUT_CONTROL_IGNORE_IN_FIRST_MOVING_ATTEMPT 1
#endif

// Return a timed-out held placement to its owner for rollback and one pass with child moves.
// Called by moveSinkAndReconnect() and routeWithDriverMoving().
static bool tryFirstMovingAttempt(RouteDesign &router, const RouteDesign::RouteTask &task,
                                  const MovingRollback &original, bool owns_restart,
                                  bool &needs_child_moves, absl::FunctionRef<bool()> search)
{
    using Policy = RouteSearchBudget::MovingTimeoutPolicy;
    // A sink traced by the driver shares the driver's pass and rollback boundary.
    if (!owns_restart || RouteSearchBudget::moving_timeout != Policy::hard)
        return search();
    const char *setting = std::getenv("TIMEOUT_CONTROL_IGNORE_IN_FIRST_MOVING_ATTEMPT");
    const bool retry = setting ? std::string_view(setting) == "1" : TIMEOUT_CONTROL_IGNORE_IN_FIRST_MOVING_ATTEMPT;
    if (!retry)
        return search();

    const on_return restore([] { RouteSearchBudget::moving_timeout = Policy::hard; });
    RouteSearchBudget::moving_timeout = original.outermost() ? Policy::retry_search_and_connection
                                                            : Policy::retry_search;
    try
    {
        return search();
    }
    catch (const RouteSearchBudget::FirstMovingAttemptTimeout &timeout)
    {
        needs_child_moves = true;
        const auto event = std::format("MOVING_FIRST_ATTEMPT_TIMEOUT net=\"{}\" timer={} allow_child_moves=true",
                                       task.net_name, timeout.what());
        router.rememberFailureDecision(event);
        PNR_LOG1("ROUT", "{}", event);
        return false;
    }
}

// Recognize one sink connection even when a generated output replaces the original driver pin.
// Called by appendMovingConnection(), sinkMoving(), collectMovedConnections() and routeWithDriverMoving().
static bool sameMovingConnection(const RouteDesign::RouteTask &left,
                                 const RouteDesign::RouteTask &right)
{
    return left.net == right.net && left.to == right.to && left.to_port == right.to_port &&
           left.net_name == right.net_name &&
           samePhysicalSource(left.from, left.from_port, right.from, right.from_port);
}

// Keep the first physical route selected for each connection incident on a moved cell.
// Called by sinkMoving(), driverMoving() and collectMovedConnections().
// Each candidate needs its own sink pin, branch name and upstream driver comparison.
static void appendMovingConnection(std::vector<RouteDesign::RouteTask> &connections,
                                   const RouteDesign::RouteTask &task)
{
    for (auto &existing : connections)
    {
        if (!sameMovingConnection(existing, task))
            continue;
        // Preserve the selected physical Takeoff. Only the same output can share search state.
        if (existing.from == task.from && existing.from_port == task.from_port)
            mergeRouteTaskState(existing, task);
        return;
    }
    connections.push_back(task);
}

// Start Moving sinks at their original Tile and placement slot.
// Called by moveUnfinishedDestinationImpl(), Fanout routing and the Moving regressions.
bool RouteDesign::moveSinkAndReconnect(
    const RouteTask &task, std::vector<RouteTask> *moved_tasks,
    const RouteTask *trigger_task, std::string *fail_reason,
    bool replay_failed_candidates, bool *already_complete,
    MovingConnectionFailure *parent_failure, bool *parent_needs_child_moves, bool *driver_attempted)
{
    auto *sink = task.to;
    const auto origin = sink && sink->tile.peer
        ? std::pair{sink->tile->coord, sink->pos} : std::pair{Coord{-1, -1}, -1};
    return moveSinkAndReconnect(task, moved_tasks, trigger_task, fail_reason, replay_failed_candidates,
                                already_complete, parent_failure, parent_needs_child_moves, origin,
                                false, nullptr, driver_attempted);
}

// Retain failed output slots on an exhausted sink pass and retry sites that can benefit from child moves.
// Called by moveUnfinishedDestinationImpl(), routeWithDriverMoving(), Fanout routing and the Moving regressions.
bool RouteDesign::moveSinkAndReconnect(
    const RouteTask &task, std::vector<RouteTask> *moved_tasks,
    const RouteTask *trigger_task, std::string *fail_reason,
    bool replay_failed_candidates, bool *already_complete,
    MovingConnectionFailure *parent_failure, bool *parent_needs_child_moves,
    std::pair<Coord, int> origin, bool allow_child_moves, SinkLandingOrder *parent_landing_order,
    bool *driver_attempted)
{
    ActiveRouteRequest repair(*this, trigger_task ? *trigger_task : task, true);
    TaskCongestionDiagnostic diagnostic(*this, repair.request, __func__);
    MovingRollback original(&active_route_request->cuts);
    MovingRollback::changing(task.net);
    MovingRollback::rememberStorage(task.to);
    if (!original.canMove(moving_depth_limit) && !routeTaskIsComplete(task))
    {
        constexpr auto reason = "sink move reached the placement depth limit";
        if (fail_reason)
            *fail_reason = reason;
        rememberFailureDecision(std::format("MOVING_DESTINATION_REJECT net=\"{}\" reason=\"{}\"",
                                            task.net_name, reason));
        return false;
    }
    MovingConnectionFailure connection_failure;
    if (parent_failure)
        std::swap(connection_failure, *parent_failure);
    bool needs_child_moves = false;
    bool *held_neighbors = allow_child_moves ? nullptr : &needs_child_moves;
    bool blocked_by_owner = false;
    original.holdNeighbors(allow_child_moves ? nullptr : &blocked_by_owner);
    auto *sink = task.to;
    const uintptr_t cluster_key = sink ? movingClusterKey(sink) : 0;
    auto &tried = move_tried_placements[cluster_key];
    const size_t earlier_choices = tried.size();
    const int earlier_failed_scans = move_failed_scans[cluster_key];
    const on_return leave_trace([&]
    {
        tried.resize(earlier_choices);
        move_failed_scans[cluster_key] = earlier_failed_scans;
    });
    std::string local_reason, recursive_connection_failure;
    if (!fail_reason)
        fail_reason = &local_reason;
    std::vector<RouteTask> displaced_outputs;
    size_t held_input_failures = 0;
    SinkLandingOrder local_order;
    if (!parent_landing_order && !allow_child_moves)
        local_order.rejected_outputs.emplace();
    auto &landing_order = parent_landing_order ? *parent_landing_order : local_order;
    if (parent_landing_order && allow_child_moves && landing_order.rejected_outputs)
    {
        // The driver restarts in a separate sink call. Its first call restored
        // tried, so exclude the failed slots again only for this child pass.
        if (landing_order.rejected_outputs->size() == moving_depth_limit)
        {
            tried.insert(tried.end(), landing_order.free_sites.begin(), landing_order.free_sites.end());
            landing_order.free_sites.clear();
        }
        else
        {
            // Mixed passes can have different incident routes after the driver probe.
            landing_order.rejected_outputs.reset();
        }
    }
    // Reconnect the sink and remember which held placements reached every input.
    // Called by sinkMoving() before advancing from the reached placement.
    const auto finish_placement = [&](MovedRouteConnections &connections,
                                      const std::vector<RouteTask> &affected)
    {
        if (held_neighbors && parent_landing_order)
            ++parent_landing_order->held_trigger_routes;
        std::optional<MovingCandidateTiming> timing;
        if (sink && sink->tile.peer && routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
            timing.emplace("sink", sink, held_neighbors != nullptr);
        for (const auto &output : connections.outputs)
            appendUniqueRouteTask(displaced_outputs, output);

        MovingConnectionFailure current_failure;
        // Reconnect nearby Fanouts before remote inputs can consume their
        // branches and force another whole driver tree to move. Keep driver
        // relocation in its existing input order for the fixed trunk retrace.
        if (connections.inputs.size() > 1)
        {
            // Identify placed Fanouts near the new sink before Landing leases reference the input tasks.
            // Called by moveSinkAndReconnect() while reconnecting a selected placement.
            const auto nearby_fanout = [](const RouteTask &input)
            {
                return input.fanout && input.from && input.to && input.from->tile.peer && input.to->tile.peer &&
                       withinSearchWindow(input.from->tile->coord, input.to->tile->coord,
                                          fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
            };
            std::stable_partition(connections.inputs.begin(), connections.inputs.end(), nearby_fanout);
        }
        const bool inputs_completed = moveInputSources(connections.inputs, fail_reason, current_failure,
                                                       true, displaced_outputs, held_neighbors);
        if (inputs_completed)
        {
            // A later output failure rolls back the routes. Keep only the site
            // for the preferred search when Moving is allowed to move neighbors.
            if (held_neighbors && (moving_trunks_stage || task.fanout) && sink && sink->tile.peer)
            {
                if (!landing_order.first_held_site)
                    landing_order.first_held_site = sink->coord;
                landing_order.connected_input_sites.insert(placementKey(sink->coord, sink->pos));
            }
            const InputRouteProtection protected_inputs(*this, connections.inputs);
            // Keep distance order if changing sites would separate a locally connected input.
            // Called by finish_placement() before ordering the displaced output branches.
            // Each input has its own physical source placement and net.
            const bool no_local_input = std::ranges::none_of(connections.inputs, [&](const RouteTask &input)
            {
                return input.net && !input.net->distributed_source &&
                       (input.to != task.to || input.to_port != task.to_port) &&
                       input.from && input.to && input.from->tile.peer && input.to->tile.peer &&
                       input.from->tile.peer == input.to->tile.peer;
            });
            if (rerouteMovedOutputs(displaced_outputs, fail_reason, current_failure,
                                    held_neighbors, no_local_input) &&
                finishUnfinishedMovedConnections(*this, connection_failure, fail_reason, current_failure,
                                                 held_neighbors) &&
                !routeStageSearchCancelled())
            {
                if (moved_tasks)
                    for (const auto &connection : affected)
                        appendUniqueRouteTask(*moved_tasks, connection);
                fail_reason->clear();
                return true;
            }
        }

        else if (held_neighbors)
            ++held_input_failures;

        recursive_connection_failure = fail_reason->empty()
            ? "recursive destination connection did not complete" : *fail_reason;
        logRouteTaskDecision(inputs_completed ? "destination.recursive_output_reject"
                                              : "destination.recursive_input_reject",
                             trigger_task ? *trigger_task : task, recursive_connection_failure);
        if (timing)
            timing->report("reconnect", *fail_reason);
        connection_failure.task = std::move(current_failure.task);
        connection_failure.reason = std::move(current_failure.reason);
        connection_failure.published_move = false;
        displaced_outputs.clear();
        original.restore();
        if (timing)
            timing->report("rollback");
        return false;
    };
    // Trace the sink under the active pass's placement policy.
    // Called by moveSinkAndReconnect() before and after the optional restart.
    const auto trace_sink = [&]
    {
        return sinkMoving(task, trigger_task, fail_reason, replay_failed_candidates,
                          already_complete, recursive_connection_failure, finish_placement, origin,
                          landing_order, held_neighbors == nullptr);
    };
    bool completed = tryFirstMovingAttempt(*this, task, original, !allow_child_moves && !parent_needs_child_moves,
                                           needs_child_moves, trace_sink);
    needs_child_moves |= blocked_by_owner;
    if (!completed && !parent_landing_order && !allow_child_moves && landing_order.skipped_transit)
        needs_child_moves = true;
    if (!completed && needs_child_moves && !routeStageSearchCancelled())
    {
        if (parent_needs_child_moves)
            *parent_needs_child_moves = true;
        else
        {
            original.restore();
            displaced_outputs.clear();
            // A full pass may have failed some fixed retraces or reached a held
            // neighbor. Retry those slots, but keep failed output proofs from
            // spending the remaining trials before a new site can be reached.
            tried.resize(earlier_choices);
            if (!original.canMove(moving_depth_limit) && landing_order.rejected_outputs)
            {
                for (const auto &rejected : *landing_order.rejected_outputs)
                {
                    tried.push_back(rejected.site);
                    landing_order.free_sites.erase(rejected.site);
                }
            }
            move_failed_scans[cluster_key] = earlier_failed_scans;
            original.restartWithChildMoves();
            held_neighbors = nullptr;
            // Every sink trial reached the trigger but lost another input.
            // Keep the sink in place while trying the original Fanout driver once.
            if (driver_attempted && original.outermost() && held_input_failures == moving_depth_limit)
            {
                *driver_attempted = true;
                logRouteTaskDecision("destination.placement.try_driver_before_children", task);
                RouteTask fanout = task;
                MovingConnectionFailure failure;
                completed = routeWithDriverMoving(fanout, moved_tasks, nullptr, nullptr, nullptr, nullptr, &failure);
                if (completed)
                    fail_reason->clear();
            }
            if (!completed && !routeStageSearchCancelled())
            {
                logRouteTaskDecision("destination.placement.restart_allow_child_moves", task);
                completed = trace_sink();
            }
        }
    }
    if (completed)
        completed = repair.finish(true);
    if (!completed)
    {
        original.restore();
        connection_failure.published_move = false;
        if (already_complete)
            *already_complete = false;
        if (parent_failure)
            *parent_failure = std::move(connection_failure);
    }
    return completed;
}

// Find a compact group of signal drivers separated from the old sink by more than its padded span.
// Called by RouteDesign::sinkMoving() for Moving Trunks and Moving Destinations.
// Each input has a distinct physical owner and placement that a Crossbar mask cannot describe.
static std::optional<RoutePlacementBounds> distantInputGroup(
    std::span<const RouteDesign::RouteTask> inputs, Coord origin)
{
    std::optional<RoutePlacementBounds> group;
    const rtl::Inst *first_driver = nullptr;
    bool multiple_drivers = false;
    for (const auto &input : inputs)
    {
        if (!input.net || input.net->distributed_source)
            continue;
        if (!input.from || !input.from->tile.peer)
            return std::nullopt;
        const Coord at = input.from->tile->coord;
        if (!group)
        {
            group.emplace(at, at);
            first_driver = input.from;
        }
        multiple_drivers |= first_driver != input.from;
        group->minimum.x = std::min(group->minimum.x, at.x);
        group->minimum.y = std::min(group->minimum.y, at.y);
        group->maximum.x = std::max(group->maximum.x, at.x);
        group->maximum.y = std::max(group->maximum.y, at.y);
    }
    if (!multiple_drivers)
        return std::nullopt;
    auto &[lo, hi] = *group;
    const Coord closest{std::clamp(origin.x, lo.x, hi.x), std::clamp(origin.y, lo.y, hi.y)};
    constexpr int margin = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
    if (routeSquareDistance(origin, closest) <= routeSquareDistance(lo, hi) + 2 * margin)
        return std::nullopt;
    lo = lo - Coord{margin, margin};
    hi = hi + Coord{margin, margin};
    return group;
}

// Trace sink sites, favoring routed loads after output failures and avoiding repeated Takeoff moves.
// Called by RouteDesign::moveSinkAndReconnect() through trace_sink().
bool RouteDesign::sinkMoving(
    const RouteTask &task, const RouteTask *trigger_task, std::string *fail_reason,
    bool replay_failed_candidates, bool *already_complete,
    const std::string &recursive_connection_failure, FinishSinkPlacement finish_placement,
    std::pair<Coord, int> search_origin, SinkLandingOrder &landing_order, bool allow_child_moves)
{
    if (route_stage_failed)
        return false;
    if (already_complete)
        *already_complete = false;
    // Keep immutable endpoint lookups bounded to this focused search; packing
    // still checks every candidate against the current reservations and leases.
    std::optional<fpga::PinLookupCache> pin_lookup_cache;
    if (!fpga::PinLookupCache::active() &&
        !std::getenv("SCALEPNR_ENDPOINT_DEBUG"))
        pin_lookup_cache.emplace();
    // The saved focus trigger is not part of the queues retargeted during
    // source legalization. Resolve it too, before finding anchors or reserving
    // terminals; otherwise it disagrees with the current incident bindings.
    RouteTask route_task = trigger_task ? *trigger_task : task;
    canonicalizeRouteTaskSource(route_task);
    // A nested relocation may already have completed this queued endpoint.
    // Do not build placement/input work merely to discover that fact again.
    if (routeTaskIsComplete(route_task))
    {
        if (already_complete)
            *already_complete = true;
        ++route_stats.already_complete;
        return true;
    }

    const bool nearby_nested_input = active_route_request && active_route_request->previous &&
        route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX && !route_task.fanout &&
        recursive_connection_failure.empty() &&
        route_task.from && route_task.to && route_task.from->tile.peer && route_task.to->tile.peer &&
        withinSearchWindow(route_task.from->coord, route_task.to->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
    if (nearby_nested_input && route_detail::visitMovingConnectionImpl(*this, route_task,
            /*allow_complete_victim=*/false, MovingForwardProbe::normal, nullptr, /*nearby_wider_only=*/true))
    {
        if (fail_reason)
            fail_reason->clear();
        return true;
    }

    TaskCongestionDiagnostic diagnostic(*this, route_task,
                                        "Moving forward placement");

    // Sample packing once per resource tile for the selected task, including
    // successful searches whose temporary packing trace would otherwise vanish.
    const char *packing_audit_name =
        std::getenv("SCALEPNR_MOVING_PACKING_AUDIT");
    const bool packing_audit =
        packing_audit_name && *packing_audit_name &&
        route_task.net_name.find(packing_audit_name) != std::string::npos;
    bool audit_candidate = false;
    std::unordered_set<Tile *> audited_resources;
    std::unordered_set<Tile *> audited_crossbars;
    std::optional<fpga::CongestionAuditIndex> packing_ownership;
    uint64_t packing_ownership_revision = 0;
    failure_packing_trace.reset();
    failure_packing_net.clear();
    failure_candidate_directory.clear();
    bool replaying = false;
    size_t replay_states = 0, replay_state_limit = 0;
    size_t replay_output_limit = 16;
    bool replay_truncated = false, replay_images_truncated = false;
    size_t replay_candidate = 0, replay_frame = 0, replay_images = 0;
    std::ofstream replay_report, replay_manifest, replay_decisions;
    std::string replay_stem;
    long replay_trace_begin = 0;
    std::vector<rtl::Net *> replay_nets;
    std::optional<fpga::CongestionAuditIndex> replay_ownership_index;
    std::function<void(const std::string &)> replay_picture =
        [](const auto &) {};
    bool placement_depth_exhausted = false;
    // Stop live placement on routing cancellation and bound replay by its recorded state allowance.
    // Called by the packing probes, candidate enumeration and forward trace in sinkMoving().
    const std::function<bool()> move_search_cancelled = [&]()
    {
        if (placement_depth_exhausted)
            return true;
        // Bound diagnostic replay independently of the potentially huge real
        // search. Normal routing keeps its existing cancellation and search
        // limits.
        if (!replaying)
            return routeStageSearchCancelled();
        replay_truncated |= replay_states > replay_state_limit;
        return replay_truncated;
    };

    // Automatic traces retain candidate decisions and limit bulky detail.
    // Explicit tracing and replay retain full packing diagnostics.
    const char *packing_trace_setting =
        std::getenv("SCALEPNR_ROUTE_PACKING_TRACE");
    std::shared_ptr<std::FILE> packing_trace(
        packing_trace_setting && std::string_view(packing_trace_setting) == "0"
            ? nullptr
            : std::tmpfile(),
        [](std::FILE *file)
        {
            if (file)
                std::fclose(file);
        });
    const bool detailed_packing_trace =
        envFlagEnabled("SCALEPNR_ROUTE_PACKING_TRACE");
    auto packing_trace_enabled = [&]()
    {
        if (audit_candidate)
            return true;
        if (!packing_trace)
            return false;
        return pnr::movingPackingTraceEnabled(replaying ||
                                                  detailed_packing_trace,
                                              std::ftell(packing_trace.get()));
    };

    bool automatic_detail_exhausted = false;
    // The automatic trace only grows. Stop querying its length once detailed output is disabled.
    // Called by packing detail notes, slot packing and the Forward placement trace in sinkMoving().
    const auto packing_details_enabled = [&]()
    {
        if (audit_candidate || (replaying && replay_report.is_open()))
            return true;
        if (!packing_trace)
            return false;
        if (detailed_packing_trace || replaying)
            return true;
        if (!automatic_detail_exhausted)
            automatic_detail_exhausted = !pnr::movingPackingDetailsEnabled(false, std::ftell(packing_trace.get()));
        return !automatic_detail_exhausted;
    };

    auto packing_note = [&](auto &&message)
    {
        if (audit_candidate)
        {
            PackingTrace(stdout, replay_report)(
                std::forward<decltype(message)>(message));
            return;
        }

        if (packing_trace_enabled() ||
            (replaying && !packing_trace && replay_report.is_open()))
            PackingTrace(packing_trace.get(), replay_report)(
                std::forward<decltype(message)>(message));
    };

    // Write a packing detail entry while its diagnostic allowance is active.
    // Called by the cluster's recursive slot packing in sinkMoving().
    const auto packing_detail = [&](auto &&message)
    {
        if (packing_details_enabled())
            packing_note(std::forward<decltype(message)>(message));
    };

    // Retain forwarding choices independently of verbose congestion audits.
    // An outer congestion trace also traces millions of internal input-proof
    // states; these compact decisions must survive without enabling that cost.
    std::ofstream forward_decisions;
    if (packing_trace)
    {
        forward_decisions.open(failureArtifactDirectory() /
                                   "routing_forward_search.txt",
                               std::ios::app);
        forward_decisions << "MOVING_SEARCH_BEGIN route="
                          << std::quoted(route_task.net_name)
                          << " stage=" << std::quoted(route_progress_stage_name)
                          << '\n';
    }

    packing_note(
        [&]
        {
            return std::format(
                "net={}\nfrom={}/{}\nto={}/{}", route_task.net_name,
                instNameForDump(route_task.from), route_task.from_port,
                instNameForDump(route_task.to), route_task.to_port);
        });
    auto set_fail = [&](std::string reason)
    {
        packing_note([&] { return "MOVING_FAILED " + reason; });
        failure_packing_trace = packing_trace;
        failure_packing_net = route_task.net_name;
        if (!recursive_connection_failure.empty())
            reason = recursive_connection_failure + "; no alternative parent placement; " + reason;
        rememberFailureDecision(std::format(
            "MOVING_DESTINATION_REJECT net=\"{}\" reason=\"{}\"", route_task.net_name, reason));
        if (fail_reason)
            *fail_reason = std::move(reason);
    };

    rtl::Inst *inst = task.to;
    if (!inst || !inst->tile.peer || isIoBuffer(*inst, Tech::current().buffers_ports))
    {
        set_fail("endpoint is not movable");
        return false;
    }

    std::vector<rtl::Inst *> move_cluster = destinationMoveCluster(*inst);
    if (enclosingMoveUsesPlacementFrom(*this, move_cluster))
    {
        set_fail("a completed enclosing route already uses this placement");
        return false;
    }

    std::optional<RoutePlacementBounds> preferred_group;
    for (rtl::Inst *member : move_cluster)
    {
        if (!member)
            continue;
        const auto inputs = movingInputTasks(*member, route_task.net);
        if (const auto invalid = movingInputEndpointFailure(inputs); !invalid.empty())
        {
            set_fail(invalid);
            return false;
        }
        if (member == inst && (moving_trunks_stage ||
                               (route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX && route_task.fanout)))
            preferred_group = distantInputGroup(inputs, search_origin.first);
    }

    // A feedback input can route into an active parent, but cannot relocate it
    // while the parent's other inputs are being routed.
    if (!moving_input_cells.insert(inst).second)
    {
        set_fail(
            "recursive destination relocation reached an active feedback cell");
        return false;
    }

    struct ActiveDestination
    {
        std::unordered_set<rtl::Inst *> &active;
        rtl::Inst *inst;

        // Remove the destination from the active recursion set when its attempt ends.
        // Called on scope exit in RouteDesign::sinkMoving().
        ~ActiveDestination()
        {
            active.erase(inst);
        }

    } active_destination{moving_input_cells, inst};

    uintptr_t inst_key = movingClusterKey(inst);
    // Check whether this focus completed an earlier Moving subsequence.
    bool marked_finished = movingInstIsFinished(move_finished_insts, inst);
    // A later source-tree invalidation can make that completion mark stale.
    if (marked_finished)
    {
        // Validate the mark against current physical route completion.
        bool incident_complete = allIncidentRoutesComplete(*inst);
        // Keep stable placement only while every incident route remains
        // complete.
        if (pnr::movingFinishedMarkIsValid(marked_finished, incident_complete))
        {
            // Explain why this endpoint is intentionally not moved again.
            set_fail("endpoint is marked finished");
            // No relocation is required for a still-complete focus.
            return false;
        }

        // Reopen the whole cluster so Generic and Fanout rerouting may move it
        // again.
        unmarkMovingClusterFinished(move_finished_insts, inst);
    }

    std::optional<fpga::Rect> packing_extent;
    {
        Tile *old_tile = &*inst->tile;
        int old_pos = inst->pos;
        Coord old_coord = old_tile->coord;
        auto moved_member = [&](rtl::Inst *candidate)
        {
            return std::find(move_cluster.begin(), move_cluster.end(),
                             candidate) != move_cluster.end();
        };

        // Generated endpoints share Moving ownership but are rehomed after the
        // real packed cluster, avoiding combinatorial placement permutations.
        std::vector<rtl::Inst *> moving_endpoint_closure = move_cluster;
        pnr::appendMovingEndpointChain(
            moving_endpoint_closure,
            [](rtl::Inst *member)
            {
                return member ? generatedPassthroughNeighbors(*member)
                              : std::vector<rtl::Inst *>{};
            });
        auto moved_endpoint = [&](rtl::Inst *candidate)
        {
            return std::find(moving_endpoint_closure.begin(),
                             moving_endpoint_closure.end(),
                             candidate) != moving_endpoint_closure.end();
        };

        std::unordered_set<rtl::Inst *> moving_endpoint_set(
            moving_endpoint_closure.begin(), moving_endpoint_closure.end());
        std::vector<rtl::Net *> incident_route_nets =
            incidentRouteNets(moving_endpoint_set, route_task.net);
        for (auto *net : incident_route_nets)
            if (net && !movementDefersProtectedTree(net->route_protected, net->distributed_source))
                MovingRollback::changing(net);

        struct DetachedPassthrough
        {
            rtl::Inst *inst = nullptr;
            Tile *tile = nullptr;
            int pos = -1;
        };

        std::vector<DetachedPassthrough> detached_passthroughs;
        for (rtl::Inst *endpoint : moving_endpoint_closure)
        {
            if (!endpoint || moved_member(endpoint) ||
                !isGeneratedPassthroughInst(endpoint))
            {
                continue;
            }

            detached_passthroughs.push_back(
                {endpoint, endpoint->tile.peer ? &*endpoint->tile : nullptr,
                 endpoint->pos});
        }

        if (move_cluster.size() > 1)
        {
            for (rtl::Inst *member : move_cluster)
            {
                if (!member || !member->tile.peer ||
                    isIoBuffer(*member, Tech::current().buffers_ports))
                {
                    set_fail("strict move cluster contains non-movable member");
                    return false;
                }

            }

        }

        bool moving_debug = routeTaskDebugMatches(route_task);
        int forced_move_x = -1;
        int forced_move_y = -1;
        int forced_move_pos = -1;
        const char *forced_move_text =
            std::getenv("SCALEPNR_DEBUG_MOVE_TARGET");
        int forced_move_fields =
            forced_move_text
                ? std::sscanf(forced_move_text, "%d,%d,%d", &forced_move_x,
                              &forced_move_y, &forced_move_pos)
                : 0;
        bool force_move_target = moving_debug && forced_move_fields >= 2;
        if (moving_debug)
        {
            std::string cluster_members;
            for (rtl::Inst *member : move_cluster)
            {
                if (!cluster_members.empty())
                {
                    cluster_members += " | ";
                }

                cluster_members +=
                    member ? std::format(
                                 "{}:{}@{}", member->makeName(FULL_NAME_LIMIT),
                                 member->cell_ref.peer ? member->cell_ref->type
                                                       : std::string{},
                                 reinterpret_cast<uintptr_t>(member))
                           : std::string{"<null>"};
            }

            PNR_LOG1("ROUT",
                     "routeDesign moving debug: begin inst='{}' type='{}' "
                     "route='{}' "
                     "from='{}'/'{}' to='{}'/'{}' old=({},{})/{} cluster=[{}]",
                     inst->makeName(FULL_NAME_LIMIT), inst->cell_ref->type,
                     route_task.net_name,
                     route_task.from
                         ? route_task.from->makeName(FULL_NAME_LIMIT)
                         : std::string{},
                     route_task.from_port,
                     route_task.to ? route_task.to->makeName(FULL_NAME_LIMIT)
                                   : std::string{},
                     route_task.to_port, old_coord.x, old_coord.y, old_pos,
                     cluster_members);
        }

        std::vector<uint64_t> &tried = move_tried_placements[inst_key];
        const uint64_t old_key = placementKey(search_origin.first, search_origin.second);
        if (std::find(tried.begin(), tried.end(), old_key) == tried.end())
        {
            tried.push_back(old_key);
        }

        auto has_incident_route_binding = [&]()
        {
            for (rtl::Net *net : incident_route_nets)
            {
                if (!net)
                {
                    continue;
                }

                for (const rtl::NetRouteBinding &binding : net->routes)
                {
                    if (moved_endpoint(binding.from) ||
                        moved_endpoint(binding.to))
                    {
                        return true;
                    }

                }

            }

            return false;
        };

        bool trigger_touches_inst =
            moved_endpoint(route_task.from) || moved_endpoint(route_task.to);
        if (!has_incident_route_binding() && !trigger_touches_inst)
        {
            set_fail("move produced no affected routes");
            return false;
        }

        // Collect affected bindings for invalidation and recursive input
        // routing. Candidate selection checks local access, not end-to-end
        // incident routes.
        std::vector<RouteTask> candidate_route_tasks;
        auto add_candidate_route_task = [&](const RouteTask &candidate_task)
        { appendUniqueRouteTask(candidate_route_tasks, candidate_task); };
        for (rtl::Net *net : incident_route_nets)
        {
            if (net)
            {
                // Distributed protected sources use this same Moving
                // transaction; other infrastructure nets retain their
                // independent owner.
                if (!net->routeCanBePreempted() && !net->distributed_source)
                {
                    continue;
                }

                // Bindings can outlive source legalization. Normalize them
                // before constructing the incident tasks: otherwise the old
                // source's task reserves the trigger's physical input for a
                // second time. Keep the binding normalized too, so post-move
                // invalidation cannot requeue it.
                bool retargeted = false;
                bool empty_binding = false;
                for (auto &binding : net->routes)
                {
                    if (!moved_endpoint(binding.from) && !moved_endpoint(binding.to))
                        continue;
                    const auto *stored = fpga::routeBindingStorage(binding);
                    empty_binding |= !stored || stored->empty();
                    RouteTask current;
                    current.from = binding.from;
                    current.from_port = binding.from_port;
                    if (!canonicalizeRouteTaskSource(current))
                        continue;
                    binding.from = current.from;
                    binding.from_port = current.from_port;
                    indexSourceRoute(net, current.from, current.from_port);
                    retargeted = true;
                }
                if (retargeted)
                    net->invalidateRouteLookup();
                // Previously distinct adapters can already have been resolved
                // to the same output before this placement attempt started.
                if (empty_binding)
                    fpga::discardDuplicateEmptyBindings(*net);
                for (const rtl::NetRouteBinding &binding : net->routes)
                {
                    if ((!moved_endpoint(binding.from) &&
                         !moved_endpoint(binding.to)) ||
                        !binding.from || !binding.to ||
                        binding.route_name.empty())
                    {
                        continue;
                    }

                    add_candidate_route_task(RouteTask{
                        .from = binding.from,
                        .to = binding.to,
                        .net = net,
                        .from_port = binding.from_port,
                        .to_port = binding.to_port,
                        .net_name = binding.route_name,
                        .fanout = !net->distributed_source &&
                                  !moved_endpoint(binding.from) &&
                                  sourceTreeHasCompleteExit(
                                      *binding.from, binding.from_port)});
                }

            }

        }

        add_candidate_route_task(route_task);
        // Preserve an input to a receiver held by a completed outer route, even when
        // that receiver has no entry in moving_input_cells. Reconnection holds it too.
        // Direct feedback can still reconnect both directions inside the triggering move.
        auto *trigger_driver = movingSourcePlacementOwner(route_task.from);
        for (const auto &other : candidate_route_tasks)
        {
            if (!moved_endpoint(other.from) || moved_endpoint(other.to) || !other.to)
                continue;
            auto *held = movingPlacementTarget(other.to);
            if (held && held != trigger_driver && routeTaskIsComplete(other) &&
                movingOutputSinkHeld(*this, other, held))
            {
                PNR_LOG1("ROUT", "Moving preserved output to held input: net='{}' trigger='{}'",
                         other.net_name, route_task.net_name);
                set_fail("a completed output already drives an enclosing placement");
                return false;
            }
        }
        std::vector<std::pair<rtl::Inst *, std::string>> external_outputs;
        auto add_external_output =
            [&](rtl::Inst *source, const std::string &port)
        {
            const auto output = std::make_pair(source, port);
            if (std::find(external_outputs.begin(), external_outputs.end(),
                          output) == external_outputs.end())
                external_outputs.push_back(output);
        };

        // Bindings may survive without a logical connection; include both
        // forms. Outputs confined to the moving cluster do not require a fabric
        // takeoff.
        bool has_nearby_output = false;
        size_t connected_inputs = 0;
        size_t connected_loads = 0;
        Coord load_sum{0, 0};
        size_t most_upstream_inputs = 0;
        Coord upstream_site = search_origin.first;
        for (const RouteTask &other : candidate_route_tasks)
        {
            // Keep the heading of a forward trunk restart. During destination moves,
            // count completed inputs that would have to follow the sink.
            if (route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX && other.from &&
                !moved_endpoint(other.from) && moved_endpoint(other.to) && other.net &&
                !other.net->distributed_source && routeTaskIsComplete(other))
            {
                ++connected_inputs;
                auto *owner = movingSourcePlacementOwner(other.from);
                if (owner && owner->tile.peer)
                {
                    size_t upstream_inputs = 0;
                    for (const auto &input : movingInputTasks(*owner))
                        if (input.net && !input.net->distributed_source && routeTaskIsComplete(input))
                            ++upstream_inputs;
                    if (upstream_inputs > most_upstream_inputs)
                    {
                        most_upstream_inputs = upstream_inputs;
                        upstream_site = owner->coord;
                    }
                }
            }
            if (moved_endpoint(other.from) && !moved_endpoint(other.to) &&
                (!other.net || !other.net->void_net))
            {
                add_external_output(other.from, other.from_port);
                // Preserve both the original nearby loads and short branches connected during a previous attempt.
                const bool nearby = !has_nearby_output && other.to && other.to->tile.peer &&
                    (withinSearchWindow(old_coord, other.to->tile->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE) ||
                     (old_coord != search_origin.first &&
                      withinSearchWindow(search_origin.first, other.to->tile->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE)));
                if ((nearby || route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX) &&
                    other.to && other.to->tile.peer && routeTaskIsComplete(other))
                {
                    ++connected_loads;
                    load_sum += other.to->tile->coord;
                    has_nearby_output |= nearby;
                }
            }
        }

        // If most held sites lost the output tree, aim the existing short scan at
        // its loads before spending the child pass on more sites near the old sink.
        const bool prefer_loads = allow_child_moves && route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX &&
            route_task.fanout && connected_loads > 1 && landing_order.rejected_outputs &&
            landing_order.rejected_outputs->size() > moving_depth_limit / 2;
        if (prefer_loads)
        {
            const int count = static_cast<int>(connected_loads);
            const Coord center{load_sum.x / count, load_sum.y / count};
            constexpr Coord margin{fpga::ROUTE_DIRECTION_SWITCH_DISTANCE, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE};
            preferred_group = RoutePlacementBounds{center - margin, center + margin};
        }

        for (rtl::Inst *member : move_cluster)
        {
            for (rtl::Conn &conn : member->conns)
            {
                if (!conn.port_ref.peer ||
                    conn.port_ref->type != rtl::Port::PORT_OUT ||
                    conn.port_ref->is_global || conn.peer)
                    continue;
                for (auto *sink_ref : rtl::Conn::getSinks(conn))
                {
                    rtl::Conn *sink =
                        sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
                    if (sink && sink->inst_ref.peer &&
                        !moved_endpoint(sink->inst_ref.peer))
                    {
                        add_external_output(member, conn.port_ref->makeName());
                        break;
                    }

                }

            }

        }

        for (const RouteTask &other : candidate_route_tasks)
        {
            if (other.to == route_task.to &&
                other.to_port == route_task.to_port &&
                !sameRouteTask(other, route_task))
            {
                PNR_LOG1("ROUT",
                         "Moving duplicate input: sink='{}' port='{}' "
                         "trigger='{}' from='{}'/'{}' net={} other='{}' "
                         "from='{}'/'{}' net={}",
                         instNameForDump(other.to), other.to_port,
                         route_task.net_name, instNameForDump(route_task.from),
                         route_task.from_port,
                         reinterpret_cast<uintptr_t>(route_task.net),
                         other.net_name, instNameForDump(other.from),
                         other.from_port,
                         reinterpret_cast<uintptr_t>(other.net));
            }

        }

        struct MovedPlacement
        {
            rtl::Inst *inst = nullptr;
            Tile *tile = nullptr;
            int pos = -1;
        };

        std::vector<MovedPlacement> old_placements;
        std::string placement_reject_reason;
        old_placements.reserve(move_cluster.size());
        for (rtl::Inst *member : move_cluster)
        {
            old_placements.push_back(MovedPlacement{
                member, member && member->tile.peer ? &*member->tile : nullptr,
                member ? member->pos : -1});
            const auto &old = old_placements.back();
            // Record the original cluster before temporary candidate placements
            // begin.
            packing_note(
                [&]
                {
                    return std::format(
                        "ORIGINAL_MEMBER name={} tile=({},{}) pos={}",
                        instNameForDump(member),
                        old.tile ? old.tile->coord.x : -1,
                        old.tile ? old.tile->coord.y : -1, old.pos);
                });
        }

        auto restore_move_cluster = [&]()
        {
            for (MovedPlacement &old : old_placements)
            {
                if (!old.inst || !old.tile)
                {
                    continue;
                }

                if (old.inst->tile.peer)
                {
                    unplaceInst(*old.inst, "restore-move-cluster-current");
                }

                restoreInstPlacement(*old.inst, *old.tile, old.pos);
            }

        };

        auto unplace_move_cluster = [&](const char *reason)
        {
            for (rtl::Inst *member : move_cluster)
            {
                if (member && member->tile.peer)
                {
                    unplaceInst(*member, reason);
                }

            }

        };

        auto unplace_detached_passthroughs = [&](const char *reason)
        {
            for (DetachedPassthrough &detached : detached_passthroughs)
            {
                if (detached.inst && detached.inst->tile.peer)
                {
                    unplaceInst(*detached.inst, reason);
                }

            }

        };

        auto restore_detached_passthroughs_exact = [&]()
        {
            unplace_detached_passthroughs("restore-generated-endpoint-current");
            for (DetachedPassthrough &detached : detached_passthroughs)
            {
                if (detached.inst && detached.tile)
                {
                    restoreInstPlacement(*detached.inst, *detached.tile,
                                         detached.pos);
                }

            }

        };

        auto rehome_detached_passthroughs = [&]()
        {
            std::string blocked_endpoint;
            std::string blocked_reason;
            bool rehomed = pnr::resolveMovingEndpointDependencies(
                detached_passthroughs,
                [&](DetachedPassthrough &detached)
                {
                    std::string reason;
                    if (detached.inst && fpga::rehomeGeneratedPassthrough(
                                             *detached.inst, &reason))
                    {
                        return true;
                    }

                    blocked_endpoint =
                        detached.inst ? detached.inst->makeName(FULL_NAME_LIMIT)
                                      : std::string("<null>");
                    blocked_reason = reason;
                    return false;
                });
            if (!rehomed)
            {
                placement_reject_reason = "cannot rehome generated endpoint '" +
                                          blocked_endpoint +
                                          "': " + blocked_reason;
                unplace_detached_passthroughs(
                    "reject-generated-endpoint-rehome");
                return false;
            }

            return true;
        };

        auto restore_detached_passthroughs = [&]()
        {
            // Restore from live void-link anchors first, repairing endpoint
            // placements made stale by an earlier move; raw coordinates are the
            // final fallback.
            unplace_detached_passthroughs(
                "restore-generated-endpoint-from-anchor");
            std::string saved_reject_reason = placement_reject_reason;
            if (rehome_detached_passthroughs())
            {
                placement_reject_reason = std::move(saved_reject_reason);
                return;
            }

            placement_reject_reason = std::move(saved_reject_reason);
            restore_detached_passthroughs_exact();
        };

        struct AnchorTakeoff
        {
            const Wire &jump;
            std::vector<fpga::RouteCutNode> &released;
        };

        const auto placement_orders = clusterPlacementOrders(move_cluster);
        std::function<bool(const AnchorTakeoff *)> accept_move_placement;
        const bool single_register = move_cluster.size() == 1 && move_cluster.front() == route_task.to &&
                                     fpga::elementTypeForInst(*route_task.to) == fpga::ELEMENT_FD;
        size_t unreachable_landing_positions = 0;
        // Pack the cluster at the candidate resource and check Landing before accepting it.
        // Called by the Forward placement probe in scan_move_candidate().
        auto place_move_cluster = [&](Tile &tile,
                                      std::vector<rtl::Inst *> *placed,
                                      bool require_endpoint_rehome,
                                      const AnchorTakeoff *takeoff,
                                      const Tile &crossbar, const NodeMask *reachable_inputs)
        {
            if (placed)
            {
                placed->clear();
            }

            auto clear_placed = [&]()
            {
                if (!placed)
                {
                    return;
                }

                for (auto it = placed->rbegin(); it != placed->rend(); ++it)
                {
                    if (*it && (*it)->tile.peer)
                    {
                        unplaceInst(**it, "reject-cluster-placement");
                    }

                }

                placed->clear();
            };

            auto try_order = [&](const std::vector<rtl::Inst *> &order)
            {
                packing_detail("PACKING_ORDER");
                for (rtl::Inst *member : order)
                    packing_detail(
                        [&] { return "  member=" + instNameForDump(member); });
                // Check each physical slot and recurse for positions with reachable Landing.
                // Called by try_order() and recursively for each eligible position.
                auto place_member = [&](auto &&self, size_t index) -> bool
                {
                    if (move_search_cancelled())
                        return false;
                    if (index >= order.size())
                    {
                        // Endpoint lanes are part of candidate packing
                        // legality. A blocked lane backtracks through other
                        // cluster positions in this tile.
                        if (require_endpoint_rehome &&
                            !rehome_detached_passthroughs())
                        {
                            packing_note(
                                [&]
                                {
                                    return "ENDPOINT_REHOME_REJECT " +
                                           placement_reject_reason;
                                });
                            if (replaying)
                                replay_picture("endpoint rehome rejected: " +
                                               placement_reject_reason);
                            return false;
                        }

                        const bool accepted =
                            !accept_move_placement || accept_move_placement(takeoff);
                        if (replaying)
                        {
                            replay_picture(
                                accepted ? "WOULD_ACCEPT (diagnostic only)"
                                         : placement_reject_reason);
                            // Explore remaining packing positions without
                            // committing a route or treating an unexpected
                            // diagnostic success as routing success.
                        }

                        else if (accepted)
                            return true;
                        packing_note(
                            [&]
                            {
                                return "PACKED_BUT_LANDING_OR_SUPPORT_"
                                       "REJECT " +
                                       placement_reject_reason;
                            });
                        unplace_detached_passthroughs(
                            "reject-unreachable-landing");
                        return false;
                    }

                    rtl::Inst *member = order[index];
                    if (!member)
                    {
                        placement_reject_reason =
                            "null member in strict move cluster";
                        return false;
                    }

                    std::vector<int> positions =
                        tile.candidatePositions(member);
                    size_t attempted_positions = 0;
                    if (member->pos >= 0)
                    {
                        auto old_pos_it = std::find(
                            positions.begin(), positions.end(), member->pos);
                        if (old_pos_it != positions.end())
                        {
                            std::rotate(positions.begin(), old_pos_it,
                                        old_pos_it + 1);
                        }

                    }

                    for (int pos : positions)
                    {
                        if (move_search_cancelled())
                            return false;
                        ++attempted_positions;
                        packing_detail(
                            [&]
                            {
                                return std::format(
                                    "PACK_POSITION tile=({},{}) member={} "
                                    "type={} pos={} depth={}",
                                    tile.coord.x, tile.coord.y,
                                    instNameForDump(member),
                                    member->cell_ref.peer
                                        ? member->cell_ref->type
                                        : "<missing>",
                                    pos, index);
                            });
                        if (reachable_inputs && Device::current().routeTile(tile) == &crossbar)
                        {
                            const auto pins = routeTileEndpointNodesAt(crossbar, tile, *member, pos,
                                                                      route_task.to_port, false);
                            if (pins != NodeMask{} && (pins & *reachable_inputs) == NodeMask{})
                            {
                                ++unreachable_landing_positions;
                                packing_detail("PACK_POSITION_SKIP no reachable Landing input");
                                continue;
                            }
                        }
                        if (tile.tryAddAt(member, pos, true,
                                          audit_candidate ? stdout
                                          : packing_details_enabled()
                                              ? packing_trace.get()
                                              : nullptr) < 0)
                        {
                            packing_detail("PACK_POSITION_REJECT");
                            if (replaying)
                                replay_picture(std::format(
                                    "packing rejected member={} pos={}",
                                    instNameForDump(member), pos));
                            continue;
                        }

                        if (placed)
                        {
                            placed->push_back(member);
                        }

                        if (self(self, index + 1))
                        {
                            return true;
                        }

                        packing_detail(
                            [&]
                            {
                                return std::format(
                                    "PACK_BACKTRACK member={} pos={} (slot "
                                    "fitted; remaining cluster or landing "
                                    "failed)",
                                    instNameForDump(member), pos);
                            });
                        if (placed && !placed->empty())
                        {
                            placed->pop_back();
                        }

                        if (member->tile.peer)
                        {
                            unplaceInst(*member, "reject-cluster-position");
                        }

                    }

                    if (placement_reject_reason.empty())
                    {
                        placement_reject_reason = std::format(
                            "cannot place strict member '{}' type='{}' on "
                            "tile=({},{}) candidates={}",
                            member->makeName(FULL_NAME_LIMIT),
                            member->cell_ref.peer ? member->cell_ref->type
                                                  : std::string{},
                            tile.coord.x, tile.coord.y, attempted_positions);
                    }

                    packing_note(
                        [&]
                        {
                            return "PACK_MEMBER_EXHAUSTED " +
                                   placement_reject_reason;
                        });
                    return false;
                };

                bool ok = place_member(place_member, 0);
                if (!ok)
                {
                    clear_placed();
                }

                return ok;
            };

            for (const auto &order : placement_orders)
            {
                if (try_order(order))
                {
                    return true;
                }

            }

            return false;
        };

        unplace_detached_passthroughs("begin-moving-endpoint-rehome");
        unplace_move_cluster("begin-moving-candidate-scan");
        if (force_move_target && forced_move_fields >= 3)
        {
            inst->pos = forced_move_pos;
        }

        std::vector<int> scan_start_positions;
        for (rtl::Inst *member : move_cluster)
            scan_start_positions.push_back(member->pos);

        std::unordered_map<Tile *, CBState> detailed_base_states;
        const RouteDiagnostic::Saved *probe_base_states = nullptr;
        // Find the committed Crossbar state before the current trial path leased nodes.
        // Called by candidate diagnostics, replay, and congestion audit in scan_move_candidate().
        auto candidate_base = [&](Tile *tile) -> const CBState &
        {
            if (probe_base_states)
            {
                const auto found = std::ranges::find(*probe_base_states, tile,
                                                     &RouteDiagnostic::Saved::value_type::first);
                return found == probe_base_states->end() ? tile->cb : found->second;
            }
            const auto found = detailed_base_states.find(tile);
            return found == detailed_base_states.end() ? tile->cb : found->second;
        };

        // Candidate positions are discovered by the route, never by a geometric
        // placement scan. Retain the exact source-to-branch proof for
        // committing it.
        RouteStartNodes anchors;
        std::vector<std::vector<Wire>> branch_prefixes;
        std::vector<bool> anchor_retains_trigger;
        // The trigger and its parent can both name the same departure node.
        absl::flat_hash_set<RouteStartNode> branch_nodes;
        // Retain the trigger path or borrow an owned relay regardless of which step holds its arrival DST.
        // Called by sinkMoving() while collecting placement starts.
        auto add_anchor =
            [&](const std::vector<Wire> &route, size_t count, bool trigger)
        {
            if (move_search_cancelled())
                return;
            const Wire &last = route[count - 1];
            const int dst = movingBranchAnchorDst(last);
            auto kind = CB_NODE_DST;
            int node = dst;
            if (dst < 0)
            {
                // Only borrow a surviving internal relay. The final input belongs to the sibling.
                if (trigger || !route_task.fanout || last.anchor_unrouted || count >= route.size())
                    return;
                // On a compact Landing owns_dst describes the incoming DST.
                // The preceding JUMP can hold it while this Landing owns its JOINT.
                if (last.type == Wire::WIRE_CROSSBAR && last.joint >= 0)
                {
                    kind = CB_NODE_JOINT;
                    node = last.joint;
                }
                else if (last.type == Wire::WIRE_ROUTE_EDGE && last.owns_dst && route[count].type == Wire::WIRE_ROUTE_EDGE)
                {
                    kind = static_cast<CBNodeNameType>(last.to_node_type);
                    if (kind != CB_NODE_JOINT && kind != CB_NODE_LOCAL)
                        return;
                    node = last.to_node;
                }
                else
                    return;
            }

            Tile *tile = fpga->getTile(last.to.x, last.to.y);
            if (!tile || !tile->cb_type || node < 0 || node >= CB_MAX_NODES ||
                (last.anchor_unrouted && tile->cb.dst_busy.nodes.testBit(node)))
                return;
            if (dst < 0)
            {
                // Check the output that actually owns the relay at this placement.
                // Called by allNetOwnersMatch() before adding a borrowed start.
                const auto same_driver = [&](const fpga::NetRouteRef &owner)
                {
                    const auto &binding = owner.net->routes[owner.binding_index];
                    return samePhysicalSource(binding.from, binding.from_port, route_task.from, route_task.from_port);
                };
                if (!RouteEndpoints::terminalMask(*tile, kind).testBit(node) ||
                    !fpga::allNetOwnersMatch(*tile, kind, node, same_driver))
                    return;
            }

            if (!branch_nodes.emplace(tile, node, kind).second)
                return;
            anchors.emplace_back(tile, node, kind);
            if (trigger)
                branch_prefixes.emplace_back(route.begin(), route.begin() + count);
            else
                branch_prefixes.push_back({fpga::forkAfter(last)});
            anchor_retains_trigger.push_back(trigger);
        };

        // Use only the trigger's live source-connected prefix for placement starts.
        // Called before tracing and after a folded move releases its rejected branch.
        // Each binding has a different endpoint and an ordered sequence of leased fragments.
        const auto add_trigger_starts = [&]
        {
            if (!route_task.net || !route_task.from || moved_endpoint(route_task.from))
                return;
            for (size_t i = 0; i < route_task.net->routes.size(); ++i)
            {
                auto &binding = route_task.net->routes[i];
                if (binding.from != route_task.from ||
                    binding.to != route_task.to ||
                    binding.from_port != route_task.from_port ||
                    binding.to_port != route_task.to_port ||
                    binding.route_name != route_task.net_name)
                    continue;
                const auto *route = fpga::routeBindingStorage(binding);
                if (route && !route->empty())
                {
                    // A leased island can be retraced, but cannot drive a new sink.
                    const size_t connected = movingConnectedPrefixSize(binding);
                    if (RouteCongestionTrace::current)
                        RouteCongestionTrace::current->stream()
                            << "MOVING_TRIGGER_PREFIX fragments="
                            << route->size()
                            << " connected_prefix=" << connected
                            << " excluded_tail=" << route->size() - connected
                            << '\n';
                    // The replacement must be able to lease its path both during
                    // Forward search and at publication. Drop a disconnected
                    // trigger inside the move checkpoint, not just in the
                    // search masks. Other live owners keep their leases.
                    if (connected == 0)
                    {
                        MovingRollback::changing(route_task.net);
                        fpga::unrouteNetRoute(*route_task.net, i);
                        continue;
                    }
                    for (size_t count = connected; count > 0; --count)
                        add_anchor(*route, count, true);
                }

            }

        };

        add_trigger_starts();
        // Try the last retained JUMP first, then rank earlier and sibling starts by distance.
        const size_t retained_start = anchors.empty() ? 0 : 1;
        if (route_task.net && route_task.from && !moved_endpoint(route_task.from))
        {
            for (const SourceRouteBinding &source :
                 completeIndexedFanoutSeedBindings(*this, *route_task.from,
                                                   route_task.from_port))
            {
                if (!source.net || !source.binding ||
                    moved_endpoint(source.binding->to))
                    continue; // Its prefix must survive this relocation.
                const auto *route = fpga::routeBindingStorage(*source.binding);
                if (!route || !routeIsComplete(*route))
                    continue;
                for (size_t count = 1; count <= route->size(); ++count)
                    add_anchor(*route, count, false);
            }

            for (const auto &source : incompleteMovingSourceBindings(
                     *this, *route_task.from, route_task.from_port,
                     route_task.net))
            {
                // The current task was handled above with tail-retention
                // semantics. A sibling that moves cannot promise to keep the
                // borrowed fabric.
                if (moved_endpoint(source.binding->from) ||
                    moved_endpoint(source.binding->to))
                    continue;
                const auto *route = fpga::routeBindingStorage(*source.binding);
                const size_t keep = movingConnectedPrefixSize(*source.binding);
                if (moving_debug)
                    PNR_LOG1("ROUT",
                             "Moving incomplete sibling anchor: route='{}', "
                             "fragments={}, connected_prefix={}",
                             source.binding->route_name, route->size(), keep);
                for (size_t count = 1; count <= keep; ++count)
                    add_anchor(*route, count, false);
            }

        }

        // Exhaust the retained tree before allocating another Takeoff. A failed
        // branch is not proof that the driver's other physical exits are
        // trapped. Resolve these few source endpoints only when the first
        // search fails.
        RouteStartNodes source_starts;
        auto add_source_starts = [&]
        {
            if (!route_task.net || !route_task.from ||
                moved_endpoint(route_task.from))
                return;
            for (Tile *tile : routeTileCandidates(*route_task.from,
                                                  route_task.from_port, true))
            {
                if (!tile || !tile->cb_type)
                    continue;
                routeTileEndpointNodes(*tile, *route_task.from,
                                       route_task.from_port, true)
                    .for_each_set_bit(
                        [&](int local)
                        {
                            source_starts.emplace_back(tile, local, fpga::CB_NODE_LOCAL);
                            return false;
                        });
            }

        };

        // The return path reaches the source cell, even when a passthrough drives the trigger.
        std::optional<Coord> feedback_receiver;
        if (moving_trunks_stage && trigger_driver && trigger_driver->tile.peer)
            for (const RouteTask &input : movingInputTasks(*trigger_driver))
                if (moved_endpoint(input.from) && !routeTaskIsComplete(input))
                {
                    feedback_receiver = trigger_driver->coord;
                    break;
                }
        // Keep a nearby feedback pair within the same radius on the first pass.
        // A longer permitted JUMP detour should not make a distant slot preferable.
        constexpr int feedback_radius = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
        const bool nearby_feedback = feedback_receiver && withinSearchWindow(
            *feedback_receiver, search_origin.first, feedback_radius);
        // Rank starts by distance to the feedback receiver or the old sink, keeping the retained prefix first.
        // Called after collecting indexed branches and after finding additional unindexed branches.
        // Each start must move with its own prefix and ownership flag, which masks cannot reorder together.
        const auto rank_placement_branches = [&](size_t first)
        {
            if (anchors.size() - first < 2)
                return;
            const Coord branch_target = feedback_receiver.value_or(search_origin.first);
            struct Branch
            {
                RouteStartNodes::value_type start;
                std::vector<Wire> prefix;
                bool retains_trigger;
            };
            std::vector<Branch> ranked;
            ranked.reserve(anchors.size() - first);
            for (size_t i = first; i < anchors.size(); ++i)
                ranked.push_back({anchors[i], std::move(branch_prefixes[i]), anchor_retains_trigger[i]});
            std::ranges::stable_sort(ranked, {}, [&](const Branch &entry)
            {
                const auto *tile = std::get<0>(entry.start);
                return std::pair{!entry.retains_trigger, routeDistance(tile->coord, branch_target)};
            });
            for (size_t i = 0; i < ranked.size(); ++i)
            {
                anchors[first + i] = ranked[i].start;
                branch_prefixes[first + i] = std::move(ranked[i].prefix);
                anchor_retains_trigger[first + i] = ranked[i].retains_trigger;
            }
        };

        rank_placement_branches(retained_start);
        const RouteStartNodes *active_starts = nullptr;
        // The fast index is not an exhaustive proof that no routed sibling
        // exists. On exhaustion, move the branch point using authoritative
        // bindings only; never rip up a trunk, invent another takeoff, or
        // borrow a detached tail.
        bool collected_remaining_branches = false;
        auto collect_remaining_branch_points = [&]()
        {
            const size_t first_new = anchors.size();
            collected_remaining_branches = true;
            auto collect_module = [&](rtl::Module &module)
            {
                for (rtl::Net &net : module.nets)
                {
                    if (move_search_cancelled())
                        return;
                    for (auto &binding : net.routes)
                    {
                        if (!samePhysicalSource(binding.from, binding.from_port,
                                                route_task.from,
                                                route_task.from_port) ||
                            moved_endpoint(binding.from) ||
                            moved_endpoint(binding.to))
                            continue;
                        const auto *route = fpga::routeBindingStorage(binding);
                        if (!route || route->empty())
                            continue;
                        const size_t keep = movingConnectedPrefixSize(binding);
                        for (size_t count = 1; count <= keep; ++count)
                            add_anchor(*route, count, false);
                    }

                }

            };

            if (tech)
            {
                for (rtl::Module &module : tech->design.modules)
                {
                    if (move_search_cancelled())
                        break;
                    collect_module(module);
                }

            }

            else if (route_task.from)
            {
                if (auto *module = parentModule(*route_task.from))
                    collect_module(*module);
            }

            rank_placement_branches(first_new);
        };

        Tile *new_tile = nullptr;
        int new_pos = -1;
        int move_candidates = 0;
        absl::flat_hash_set<std::tuple<const Tile *, int, const Tile *>> reached_replay_candidates;
        int move_reject_no_tile = 0;
        int move_reject_place = 0, move_reject_tried = 0;
        int move_reject_support = 0, move_reject_route = 0;
        int failed_scans = move_failed_scans[inst_key];
        bool move_scan_timed_out = false;
        uint64_t move_scan_place_ns = 0, move_scan_requirements_ns = 0;
        uint64_t move_scan_support_ns = 0;
        size_t move_scan_placed_candidates = 0;
        TraceRouteForward forward;
        bool routing_placed_sink = false;
        bool forward_leased = false;
        Tile *reached_tile = nullptr;
        int reached_dst = -1;
        int reached_local = -1;
        bool reached_owned = false;
        std::vector<Wire> selected_terminal;
        std::vector<Wire> selected_borrowed_terminal;

        replay_picture = [&](const std::string &reason)
        {
            if (!replaying || !reached_tile)
                return;
            if (replay_images >= replay_output_limit)
            {
                replay_images_truncated = true;
                return;
            }

            const std::string file =
                std::format("{}_{:03}.png", replay_stem, ++replay_frame);
            packing_note("PICTURE reason=" + reason + " file=" + file);
            for (rtl::Inst *member : move_cluster)
                packing_note(std::format(
                    "PICTURE_MEMBER name={} placed={} tile=({},{}) pos={}",
                    instNameForDump(member), member->tile.peer != nullptr,
                    member->tile.peer ? member->tile->coord.x : -1,
                    member->tile.peer ? member->tile->coord.y : -1,
                    member->pos));
            try
            {
                fpga::Visualizer visual(*fpga);
                visual.drawCB(reached_tile->coord.x, reached_tile->coord.y);
                visual.drawRoutes(route_task.net_name);
                visual.highlightNode(
                    reached_tile->coord, fpga::CB_NODE_DST, reached_dst,
                    "reached DST " + std::to_string(reached_dst));
                visual.drawFailureLabel(std::format(
                    "candidate {} frame {}: {} | {}", replay_candidate,
                    replay_frame, reason, route_task.net_name));
                visual.writePNG(file);
                ++replay_images;
                replay_manifest << "IMAGE " << std::quoted(file)
                                << " reason=" << std::quoted(reason) << '\n';
            }

            catch (const std::exception &error)
            {
                packing_note("PICTURE_ERROR " + std::string(error.what()));
                replay_manifest << "IMAGE_ERROR " << std::quoted(file) << ' '
                                << std::quoted(error.what()) << '\n';
            }

        };

        LocalSearchDepth landing_depth;
        // Prove exact Landing, check the packed inputs together, and check connected outputs.
        // Called by place_move_cluster on each packed leaf.
        accept_move_placement = [&](const AnchorTakeoff *takeoff)
        {
            selected_terminal.clear();
            selected_borrowed_terminal.clear();
            ++move_scan_placed_candidates;
            if (move_search_cancelled())
            {
                placement_reject_reason = "stage search cancelled";
                move_scan_timed_out = true;
                return false;
            }

            if (force_move_target && forced_move_fields >= 3 &&
                inst->pos != forced_move_pos)
            {
                placement_reject_reason = "position excluded by forced target";
                return false;
            }

            if (!routing_placed_sink &&
                placementWasTried(tried, inst->tile->coord, inst->pos))
            {
                placement_reject_reason = "position already tried";
                ++move_reject_tried;
                return false;
            }

            const auto targets =
                routeTileCandidates(*route_task.to, route_task.to_port, false);
            if (std::find(targets.begin(), targets.end(), reached_tile) ==
                targets.end())
            {
                placement_reject_reason =
                    "reached CrossBox cannot serve this packed input";
                return false;
            }

            // Packing can turn a victim's transit Tile into its endpoint Tile.
            // Reject that candidate while the placement search can still continue.
            if (takeoff && !preemptTakeoff(this, takeoff->jump, route_task, true,
                                           &takeoff->released))
            {
                placement_reject_reason = "Takeoff cut ineligible at packed placement";
                return false;
            }

            const NodeMask pins = routeTileInputNodes(
                *reached_tile, *route_task.to, route_task.to_port);
            const NodeMask reserved = fpga::packedInputJointReservations(
                *reached_tile, route_task.to, route_task.to_port);
            // A cut can release JOINTs at this anchor. JOINTs used by the
            // requesting Takeoff in the same Crossbar are still unavailable.
            const bool takeoff_in_anchor = takeoff && takeoff->jump.from == reached_tile->coord;
            const auto joint_available = [&](int joint)
            {
                if (joint < 0)
                    return true;
                if (takeoff_in_anchor &&
                    (joint == takeoff->jump.joint || joint == takeoff->jump.joint2))
                    return false;
                return !reached_tile->cb.joint_busy.nodes.testBit(joint) ||
                       (takeoff && std::ranges::any_of(takeoff->released, [&](const auto &cut)
                       {
                           return cut.tile == reached_tile->coord &&
                                  cut.type == fpga::CB_NODE_JOINT && cut.node == joint;
                       }));
            };
            std::vector<Wire> borrowed_terminal;
            std::vector<Wire> typed_terminal;
            int terminal_pin = -1;
            LocalPath terminal_path;
            const bool trigger_possible = pins.for_each_set_bit(
                [&](int pin)
                {
                    if (reached_tile->isPinNodeLeased(pin))
                    {
                        if (!takeoff && reached_local < 0)
                            borrowed_terminal = borrowCompleteTerminal(
                                route_task, *reached_tile, reached_dst, pin, moved_endpoint);
                        if (!borrowed_terminal.empty())
                            return true;
                        packing_note([&]
                        {
                            return std::format("LANDING_REJECT pin={} reason=leased-pin", pin);
                        });
                        return false;
                    }

                    if (reached_local >= 0)
                    {
                        if (!appendLocalLanding(*reached_tile, reached_local, pin, reserved, typed_terminal))
                            return false;
                        terminal_pin = pin;
                        return true;
                    }
                    if (!canUseLocalInput(reached_tile->cb, reached_dst, pin, {}, reached_owned))
                        return false;
                    const bool grounded = visitAllMappedPinPaths(
                        *reached_tile, pin, LocalSearchDirection::input,
                        [&](const LocalSearchNode &node)
                        {
                            switch (node.type)
                            {
                            case CB_NODE_DST:
                                return node.node == reached_dst;
                            case CB_NODE_JOINT:
                                return !reserved.testBit(node.node) && joint_available(node.node);
                            case CB_NODE_LOCAL:
                                return !reached_tile->isPinNodeLeased(node.node) &&
                                       !reached_tile->cb.local_busy.nodes.testBit(node.node) &&
                                       !inputLocalReserved(*reached_tile, node.node);
                            case CB_NODE_SRC:
                                return !reached_tile->cb.src_busy.nodes.testBit(node.node);
                            default:
                                return false;
                            }
                        },
                        [&](const LocalNodePath &path)
                        {
                            terminal_pin = pin;
                            if (auto compact = RouteEndpoints::compactEndpointPath(path))
                                terminal_path = *compact;
                            else
                                RouteEndpoints::appendLocalEndpointEdges(path, LocalSearchDirection::input,
                                                                  typed_terminal);
                            return SearchStep::done;
                        }, landing_depth);
                    if (!grounded || terminal_pin < 0)
                    {
                        terminal_pin = -1;
                        terminal_path = {};
                        typed_terminal.clear();
                        packing_note([&]
                        {
                            return std::format(
                                "LANDING_REJECT pin={} dst={} reason=no-free-path-from-reached-dst",
                                pin, reached_dst);
                        });
                    }
                    return terminal_pin >= 0;
                });
            if (!trigger_possible)
            {
                placement_reject_reason = "no free landing from reached DST";
                ++move_reject_route;
                if (forward_decisions.is_open())
                    forward_decisions
                        << "PLACEMENT_TRIGGER_REJECT reached=("
                        << reached_tile->coord.x << ',' << reached_tile->coord.y
                        << ") dst=" << reached_dst << " resource=("
                        << inst->tile->coord.x << ',' << inst->tile->coord.y
                        << ") pos=" << inst->pos << '\n';
                return false;
            }

            // Const inputs of the moved cells and their rehomed endpoints
            // must still have paths after the selected Landing is leased.
            NodeMask blocked_locals, blocked_joints;
            if (borrowed_terminal.empty())
            {
                blocked_locals.setBit(terminal_pin);
                blocked_joints.setBit(terminal_path.joint);
                blocked_joints.setBit(terminal_path.joint2);
                for (const auto &edge : typed_terminal)
                {
                    if (edge.to_node_type == CB_NODE_LOCAL)
                        blocked_locals.setBit(edge.to_node);
                    else if (edge.to_node_type == CB_NODE_JOINT)
                        blocked_joints.setBit(edge.to_node);
                }
            }
            if (takeoff_in_anchor)
            {
                if (takeoff->jump.pos == ROUTE_POS_SOURCE)
                    blocked_locals.setBit(takeoff->jump.local);
                blocked_joints.setBit(takeoff->jump.joint);
                blocked_joints.setBit(takeoff->jump.joint2);
            }
            if (!std::ranges::all_of(moving_endpoint_closure, [&](rtl::Inst *member)
                {
                    return !member->tile.peer || fpga::constantInputsAvailableForPlacement(
                        *member->tile, *member, member->pos, *reached_tile,
                        blocked_locals, blocked_joints);
                }))
            {
                placement_reject_reason = "candidate Const input blocked by Landing";
                ++move_reject_route;
                if (moving_debug)
                    PNR_LOG1("ROUT", "Moving placement rejected: net='{}' resource=({},{})/{} "
                             "route_tile=({},{}) dst={} reason='{}'",
                             route_task.net_name, inst->coord.x, inst->coord.y, inst->pos,
                             reached_tile->coord.x, reached_tile->coord.y, reached_dst,
                             placement_reject_reason);
                return false;
            }

            if (!routing_placed_sink)
            {
                std::vector<fpga::ElementPackingChoice> placements;
                for (auto *member : move_cluster)
                    placements.push_back({member, member->pos});
                PlacementLandingNodes used;
                used[CB_NODE_LOCAL] = blocked_locals;
                used[CB_NODE_JOINT] = blocked_joints;
                if (reached_local >= 0)
                    used[CB_NODE_LOCAL].setBit(reached_local);
                else
                    used[CB_NODE_DST].setBit(reached_dst);
                for (const auto &edge : typed_terminal)
                    if (edge.to_node_type == CB_NODE_SRC)
                        used[CB_NODE_SRC].setBit(edge.to_node);
                if (takeoff_in_anchor)
                    used[CB_NODE_SRC].setBit(takeoff->jump.jump);
                const std::span<const fpga::RouteCutNode> released = takeoff
                    ? std::span<const fpga::RouteCutNode>{takeoff->released} : std::span<const fpga::RouteCutNode>{};
                const bool consider_transit = moving_trunks_stage && route_preemption_enabled &&
                    canCutRoutes() && (!allow_child_moves || landing_order.free_sites.empty());
                if (!placementInputsCanGround(*this, *inst->tile, placements, *reached_tile,
                                               &used, &route_task, released, {}, nullptr, consider_transit,
                                               allow_child_moves ? nullptr : &landing_order.skipped_transit))
                {
                    placement_reject_reason = "candidate inputs cannot ground together";
                    ++move_reject_route;
                    return false;
                }
            }

            // Receiving the trigger is insufficient if a connected output has
            // no local takeoff. This is a topology check, never an output-route
            // search.
            for (const auto &[source, port] : external_outputs)
            {
                const auto output_tiles =
                    routeTileCandidates(*source, port, true);
                const NodeMask output_nodes = source->tile->getOutputPinNodes(
                    source->cell_ref->type, port, source->pos);
                if (!anyRoutableOutputCandidate(output_tiles, *source, port,
                                                output_nodes))
                {
                    placement_reject_reason =
                        "no local takeoff for output " + port;
                    ++move_reject_support;
                    return false;
                }

            }

            if (!borrowed_terminal.empty())
            {
                selected_borrowed_terminal = std::move(borrowed_terminal);
                return true;
            }

            Wire terminal;
            terminal.from = terminal.to = reached_tile->coord;
            terminal.local = reached_dst;
            terminal.jump = -1;
            terminal.joint = terminal_path.joint;
            terminal.joint2 = terminal_path.joint2;
            terminal.pos = reached_owned ? ROUTE_POS_FORK : ROUTE_POS_TRANSIT;
            terminal.owns_dst = !reached_owned;
            Wire endpoint;
            endpoint.type = Wire::WIRE_TILE_PIN;
            endpoint.from = endpoint.to = reached_tile->coord;
            endpoint.local = terminal_pin;
            fillTilePinEndpoint(endpoint, *route_task.to, route_task.to_port,
                                fpga::TILE_PIN_INPUT);
            if (typed_terminal.empty() && reached_local < 0)
                selected_terminal = {terminal, endpoint};
            else
            {
                typed_terminal.push_back(endpoint);
                selected_terminal = std::move(typed_terminal);
            }
            return true;
        };

        size_t rejected_placements = 0;
        bool prefer_connected_inputs = false;
        // Clear a trial placement before resuming Forward candidate enumeration.
        // Called after a refused Takeoff proof or a rejected folded placement.
        const auto discard_trial = [&]
        {
            unplace_detached_passthroughs("resume-moving-endpoint-scan");
            unplace_move_cluster("resume-moving-candidate-scan");
            new_tile = nullptr;
            new_pos = -1;
        };
        bool cancelled_published_move = false;
        std::function<bool(std::span<const Wire>, size_t)> finish_reached_sink;
        auto move_progress_time = scalepnr::ElapsedClock::now();
        size_t packing_previews = 0;
        RouteDiagnostic::DeadendReplay replay_deadends;
        TakeoffMoveAttempts takeoff_moves;
        const bool profile_placement = routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", route_task.net_name);
        // Choose a heading for sink packing and Landing, then retrace within the proved hop count.
        // Called by the open and fixed sinkMoving() passes and the failed-candidate replay.
        std::function<bool(std::optional<size_t>, size_t)> scan_move_candidate =
            [&](std::optional<size_t> placement_start, size_t hop_limit)
        {
            const bool fixed_sink = placement_start.has_value();
            const auto *placement_starts = fixed_sink ? active_starts : nullptr;
            // On a tie, keep a nearby branch eligible for a direct Landing beside the upstream driver.
            const size_t sink_connections = connected_inputs + connected_loads;
            const bool nearby_branch = connected_loads && most_upstream_inputs == sink_connections &&
                !anchors.empty() && withinSearchWindow(std::get<0>(anchors.front())->coord, upstream_site,
                                                       fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
            const Coord preferred_site = connected_inputs > 1 && (most_upstream_inputs > sink_connections || nearby_branch)
                ? upstream_site : search_origin.first;
            int preferred_distance = 0;
            bool restrict_to_group = false;
            // Apply the first pass's proximity limit to the Tile where the cell would be packed.
            // Called by the placement filter and the per-resource probe in scan_move_candidate().
            const auto within_preferred_distance = [&](const Tile &resource)
            {
                if (restrict_to_group)
                    return preferred_group->contains(resource.coord);
                if (!preferred_distance)
                    return true;
                if (nearby_feedback)
                    return routeSquareDistance(resource.coord, *feedback_receiver) <= preferred_distance;
                return routeDistance(resource.coord, preferred_site) <= preferred_distance;
            };
            std::unordered_map<const Tile *, bool> resource_fits;
            // Reuse the pure packing check for all arrivals on the same resource within this scan.
            // Called by the placement filter and the candidate probe in scan_move_candidate().
            const auto can_pack_at_resource = [&](Tile &resource)
            {
                const auto [fit, first_probe] = resource_fits.try_emplace(&resource, false);
                if (first_probe)
                {
                    ++packing_previews;
                    fit->second = std::ranges::any_of(placement_orders, [&](const auto &order)
                    {
                        fpga::ElementPackingPreview preview(resource);
                        return movingPackingFits(resource, preview, order, 0);
                    });
                }
                return fit->second;
            };

            routing_placed_sink = fixed_sink;
            // Stop every placement probe when its enclosing route has been cancelled.
            // Called by the Forward scan and occupied Takeoff enumeration.
            const std::function<bool()> scan_cancelled = [&]
            {
                return move_search_cancelled();
            };
            const auto fixed_targets = fixed_sink
                ? routeTileCandidates(*inst, route_task.to_port, false)
                : std::vector<Tile *>{};
            const Coord aim = fixed_targets.size() == 1 ? fixed_targets.front()->coord
                : fixed_sink ? inst->tile->coord : search_origin.first;
            if (!replaying)
                replay_deadends.learned.clear();
            replay_deadends.replaying = replaying;
            // Check Landing at a fixed sink or try packing at the reached Crossbar and its resources.
            // Called by the Forward trace and occupied Takeoff probes in scan_move_candidate().
            auto probe = [&](Tile &tile, int dst, bool owned,
                             std::vector<Wire> &terminal,
                             const AnchorTakeoff *takeoff = nullptr, int local = -1)
            {
                if (!fixed_sink && new_tile)
                    discard_trial();
                if (scan_cancelled())
                    return false;
                audit_candidate = false;
                reached_tile = &tile;
                reached_dst = dst;
                reached_local = local;
                reached_owned = owned;
                if (fixed_sink)
                {
                    if (!accept_move_placement(takeoff))
                        return false;
                    terminal = selected_terminal;
                    return true;
                }

                std::optional<NodeMask> reachable_inputs;
                if (single_register && !replaying && !packing_audit && tile.cb_type && dst >= 0)
                {
                    std::array<NodeMask, CB_NODE_DST + 1> seen;
                    // Collect reachable input LOCALs without filtering by current leases.
                    // Called by visitAllLocalNodes() for a single register placement.
                    const auto visit = [&](CBNodeNameType type, int node)
                    {
                        if (!routeSearchHasStackRoom() || move_search_cancelled())
                            return SearchStep::done;
                        if (seen[type].testBit(node))
                            return SearchStep::stop;
                        seen[type].setBit(node);
                        return SearchStep::expand;
                    };
                    if (!visitAllLocalNodes(*tile.cb_type, LocalSearchDirection::output, CB_NODE_DST, dst, visit))
                        reachable_inputs = seen[CB_NODE_LOCAL];
                }

                if (packing_details_enabled())
                {
                    std::ostringstream details;
                    printMovingCandidateState(details, tile,
                                              candidate_base(&tile));
                    packing_note(details.str());
                }

                std::vector<Tile *> resources{&tile};
                for (Tile *resource : tile.attached_resource_tiles)
                    if (resource && resource != &tile)
                        resources.push_back(resource);
                for (Tile *resource : resources)
                {
                    audit_candidate = false;
                    if (move_search_cancelled())
                        return false;
                    if (!within_preferred_distance(*resource))
                        continue;
                    // STEP may reach the same resource several times. Render each
                    // candidate observed in the normal search once during replay.
                    if (replaying && !reached_replay_candidates.erase({&tile, dst, resource}))
                        continue;
                    if (replaying && replay_candidate >= replay_output_limit)
                    {
                        replay_truncated = true;
                        return false;
                    }

                    if (force_move_target &&
                        (resource->coord.x != forced_move_x ||
                         resource->coord.y != forced_move_y))
                        continue;
                    ++move_candidates;
                    if (replay_failed_candidates && !replaying)
                        reached_replay_candidates.emplace(&tile, dst, resource);
                    const auto progress_now = scalepnr::ElapsedClock::now();
                    if (!replaying && progress_now - move_progress_time >=
                                          std::chrono::seconds(5))
                    {
                        move_progress_time = progress_now;
                        PNR_LOG1(
                            "ROUT",
                            "Moving scan progress: net='{}', cb=({},{}), "
                            "dst={}, probes={}, "
                            "placed={}, "
                            "rejected(place={},support={},landing={}), "
                            "place_ms={:.3f}, requirements_ms={:.3f}, "
                            "support_ms={:.3f}, trace_bytes={}",
                            route_task.net_name, tile.coord.x, tile.coord.y,
                            dst, move_candidates, move_scan_placed_candidates,
                            move_reject_place, move_reject_support,
                            move_reject_route,
                            static_cast<double>(move_scan_place_ns) / 1e6,
                            static_cast<double>(move_scan_requirements_ns) /
                                1e6,
                            static_cast<double>(move_scan_support_ns) / 1e6,
                            packing_trace ? std::ftell(packing_trace.get())
                                          : 0L);
                    }

                    placement_reject_reason.clear();
                    if (replaying)
                    {
                        replay_frame = 0;
                        replay_stem =
                            (std::filesystem::path(
                                 failure_candidate_directory) /
                             std::format("{:03}_cb_{}_{}_dst_{}_resource_{}_{}",
                                         ++replay_candidate, tile.coord.x,
                                         tile.coord.y, dst, resource->coord.x,
                                         resource->coord.y))
                                .string();
                        replay_report.open(replay_stem + ".txt",
                                           std::ios::trunc);
                        replay_report << "net=" << route_task.net_name
                                      << "\nphase=diagnostic-replay\n";
                        if (packing_trace)
                        {
                            std::fflush(packing_trace.get());
                            replay_trace_begin =
                                std::ftell(packing_trace.get());
                        }

                        replay_manifest
                            << "CANDIDATE " << replay_candidate
                            << " report=" << std::quoted(replay_stem + ".txt")
                            << '\n';
                    }

                    struct ReportScope
                    {
                        std::function<void()> finish;
                        // Finish the scoped routing report when the attempt returns.
                        // Called on scope exit in RouteDesign::sinkMoving().
                        ~ReportScope()
                        {
                            finish();
                        }

                    } report_scope{
                        [&]()
                        {
                            if (!replaying)
                                return;
                            if (packing_trace)
                            {
                                std::fflush(packing_trace.get());
                                const long end =
                                    std::ftell(packing_trace.get());
                                if (replay_trace_begin >= 0 &&
                                    end >= replay_trace_begin &&
                                    std::fseek(packing_trace.get(),
                                               replay_trace_begin,
                                               SEEK_SET) == 0)
                                {
                                    char buffer[8192];
                                    long left = end - replay_trace_begin;
                                    while (left > 0)
                                    {
                                        size_t count = std::fread(
                                            buffer, 1,
                                            std::min<long>(left,
                                                           sizeof(buffer)),
                                            packing_trace.get());
                                        if (!count)
                                            break;
                                        replay_report.write(buffer, count);
                                        left -= count;
                                    }

                                    std::fseek(packing_trace.get(), end,
                                               SEEK_SET);
                                }

                            }

                            replay_report.flush();
                            const bool written = replay_report.good();
                            replay_report.close();
                            replay_report.clear();
                            replay_manifest << "REPORT_WRITTEN " << written
                                            << " frames=" << replay_frame
                                            << '\n';
                            replay_manifest.flush();
                            PNR_LOG("ROUT",
                                    "Moving candidate replay: candidate={} "
                                    "frames={} report='{}' written={}",
                                    replay_candidate, replay_frame,
                                    replay_stem + ".txt", written);
                        }};
                    packing_note(
                        [&]
                        {
                            return std::format(
                                "CANDIDATE reached=({},{}) dst={} owned={} "
                                "resource=({},{}) type={}",
                                tile.coord.x, tile.coord.y, dst, owned,
                                resource->coord.x, resource->coord.y,
                                resource->tile_type ? resource->tile_type->name
                                                    : "<missing>");
                        });
                    if (replaying)
                    {
                        std::ostringstream details;
                        printMovingCandidateState(details, tile,
                                                  candidate_base(&tile));
                        // Audit only committed occupancy. Prefix-only leases
                        // are printed separately above and must not appear as
                        // ownerless live routes.
                        {
                            const CBState search_state = tile.cb;
                            struct RestoreCB
                            {
                                Tile &tile;
                                CBState state;
                                // Restore the Tile's pre-probe Crossbar leases.
                                // Called on scope exit in RouteDesign::sinkMoving().
                                ~RestoreCB()
                                {
                                    tile.cb.restoreLeases(state);
                                }

                            } restore{tile, search_state};
                            tile.cb.restoreLeases(candidate_base(&tile));
                            if (!replay_ownership_index)
                                replay_ownership_index.emplace(replay_nets);
                            fpga::auditTileCongestion(tile, details,
                                                      *replay_ownership_index);
                        }

                        packing_note(details.str());
                    }

                    auto trace_placement = [&](const std::string &reason)
                    {
                        packing_note([&]
                                     { return "CANDIDATE_RESULT " + reason; });
                        if (!RouteCongestionTrace::current)
                            return;
                        RouteCongestionTrace::current->stream()
                            << "FORWARD_PLACEMENT reached=(" << tile.coord.x
                            << ',' << tile.coord.y << ") dst=" << dst
                            << " resource=(" << resource->coord.x << ','
                            << resource->coord.y
                            << ") reason=" << std::quoted(reason) << '\n';
                        RouteCongestionTrace::current->blocked(
                            *resource, "placement_probe", {});
                    };

                    if (!resource->tile_type ||
                        resource->tile_type->elements.empty())
                    {
                        trace_placement("no packing resources");
                        if (replaying)
                            replay_picture("no packing resources");
                        ++move_reject_no_tile;
                        continue;
                    }

                    audit_candidate = packing_audit && !replaying &&
                                      audited_resources.insert(resource).second;
                    if (audit_candidate)
                    {
                        PNR_LOG("ROUT",
                                "MOVING_PACKING_AUDIT net='{}' reached=({},{}) "
                                "dst={} resource=({},{})",
                                route_task.net_name, tile.coord.x, tile.coord.y,
                                dst, resource->coord.x, resource->coord.y);
                        printMovingCandidateState(std::cout, tile,
                                                  candidate_base(&tile));
                        for (auto *peer :
                             static_cast<Referable<Tile> &>(*resource)
                                 .getPeers())
                        {
                            if (!peer)
                                continue;
                            rtl::Inst *occupant = instFromTileRef(peer);
                            if (occupant && occupant->tile.peer == resource)
                                std::cout
                                    << "PACKING_OCCUPANT pos=" << occupant->pos
                                    << " name="
                                    << std::quoted(instNameForDump(occupant))
                                    << '\n';
                        }

                        // Reconstruct committed owners independently of tile
                        // indexes; temporary forward-prefix leases are printed
                        // separately above.
                        if (tech && audited_crossbars.insert(&tile).second)
                        {
                            if (!packing_ownership ||
                                packing_ownership_revision !=
                                    fpga::routeMutationRevision())
                            {
                                std::vector<rtl::Net *> nets;
                                for (rtl::Module &module : tech->design.modules)
                                    for (rtl::Net &net : module.nets)
                                        nets.push_back(&net);
                                packing_ownership.emplace(nets);
                                packing_ownership_revision =
                                    fpga::routeMutationRevision();
                            }

                            const CBState search_state = tile.cb;
                            struct RestoreCB
                            {
                                Tile &tile;
                                CBState state;
                                // Restore the Tile's pre-probe Crossbar leases.
                                // Called on scope exit in RouteDesign::sinkMoving().
                                ~RestoreCB()
                                {
                                    tile.cb.restoreLeases(state);
                                }

                            } restore{tile, search_state};
                            tile.cb.restoreLeases(candidate_base(&tile));
                            fpga::auditTileCongestion(tile, std::cout,
                                                      *packing_ownership);
                        }

                    }

                    // A candidate rejection needs no per-slot replay after detailed tracing stops.
                    if (!replaying && !audit_candidate &&
                        !packing_details_enabled() &&
                        !can_pack_at_resource(*resource))
                    {
                        trace_placement("cluster does not fit");
                        ++move_reject_place;
                        continue;
                    }

                    std::vector<rtl::Inst *> placed;
                    const auto begin = scalepnr::ElapsedClock::now();
                    const bool packed = place_move_cluster(*resource, &placed, true, takeoff, tile,
                        reachable_inputs ? &*reachable_inputs : nullptr);
                    move_scan_place_ns +=
                        std::chrono::duration_cast<std::chrono::nanoseconds>(
                            scalepnr::ElapsedClock::now() - begin)
                            .count();
                    if (!packed)
                    {
                        trace_placement(placement_reject_reason);
                        if (replaying && replay_frame == 0)
                            replay_picture(placement_reject_reason);
                        ++move_reject_place;
                        continue;
                    }

                    const bool remains_placed = inst->tile.peer == resource;
                    if (!pnr::acceptMovingPlacedCandidate(remains_placed,
                            remains_placed && placementWasTried(tried, resource->coord, inst->pos)))
                    {
                        discard_trial();
                        continue;
                    }

                    trace_placement("accepted");
                    new_tile = resource;
                    new_pos = inst->pos;
                    terminal = selected_terminal;
                    return true;
                }

                return false;
            };

            // Supply the current path snapshots and retain copies for detailed diagnostics.
            // Called by RouteDiagnostic::before_probe() during each Forward placement trace.
            // A detailed snapshot requires copying each saved Tile's distinct Crossbar state.
            auto observe = [&](const auto &saved)
            {
                ++route_stats.moving_observer_calls;
                if (replaying)
                    ++replay_states;
                detailed_base_states.clear();
                probe_base_states = nullptr;
                // The ordinary report reads snapshots during the terminal probe.
                // The detailed diagnostics also use the last copy in later probes.
                if (!replaying && !packing_audit)
                {
                    if (!packing_details_enabled())
                        return;
                    if (!detailed_packing_trace)
                    {
                        probe_base_states = &saved;
                        return;
                    }
                }
                route_stats.moving_observer_state_copies += saved.size();
                for (const auto &[tile, cb] : saved)
                    detailed_base_states.emplace(tile, cb);
            };

            // Avoid saving Crossbar snapshots when no placement diagnostic reads them.
            const RouteDiagnostic::Observer placement_observer =
                packing_trace || packing_audit || replaying
                    ? RouteDiagnostic::Observer(observe) : RouteDiagnostic::Observer{};
            std::ostream *decisions =
                replaying ? &replay_decisions
                : RouteCongestionTrace::current
                    ? &RouteCongestionTrace::current->stream()
                    :
                    // Trace this forward walk without enabling nested
                    // repair-search diagnostics.
                    routeDebugMatches("SCALEPNR_DEBUG_FORWARD_NET",
                                      route_task.net_name)
                    ? &std::cout
                : forward_decisions.is_open() ? &forward_decisions
                                              : nullptr;
            active_starts = &anchors;
            // Retain phase totals, not individual expanded nodes. A
            // cut-triggered continuation stays distinguishable from a second
            // scheduler dispatch.
            // Record the search and packing work for each completed placement phase.
            // Called after the retained, source, and alternate traces in scan_move_candidate().
            auto remember_scan = [&](const char *phase)
            {
                rememberFailureDecision(std::format(
                    "SCAN phase={} net=\"{}\" expanded_total={} probes={} "
                    "success={} cancelled={} "
                    "reject_packing={} reject_no_tile={} packing_previews={} "
                    "unreachable_landing_positions={} recursive_connection_failure=\"{}\" rejected_placements={} fixed_sink={}",
                    phase, route_task.net_name, forward.expanded,
                    move_candidates, forward.success, forward.cancelled,
                    move_reject_place, move_reject_no_tile, packing_previews, unreachable_landing_positions,
                    recursive_connection_failure, rejected_placements, fixed_sink));
            };

            RouteEndpoints docking{probe};
            docking.sink_depth = &landing_depth;
            // Try packing at a reachable LOCAL without requiring a JUMP out of the driver's Tile.
            // Called from visitAllFastForward() through visitLanding().
            docking.local_terminal = [&](Tile &tile, int local, std::vector<Wire> &terminal)
            {
                if (!tile.cb_type || !docking.canPlaceIn(tile) ||
                    !routeTileEndpointNodes(tile, *route_task.from, route_task.from_port, true).testBit(local))
                    return false;
                return probe(tile, -1, false, terminal, nullptr, local);
            };
            docking.search_cancel = &scan_cancelled;
            docking.inspect_ineligible_arrivals = !fixed_sink;
            docking.terminal_tiles = fixed_targets;
            if (fixed_sink)
                docking.fixed_sink_position = aim;
            docking.sink_probe_mode = RouteEndpoints::SinkProbeMode::nested;
            auto placement_resource = [&](const Tile &resource)
            {
                // A different position on the original Tile can map this input to a new LOCAL.
                // accept_move_placement() checks the exact position against the tried placements.
                return resource.tile_type &&
                       !resource.tile_type->elements.empty() &&
                       (!force_move_target ||
                        (resource.coord.x == forced_move_x &&
                         resource.coord.y == forced_move_y));
            };

            // Check proximity to the preferred site during the first trace, then check packing at any reachable site.
            // Called by the Forward placement trace through RouteEndpoints::canPlaceIn().
            // Each attached resource has a separate packing preview and placement constraints.
            docking.placement_allowed = [&](Tile &route_tile)
            {
                if (fixed_sink)
                    return std::ranges::find(fixed_targets, &route_tile) != fixed_targets.end();
                if (within_preferred_distance(route_tile) && placement_resource(route_tile) &&
                    can_pack_at_resource(route_tile))
                    return true;
                for (Tile *resource : route_tile.attached_resource_tiles)
                    if (resource && resource != &route_tile && within_preferred_distance(*resource) &&
                        placement_resource(*resource) && can_pack_at_resource(*resource))
                        return true;
                return false;
            };

            // Keep a retained root eligible only while it is connected to the original source.
            // Called before a resumed Forward start and before accepting an occupied Takeoff.
            const auto valid_start = [&](const RouteStartNodes &starts, size_t index)
            {
                if (&starts == &source_starts)
                {
                    // Takeoff ownership lives in the driver binding even when
                    // the LOCAL busy bit is clear. Check it on the first probe
                    // and again after recursive moves may have changed owners.
                    const auto [tile, node, type] = starts[index];
                    return (!rejected_placements ||
                            routeTileEndpointNodes(*tile, *route_task.from, route_task.from_port, true).testBit(node)) &&
                           !sourceLocalOwnedByDifferentEndpoint(*tile, node, *route_task.from,
                                                                route_task.from_port, route_task.net);
                }
                if (rejected_placements == 0)
                    return true;
                const auto [tile, node, type] = starts[index];

                const auto &prefix = branch_prefixes[index];
                // Verify the trigger path or locate the sibling node after an earlier placement attempt.
                // Called for a trigger anchor or a route user on a borrowed anchor.
                const auto matches_prefix = [&](rtl::NetRouteBinding &binding)
                {
                    const auto *live = fpga::routeBindingStorage(binding);
                    if (!live || live->size() < prefix.size() ||
                        !samePhysicalSource(binding.from, binding.from_port, route_task.from, route_task.from_port))
                        return false;
                    if (!anchor_retains_trigger[index])
                        return std::ranges::any_of(*live, [&](const Wire &step)
                        {
                            return fpga::forkMatches(prefix.front(), step);
                        });
                    return std::ranges::equal(prefix, std::span{*live}.first(prefix.size()), samePhysicalFragment);
                };
                if (anchor_retains_trigger[index])
                {
                    auto *binding = findNetRouteBinding(*route_task.net, *route_task.from, *route_task.to,
                        route_task.from_port, route_task.to_port, route_task.net_name);
                    return binding && matches_prefix(*binding);
                }
                return std::ranges::any_of(fpga::findNetRoutesByNode(*tile, type, node),
                    [&](const fpga::NetRouteRef &owner) { return matches_prefix(owner.net->routes[owner.binding_index]); });
            };

            // Rank Forward starts using existing output branches and the results of held placements.
            // Called by scan_move_candidate() for indexed branches, additional branches and source exits.
            auto trace_anchors = [&](const RouteStartNodes &starts, size_t first = 0)
            {
                const on_return clear_commit([&] { docking.commit_reached_sink = {}; });
                if (!fixed_sink && !replaying)
                    docking.commit_reached_sink = [&](std::span<const Wire> path, size_t anchor)
                    {
                        if (!valid_start(starts, anchor))
                        {
                            discard_trial();
                            return false;
                        }
                        const bool finished = finish_reached_sink(path, anchor);
                        resource_fits.clear();
                        return finished;
                    };
                // Give each independent placement root its own Moving allowance.
                // The generic forward trace default can spend a million states at one failed fork.
                // Trace all starts with independent root and first-anchor allowances.
                // Called by the immediate, bounded, and full scans in trace_anchors().
                const auto run = [&](size_t hops, Coord trace_aim, size_t expansion_limit = moving_trace_budget,
                                     size_t first_anchor_work = full_search_states_per_hop,
                                     std::optional<size_t> only_start = std::nullopt,
                                     bool extend_first_jump_work = false)
                {
                    const on_return clear_probe_snapshots([&] { probe_base_states = nullptr; });
                    size_t running = starts.size(), previous_states = 0, previous_probes = 0;
                    scalepnr::ElapsedClock::time_point started;
                    // Report each placement root including any nested reconnection attempts.
                    // Called before a new root and when the current placement pass exits.
                    const auto profile_start = [&](size_t index)
                    {
                        const auto now = scalepnr::ElapsedClock::now();
                        const auto states = routeSearchCounts()[static_cast<size_t>(RouteSearchEngine::moving_destination)];
                        if (running < starts.size())
                        {
                            const auto [tile, node, kind] = starts[running];
                            const auto us = std::chrono::duration_cast<std::chrono::microseconds>(now - started).count();
                            std::cerr << std::format(
                                "MOVING_PLACEMENT_ROOT net='{}' fixed={} aim=({},{}) start={}/{} tile=({},{}) "
                                "kind={} node={} hops={} root_state_limit={} states_including_nested={} "
                                "probes={} elapsed_us_including_nested={}\n",
                                route_task.net_name, fixed_sink, trace_aim.x, trace_aim.y, running, starts.size(),
                                tile->coord.x, tile->coord.y, int(kind), node, hops, expansion_limit,
                                states - previous_states, move_candidates - previous_probes, us);
                        }
                        running = index;
                        started = now;
                        previous_states = states;
                        previous_probes = move_candidates;
                    };
                    const on_return finish_profile([&] { if (profile_placement) profile_start(starts.size()); });
                    return visitForwardToPlacement(
                        starts, docking, expansion_limit, decisions, placement_observer, trace_aim,
                        nullptr, replay_failed_candidates ? &replay_deadends : nullptr,
                        [&](size_t index)
                        {
                            return &starts == &source_starts
                                       ? 0 : branch_prefixes[index].size();
                        }, RouteSearchEngine::moving_destination, hops, false, first_anchor_work,
                        [&](size_t index, size_t allowance)
                        {
                            if (index < first || (only_start && index != *only_start) || !valid_start(starts, index))
                                return size_t{0};
                            if (profile_placement)
                                profile_start(index);
                            return allowance;
                        }, nullptr, extend_first_jump_work);
                };

                // Record completed work across passes while keeping the selected route's result.
                // Called by the bounded, full, and alternate-heading passes in trace_anchors().
                const auto count_work = [](TraceRouteForward &trace, const TraceRouteForward &previous)
                {
                    trace.expansions_used += previous.expansions_used;
                    trace.expanded += previous.expanded;
                    trace.edge_checks += previous.edge_checks;
                    trace.tile_visit_rejects += previous.tile_visit_rejects;
                    trace.failed_states += previous.failed_states;
                    trace.failure_cache_hits += previous.failure_cache_hits;
                    trace.snapshot_lookup_checks += previous.snapshot_lookup_checks;
                };

                TraceRouteForward nearby;
                size_t immediate_work = 0;
                const bool outputs_blocked = allow_child_moves && !external_outputs.empty() &&
                    landing_order.connected_input_sites.size() == moving_depth_limit &&
                    landing_order.first_held_site.has_value();
                // Skip the distant input group when it would separate a nearby output tree.
                // A failed output proof can instead direct this scan toward the routed loads.
                const bool nearby_output_tree = has_nearby_output && connected_loads > 1;
                if (preferred_group && (prefer_loads || moving_trunks_stage || (!outputs_blocked && !nearby_output_tree)) &&
                    !feedback_receiver && !rejected_placements &&
                    !fixed_sink && !replaying && first < starts.size())
                {
                    const auto &[lo, hi] = *preferred_group;
                    const Coord center{(lo.x + hi.x) / 2, (lo.y + hi.y) / 2};
                    const auto work = std::clamp(moving_trace_budget / (starts.size() - first),
                        fixed_trace_budget, initial_moving_placement_states);
                    restrict_to_group = true;
                    docking.inspect_ineligible_arrivals = false;
                    nearby = run(hop_limit, center, work);
                    docking.inspect_ineligible_arrivals = true;
                    restrict_to_group = false;
                    if (nearby.success || nearby.cancelled)
                        return nearby;
                }

                // Moving a sink to the first exit of a distant driver can pull a whole chain
                // of connected cells across the mesh. First try to cover half the distance
                // to the preferred site. If that fails, keep every ordinary placement eligible.
                // A rejected placement may have established the first free start after
                // an occupied Takeoff. Give that new start the same nearby feedback check.
                // If every held placement connected its inputs but lost an output, try
                // the original sink area before moving the same distant neighbors.
                if ((nearby_feedback || (!rejected_placements &&
                     (has_nearby_output || connected_inputs > 1 || outputs_blocked))) &&
                    !fixed_sink && !replaying && first < starts.size())
                {
                    int nearest = std::numeric_limits<int>::max();
                    for (size_t i = first; i < starts.size(); ++i)
                        nearest = std::min(nearest, routeDistance(std::get<0>(starts[i])->coord, preferred_site));
                    // Keep ordinary order if its first placement already covered half the distance.
                    const bool started_far = outputs_blocked &&
                        routeDistance(*landing_order.first_held_site, preferred_site) > nearest / 2;
                    if (nearby_feedback || (nearest > 2 * fpga::ROUTE_DIRECTION_SWITCH_DISTANCE &&
                                            (has_nearby_output || connected_inputs > 1 || started_far)))
                    {
                        // A long JUMP can leave a feedback receiver behind. Use the same
                        // short radius when every held trial failed to reach an output fork.
                        const bool all_outputs_rejected = allow_child_moves && landing_order.rejected_outputs &&
                            landing_order.rejected_outputs->size() == moving_depth_limit;
                        preferred_distance = nearby_feedback || all_outputs_rejected
                            ? fpga::ROUTE_DIRECTION_SWITCH_DISTANCE : nearest / 2;
                        docking.inspect_ineligible_arrivals = false;
                        // This pass ranks sites before the ordinary search. Size each independent
                        // root by the number of alternatives so a large tree can still try both.
                        const auto preferred_work = std::clamp(moving_trace_budget / (starts.size() - first),
                            fixed_trace_budget, initial_moving_placement_states);
                        prefer_connected_inputs = allow_child_moves && !landing_order.connected_input_sites.empty();
                        auto preferred = run(hop_limit, preferred_site, preferred_work);
                        count_work(preferred, nearby);
                        nearby = std::move(preferred);
                        prefer_connected_inputs = false;
                        docking.inspect_ineligible_arrivals = true;
                        preferred_distance = 0;
                        if (nearby.success || nearby.cancelled)
                            return nearby;
                    }
                }
                // A single LOCAL or retained DST can have several free exits.
                // Check their Landing before descending through any one exit.
                if (!replaying && starts.size() > first)
                {
                    docking.inspect_ineligible_arrivals = false;
                    auto immediate = run(std::min<size_t>(1, hop_limit), aim);
                    immediate_work = immediate.expansions_used;
                    count_work(immediate, nearby);
                    nearby = std::move(immediate);
                    docking.inspect_ineligible_arrivals = !fixed_sink;
                    if (nearby.success || nearby.cancelled)
                        return nearby;
                }

                if (!fixed_sink && !docking.placement_extent && !starts.empty())
                {
                    if (!packing_extent)
                        packing_extent = packingCrossbarExtent(*fpga);
                    docking.placement_extent = packing_extent;
                }

                // Give the branch that found the slot its own retrace when the
                // other branches can only afford a fraction of that search.
                const size_t alternatives = std::max<size_t>(1, starts.size() - first);
                const size_t deep_limit = fixed_sink
                    ? std::max<size_t>(fixed_trace_budget, moving_trace_budget / alternatives)
                    : moving_trace_budget;
                if (placement_starts == &starts && hop_limit > 1 && *placement_start >= first &&
                    deep_limit < initial_moving_placement_states)
                {
                    // Search again from the successful placement start with its own search budget.
                    // Called by trace_anchors() after all direct JUMPs have been tried.
                    const auto retrace = [&](Coord heading)
                    {
                        auto attempt = run(hop_limit, heading, initial_moving_placement_states,
                                           full_search_states_per_hop, placement_start);
                        count_work(attempt, nearby);
                        nearby = std::move(attempt);
                        return nearby.success || nearby.cancelled;
                    };
                    if (retrace(aim) || (preferred_site != aim && retrace(preferred_site)))
                        return nearby;
                }

                if (immediate_work > starts.size() + 1)
                {
                    // Give the reachable first anchors a turn before spending full work on any one start.
                    const size_t initial_work = std::min(initial_moving_placement_states, deep_limit);
                    const size_t average_states = immediate_work / starts.size();
                    const size_t anchor_work = std::clamp(initial_work / average_states,
                        size_t{1}, full_search_states_per_hop);
                    auto bounded = run(hop_limit, aim, initial_work, anchor_work);
                    count_work(bounded, nearby);
                    if (bounded.success || bounded.cancelled)
                        return bounded;
                    nearby = std::move(bounded);
                }

                // Give the first JUMPs a turn before extending a capped branch within the root allowance.
                auto deeper = run(hop_limit, aim, deep_limit, full_search_states_per_hop,
                                  std::nullopt, true);
                // The original heading can reorder exits within the placed sink's bounds.
                if (fixed_sink && !deeper.success && !deeper.cancelled && search_origin.first != aim)
                {
                    auto alternate = run(hop_limit, search_origin.first, deep_limit,
                                         full_search_states_per_hop, std::nullopt, true);
                    count_work(alternate, deeper);
                    deeper = std::move(alternate);
                }
                count_work(deeper, nearby);
                return deeper;
            };
            forward = trace_anchors(anchors);
            remember_scan("indexed_branches");
            size_t traced_anchors = anchors.size();
            // Give newly available source-connected anchors their own Forward roots.
            // Called for authoritative siblings and for a prefix retained by a rejected move.
            const auto trace_added_starts = [&](const char *phase)
            {
                if (anchors.size() == traced_anchors || forward.success || forward.cancelled || scan_cancelled())
                    return;
                auto retry = trace_anchors(anchors, traced_anchors);
                traced_anchors = anchors.size();
                retry.expanded += forward.expanded;
                retry.tile_visit_rejects += forward.tile_visit_rejects;
                retry.failed_states += forward.failed_states;
                retry.failure_cache_hits += forward.failure_cache_hits;
                forward = std::move(retry);
                remember_scan(phase);
            };
            if (!forward.success && !forward.cancelled && route_task.fanout)
            {
                if (!collected_remaining_branches)
                    collect_remaining_branch_points();
                if (anchors.size() > traced_anchors && !scan_cancelled())
                {
                    PNR_LOG1("ROUT",
                             "Moving branching point: net='{}', exhausted={}, "
                             "additional={}, trunk_preserved=1",
                             route_task.net_name, traced_anchors, anchors.size() - traced_anchors);
                    if (decisions)
                        *decisions << "MOVE_BRANCHING_POINT exhausted=" << traced_anchors
                                   << " additional=" << anchors.size() - traced_anchors
                                   << " trunk_preserved=1\n";
                    trace_added_starts("additional_branches");
                }

                if (!forward.success && scan_cancelled())
                    forward.cancelled = true;
            }

            // Trace an occupied Takeoff suffix within its routing and replacement allowances.
            // Called by find_takeoff() after direct destination placement exhausts.
            auto trace_takeoff_suffix = [&](Tile &anchor, const AnchorTakeoff &takeoff,
                                            const std::vector<fpga::RouteCutNode> &departure_cuts,
                                            size_t &work_left, std::vector<Wire> &terminal,
                                            const decltype(RouteEndpoints::commit_reached_sink) &finish_suffix,
                                            const std::function<bool()> &takeoff_cancelled)
            {
                RouteEndpoints suffix_docking{[&](Tile &tile, int dst, bool owned, std::vector<Wire> &path)
                {
                    return (&tile != &anchor || dst != takeoff.jump.dst) &&
                           probe(tile, dst, owned, path, &takeoff);
                }};
                suffix_docking.search_cancel = &takeoff_cancelled;
                suffix_docking.commit_reached_sink = finish_suffix;
                suffix_docking.sink_depth = docking.sink_depth;
                suffix_docking.placement_allowed = docking.placement_allowed;
                suffix_docking.terminal_tiles = docking.terminal_tiles;
                suffix_docking.fixed_sink_position = docking.fixed_sink_position;
                suffix_docking.placement_extent = docking.placement_extent;
                suffix_docking.sink_probe_mode = RouteEndpoints::SinkProbeMode::nested;
                TraceRouteForward suffix;
                suffix.docking = &suffix_docking;
                size_t preview_left = 2 * full_search_states_per_hop;
                size_t preview_count = 0;
                // Reject impossible prefixes without starting recursive Moving before a sink is reached.
                // Called by trace_takeoff_suffix() for a driver and visitTakeoff() for transit.
                const TakeoffPathAccept check_continuation = [&](std::span<const Wire> continuation)
                {
                    if (!preview_left)
                        return true;
                    std::vector<Wire> prefix{takeoff.jump};
                    prefix.insert(prefix.end(), continuation.begin(), continuation.end());
                    markGraphArrivals(prefix);
                    const RouteReplacementBudget budget(preview_left, RouteReplacementBudget::Limit::cap);
                    const auto &remaining = RouteReplacementBudget::workLeft(preview_left);
                    const size_t before = remaining;
                    ++preview_count;
                    const bool possible = canTryPreemptingTakeoff(*this, departure_cuts, prefix, false);
                    preview_left -= before - remaining;
                    return possible || RouteReplacementBudget::exhausted();
                };
                if (!fixed_sink && !departure_cuts.empty())
                {
                    const auto victims = fpga::findNetRouteCutVictims(departure_cuts);
                    if (victims.size() == 1)
                    {
                        const auto &owner = victims.front();
                        const auto &binding = owner.net->routes[owner.binding_index];
                        auto *departure = Device::current().getTile(takeoff.jump.from.x, takeoff.jump.from.y);
                        if (departure && bindingFromTile(binding, *departure))
                        {
                            // All continuations displace this driver's Takeoff. Test the common
                            // request once. prepare_takeoff() still proves the entire candidate.
                            const bool possible = check_continuation({});
                            if (profile_placement)
                                std::cerr << std::format("MOVING_TAKEOFF_DRIVER_CHECK net='{}' from=({},{})/SRC_{} "
                                    "to=({},{})/DST_{} owner='{}' possible={}\n", route_task.net_name,
                                    takeoff.jump.from.x, takeoff.jump.from.y, takeoff.jump.jump,
                                    anchor.coord.x, anchor.coord.y, takeoff.jump.dst, binding.route_name, possible);
                            if (!possible)
                                return false;
                        }
                        else
                            suffix.accept_first_jump = &check_continuation;
                    }
                }
                suffix.engine = RouteSearchEngine::moving_destination;
                suffix.max_expansions = std::min(work_left, full_search_states_per_hop);
                const size_t suffix_limit = fixed_sink ? hop_limit - 1 : hop_limit;
                suffix.max_hops = std::min<size_t>(suffix_limit,
                    2 * searchHopLimit(fpga::ROUTE_DIAGNOSTIC_RADIUS));
                const bool found = suffix.visitForward(&anchor, fpga::CB_NODE_DST, takeoff.jump.dst,
                                              aim, 1, false, 0, &takeoff.jump.from);
                if (profile_placement && preview_count)
                    std::cerr << std::format("MOVING_TAKEOFF_PREVIEW net='{}' from=({},{})/SRC_{} "
                        "probes={} states={} suffix_states={} found={}\n", route_task.net_name,
                        takeoff.jump.from.x, takeoff.jump.from.y, takeoff.jump.jump, preview_count,
                        2 * full_search_states_per_hop - preview_left, suffix.expansions_used, found);
                work_left -= suffix.expansions_used;
                forward.expanded += suffix.expanded;
                terminal = std::move(suffix.fragments);
                return found;
            };

            size_t takeoff_replacement_work_left = 2 * moving_trace_budget;
            using TakeoffAnchor = std::tuple<const Tile *, int, const Tile *, int>;
            absl::flat_hash_map<TakeoffAnchor, size_t> anchor_replacement_work;
            // Share replacement work across direct and extended paths from occupied Takeoffs.
            // Called by sinkMoving() for retained and driver starts in each placement scan.
            auto find_takeoff = [&](const RouteStartNodes &starts, size_t *suffix_work_left = nullptr)
            {
                if (hop_limit == 0 || forward.success || forward.cancelled || replaying ||
                    !route_preemption_enabled || !canCutRoutes())
                    return;
                for (size_t start_index = 0; start_index < starts.size(); ++start_index)
                {
                    if (scan_cancelled() || !takeoff_replacement_work_left ||
                        (suffix_work_left && !*suffix_work_left))
                        return;
                    const auto [tile, node, type] = starts[start_index];
                    // Compact occupied Takeoffs encode only a driver LOCAL or a DST fork.
                    if (!tile || !valid_start(starts, start_index) ||
                        (&starts != &source_starts && (type != fpga::CB_NODE_DST || !fanout_preemption_enabled)))
                        continue;
                    if (!pnr::visitTakeoff(pnr::TakeoffJump{
                        {tile, type, node}, aim, scan_cancelled,
                        [&](const Wire &takeoff, Tile &anchor)
                        {
                            if (scan_cancelled() ||
                                (suffix_work_left ? *suffix_work_left == 0 : !docking.canPlaceIn(anchor)))
                                return TakeoffDecision::skip;
                            // Direct Landing and longer paths displace the same Takeoff owners.
                            auto &anchor_work_left = anchor_replacement_work.try_emplace(
                                TakeoffAnchor{tile, takeoff.jump, &anchor, takeoff.dst},
                                moving_trace_budget).first->second;
                            bool rejected = false;
                            // Stop this JUMP after its speculative replacement work runs out.
                            // Called by find_takeoff(), prepare_takeoff() and the suffix trace.
                            const std::function<bool()> takeoff_cancelled = [&]
                            {
                                return scan_cancelled() || !takeoff_replacement_work_left ||
                                       !anchor_work_left || RouteReplacementBudget::exhausted();
                            };
                            if (takeoff_cancelled())
                                return TakeoffDecision::skip;
                            std::vector<fpga::RouteCutNode> released;
                            std::vector<fpga::RouteCutNode> departure_cuts;
                            if (!preemptTakeoff(this, takeoff, route_task, true, &released, false, false, {}, {},
                                                suffix_work_left && !fixed_sink ? &departure_cuts : nullptr))
                                return TakeoffDecision::skip;
                            const AnchorTakeoff proof{takeoff, released};
                            // Verify the occupied departure and finish the reached sink on its proved path.
                            // Called by direct Landing and by the Forward suffix before its frames unwind.
                            const auto prepare_takeoff = [&](std::span<const Wire> terminal, size_t)
                            {
                                if (terminal.empty() || takeoff_cancelled() || !valid_start(starts, start_index))
                                {
                                    if (!fixed_sink)
                                        discard_trial();
                                    return false;
                                }
                                std::vector<Wire> route{takeoff};
                                route.insert(route.end(), terminal.begin(), terminal.end());
                                auto &arrival = route[1];
                                if (arrival.type == Wire::WIRE_ROUTE_EDGE)
                                    arrival.owns_from = false;
                                else
                                {
                                    arrival.pos = ROUTE_POS_TRANSIT;
                                    arrival.owns_dst = true;
                                }
                                markGraphArrivals(route);
                                // Charge each proved or refused cut to its physical JUMP and the current scan.
                                // Called by prepare_takeoff() for both direct Landing and traced suffixes.
                                const auto accept_takeoff = [&]
                                {
                                    // Check the moved sink outputs before the fixed retrace displaces any owners.
                                    // Called by accept_takeoff() for each candidate sink route.
                                    const auto check_takeoff = [&]
                                    {
                                        if (fixed_sink)
                                        {
                                            // Moving an owner can recurse through its entire input tree.
                                            // First check that the packed sink can still feed its existing branches.
                                            if (allow_child_moves && !external_outputs.empty())
                                            {
                                                MovedSourceTrunks outputs;
                                                if (!outputs.planReconnections(*this, incident_route_nets,
                                                                               moving_endpoint_set, true))
                                                {
                                                    if (profile_placement)
                                                        std::cerr << std::format("MOVING_TAKEOFF_OUTPUT_REJECT net='{}' "
                                                            "site=({},{})/{} from=({},{})/SRC_{}\n",
                                                            route_task.net_name, inst->coord.x, inst->coord.y, inst->pos,
                                                            takeoff.from.x, takeoff.from.y, takeoff.jump);
                                                    return false;
                                                }
                                            }
                                            return commitPreparedRouteWithPreemption(route, released,
                                                [&] { return preemptTakeoff(this, takeoff, route_task, true,
                                                    nullptr, false, false, route, {}, nullptr, &takeoff_moves); });
                                        }
                                        std::vector<fpga::RouteCutNode> cuts;
                                        return preemptTakeoff(this, takeoff, route_task, true, &released,
                                                   false, false, route, {}, &cuts) &&
                                               commitPreparedRouteWithPreemption(route, released) &&
                                               canTryPreemptingTakeoff(*this, cuts, route, decisions != nullptr);
                                    };
                                    size_t allowance = std::min(anchor_work_left, takeoff_replacement_work_left);
                                    const RouteReplacementBudget budget(allowance, RouteReplacementBudget::Limit::cap);
                                    const auto &available = RouteReplacementBudget::workLeft(allowance);
                                    const size_t before = available;
                                    const bool accepted = check_takeoff();
                                    const size_t used = before - available;
                                    takeoff_replacement_work_left -= used;
                                    anchor_work_left -= used;
                                    return accepted;
                                };
                                if (!accept_takeoff())
                                {
                                    rejected = true;
                                    rememberFailureDecision(std::format(
                                        "TAKEOFF_CANDIDATE_REJECT net=\"{}\" fixed={} from=({},{})/SRC_{} "
                                        "to=({},{})/DST_{} sink=({},{})/{}",
                                        route_task.net_name, fixed_sink, takeoff.from.x, takeoff.from.y,
                                        takeoff.jump, takeoff.to.x, takeoff.to.y, takeoff.dst,
                                        new_tile->coord.x, new_tile->coord.y, new_pos));
                                    if (!fixed_sink)
                                        discard_trial();
                                    return false;
                                }
                                if (fixed_sink)
                                {
                                    forward.fragments = std::move(route);
                                    forward_leased = true;
                                    return true;
                                }
                                const bool finished = finish_reached_sink(route, start_index);
                                resource_fits.clear();
                                return finished;
                            };
                            std::vector<Wire> terminal;
                            // Keep this departure selected while the suffix checks other continuations.
                            // Only report a rejected Takeoff after all those continuations fail.
                            const bool accepted = suffix_work_left
                                ? trace_takeoff_suffix(anchor, proof, departure_cuts, *suffix_work_left,
                                                       terminal, prepare_takeoff, takeoff_cancelled)
                                : !takeoff_cancelled() &&
                                  probe(anchor, takeoff.dst, anchor.cb.dst_busy.nodes.testBit(takeoff.dst),
                                        terminal, &proof) && prepare_takeoff(terminal, start_index);
                            if (accepted)
                                return TakeoffDecision::accept;
                            return rejected ? TakeoffDecision::reject : TakeoffDecision::skip;
                        }}))
                        continue;
                    active_starts = &starts;
                    forward.anchor = start_index;
                    forward.success = true;
                    remember_scan(suffix_work_left ? "takeoff_suffix" : "takeoff");
                    return;
                }

            };

            find_takeoff(anchors);
            if (!forward.success && move_search_cancelled())
                forward.cancelled = true;
            // The indexed and authoritative branches, including their eligible
            // takeoff cuts, are exhausted before trying another physical driver
            // exit.
            if (!forward.success && !forward.cancelled &&
                !move_search_cancelled())
            {
                if (source_starts.empty())
                    add_source_starts();
                if (!source_starts.empty())
                {
                    if (replaying)
                        replay_decisions << "FORWARD_PHASE source_exit\n";
                    PNR_LOG1("ROUT",
                             "Moving source-exit fallback: net='{}', "
                             "retained_reached={}, source_starts={}",
                             route_task.net_name, forward.expanded,
                             source_starts.size());
                    auto retry = trace_anchors(source_starts);
                    retry.expanded += forward.expanded;
                    retry.tile_visit_rejects += forward.tile_visit_rejects;
                    retry.failed_states += forward.failed_states;
                    retry.failure_cache_hits += forward.failure_cache_hits;
                    forward = std::move(retry);
                    remember_scan("source_exit");
                    active_starts = &source_starts;
                    // An empty retained tree must not bypass Takeoff preemption
                    // on the mapped source LOCAL or its first physical anchor.
                    find_takeoff(source_starts);
                }

            }

            if (!forward.success && !forward.cancelled && !move_search_cancelled())
            {
                size_t suffix_work_left = moving_trace_budget;
                if (nearby_feedback && !fixed_sink && !replaying)
                {
                    // Occupied departures can be the only way out of the driver.
                    // Charge their nearby placement probes to the same suffix allowance.
                    preferred_distance = feedback_radius;
                    size_t nearby_work = initial_moving_placement_states;
                    find_takeoff(anchors, &nearby_work);
                    find_takeoff(source_starts, &nearby_work);
                    suffix_work_left -= initial_moving_placement_states - nearby_work;
                    preferred_distance = 0;
                }
                find_takeoff(anchors, &suffix_work_left);
                find_takeoff(source_starts, &suffix_work_left);
            }

            trace_added_starts("new_trigger_prefix");
            move_scan_timed_out |= forward.cancelled;
            PNR_LOG1(
                "ROUT",
                "Moving trace: net='{}', reached={}, probes={}, complete={}",
                route_task.net_name, forward.expanded, move_candidates,
                forward.success);
            return forward.success;
        };

        // Report why the Forward search exhausted its candidates and restore the last live placement.
        // Called by sinkMoving() after the open search unwinds.
        const auto report_failed_placement = [&]
        {
            if (new_tile)
                discard_trial();
            if (move_scan_timed_out)
            {
                PNR_LOG1("ROUT",
                         "routeDesign moving scan timeout: inst='{}', "
                         "scanned={}, placed={}, "
                         "reject(place={},tried={},support={}), "
                         "time_ms(place={:.3f},"
                         "requirements={:.3f},support={:.3f})",
                         inst->makeName(FULL_NAME_LIMIT), move_candidates,
                         move_scan_placed_candidates, move_reject_place,
                         move_reject_tried, move_reject_support,
                         static_cast<double>(move_scan_place_ns) / 1000000.0,
                         static_cast<double>(move_scan_requirements_ns) /
                             1000000.0,
                         static_cast<double>(move_scan_support_ns) / 1000000.0);
                set_fail("Moving stage deadline reached during candidate scan");
                restore_move_cluster();
                restore_detached_passthroughs();
                return false;
            }

            move_failed_scans[inst_key] = failed_scans + 1;
            const auto restored = std::ranges::find(old_placements, inst, &MovedPlacement::inst);
            const Coord restored_coord = restored != old_placements.end() && restored->tile
                ? restored->tile->coord : old_coord;
            const int restored_pos = restored != old_placements.end() ? restored->pos : old_pos;
            // Failed placement scans are common while congestion is being
            // moved; only print the full grid-scan breakdown for a selected
            // debug route.
            if (moving_debug)
            {
                PNR_LOG1("ROUT",
                         "routeDesign moving debug: no candidate for inst='{}' "
                         "type='{}' "
                         "route='{}' old=({},{})/{}, scanned={}, no_tile={}, "
                         "cannot_place={}, already_tried={}, unsupported={}, "
                         "unroutable={}",
                         inst->makeName(FULL_NAME_LIMIT), inst->cell_ref->type,
                         route_task.net_name, restored_coord.x, restored_coord.y, restored_pos,
                         move_candidates, move_reject_no_tile,
                         move_reject_place,
                         move_reject_tried, move_reject_support,
                         move_reject_route);
            }

            set_fail("no candidate old=(" + std::to_string(restored_coord.x) + "," +
                     std::to_string(restored_coord.y) + ")/" +
                     std::to_string(restored_pos) +
                     " scanned=" + std::to_string(move_candidates) +
                     " no_tile=" + std::to_string(move_reject_no_tile) +
                     " cannot_place=" + std::to_string(move_reject_place) +
                     " already_tried=" + std::to_string(move_reject_tried) +
                     " unsupported=" + std::to_string(move_reject_support) +
                     " unroutable=" + std::to_string(move_reject_route) +
                     (placement_reject_reason.empty()
                          ? std::string{}
                          : " last_reason='" + placement_reject_reason + "'"));
            if (replay_failed_candidates && forward.expanded != 0)
            {
                const auto normal_forward = forward;
                const auto normal_reason = placement_reject_reason;
                const int normal_candidate_probes = move_candidates;
                try
                {
                    // Opt-in larger samples still have an explicit output
                    // bound; this setting never limits placement probes or the
                    // real route search.
                    if (const char *value =
                            std::getenv("SCALEPNR_FAILURE_REPLAY_LIMIT"))
                    {
                        char *end = nullptr;
                        const auto requested = std::strtoul(value, &end, 10);
                        if (end != value && *end == '\0' && requested > 0 &&
                            requested <= 4096)
                            replay_output_limit = requested;
                    }

                    // Never overwrite or delete artifacts from an earlier
                    // task/run.
                    const auto parent =
                        std::filesystem::absolute(failureArtifactDirectory());
                    for (size_t number = 1;; ++number)
                    {
                        const auto directory =
                            parent /
                            std::format("routing_failure_candidates_{:03}",
                                        number);
                        if (std::filesystem::create_directory(directory))
                        {
                            failure_candidate_directory = directory.string();
                            break;
                        }

                    }

                    replay_manifest.open(
                        std::filesystem::path(failure_candidate_directory) /
                        "index.txt");
                    replay_decisions.open(
                        std::filesystem::path(failure_candidate_directory) /
                        "forward_search.txt");
                    if (!replay_manifest || !replay_decisions)
                        throw std::runtime_error(
                            "cannot open candidate replay reports");
                    replay_manifest
                        << "net=" << route_task.net_name
                        << "\nnormal_reached=" << forward.expanded
                        << "\nnormal_candidates=" << reached_replay_candidates.size()
                        << "\nnormal_candidate_probes=" << normal_candidate_probes
                        << "\nmode=diagnostic-only\n"
                        << "replay_limit=" << replay_output_limit << '\n';
                    std::unordered_set<rtl::Net *> registry;
                    if (tech)
                    {
                        for (rtl::Module &module : tech->design.modules)
                            for (rtl::Net &net : module.nets)
                                registry.insert(&net);
                    }

                    else
                    {
                        for (const auto &[source, nets] : source_route_nets)
                            registry.insert(nets.begin(), nets.end());
                        for (int y = 0; y < fpga->size_height; ++y)
                            for (int x = 0; x < fpga->size_width; ++x)
                                if (Tile *tile = fpga->getTile(x, y))
                                    for (const auto &ref : tile->routedNets)
                                        if (ref.peer)
                                            registry.insert(ref.peer);
                    }

                    replay_nets.assign(registry.begin(), registry.end());
                    // Inventory the entire physical source tree before
                    // replaying its chosen anchors. A list of selected DSTs
                    // alone cannot prove tree exhaustion.
                    {
                        std::ofstream tree(
                            std::filesystem::path(failure_candidate_directory) /
                            "source_tree.txt");
                        if (!tree)
                            throw std::runtime_error(
                                "cannot open source tree report");
                        tree << "task=" << route_task.net_name << '\n'
                             << "source=" << instNameForDump(route_task.from)
                             << '/' << route_task.from_port << '\n';
                        std::unordered_set<Tile *> tree_tiles;
                        size_t matching = 0, fragments = 0;
                        auto print_node = [&](Coord coord,
                                              fpga::CBNodeNameType type,
                                              int node)
                        {
                            Tile *tile = fpga->getTile(coord.x, coord.y);
                            tree << coordForDump(coord) << '/'
                                 << static_cast<int>(type) << ':' << node;
                            if (tile)
                            {
                                tree_tiles.insert(tile);
                                tree << '['
                                     << nodeDebugName(*tile, type, node)
                                     << ']';
                                if (node >= 0 && node < CB_MAX_NODES)
                                    tree << "{leased="
                                         << fpga::congestionNodeMask(tile->cb,
                                                                     type)
                                                .testBit(node)
                                         << '}';
                            }

                        };

                        for (rtl::Net *net : replay_nets)
                        {
                            for (size_t bi = 0; bi < net->routes.size(); ++bi)
                            {
                                auto &binding = net->routes[bi];
                                const bool same_source = samePhysicalSource(
                                    binding.from, binding.from_port,
                                    route_task.from, route_task.from_port);
                                if (!same_source && net != route_task.net)
                                    continue;
                                const auto *route = fpga::routeBindingStorage(binding);
                                const size_t keep =
                                    same_source
                                        ? movingConnectedPrefixSize(binding)
                                        : 0;
                                const bool moving =
                                    moved_endpoint(binding.from) ||
                                    moved_endpoint(binding.to);
                                tree << "BINDING net=" << std::quoted(net->name)
                                     << " index=" << bi << " route="
                                     << std::quoted(binding.route_name)
                                     << " source="
                                     << instNameForDump(binding.from) << '/'
                                     << binding.from_port
                                     << " sink=" << instNameForDump(binding.to)
                                     << '/' << binding.to_port
                                     << " same_source=" << same_source
                                     << " moving_endpoint=" << moving
                                     << " complete="
                                     << (route && routeIsComplete(*route))
                                     << " fragments="
                                     << (route ? route->size() : 0)
                                     << " proven_prefix=" << keep << '\n';
                                if (!same_source || !route)
                                    continue;
                                ++matching;
                                for (size_t i = 0; i < route->size(); ++i)
                                {
                                    const Wire &wire = (*route)[i];
                                    ++fragments;
                                    const auto fork = fpga::forkAfter(wire);
                                    const bool selected = branch_nodes.contains(
                                        {fpga->getTile(wire.to.x, wire.to.y), fork.to_node,
                                         static_cast<fpga::CBNodeNameType>(fork.to_node_type)});
                                    tree
                                        << "FRAGMENT index=" << i
                                        << " type=" << wireTypeForDump(wire)
                                        << " shared=" << wire.shared
                                        << " owns_dst=" << wire.owns_dst
                                        << " owns_anchor=" << wire.owns_anchor
                                        << " pos=" << wire.pos
                                        << " proven=" << (i < keep)
                                        << " selected_start=" << selected
                                        << " exclusion="
                                        << (!selected && movingBranchAnchorDst(wire) < 0 ? "not_dst_anchor"
                                            : moving ? "moving_endpoint"
                                            : i >= keep
                                                ? "outside_proven_prefix"
                                            : !selected ? "not_selected"
                                                        : "none")
                                        << " path=";
                                    if (wire.type == Wire::WIRE_ROUTE_EDGE)
                                    {
                                        print_node(
                                            wire.from,
                                            static_cast<fpga::CBNodeNameType>(
                                                wire.from_node_type),
                                            wire.from_node);
                                        tree << " -> ";
                                        print_node(
                                            wire.to,
                                            static_cast<fpga::CBNodeNameType>(
                                                wire.to_node_type),
                                            wire.to_node);
                                    }

                                    else if (wire.type == Wire::WIRE_CROSSBAR)
                                    {
                                        print_node(wire.from,
                                                   wire.pos == ROUTE_POS_SOURCE
                                                       ? fpga::CB_NODE_LOCAL
                                                       : fpga::CB_NODE_DST,
                                                   wire.local);
                                        for (int joint :
                                             {wire.joint2, wire.joint})
                                            if (joint >= 0)
                                            {
                                                tree << " -> ";
                                                print_node(wire.from,
                                                           fpga::CB_NODE_JOINT,
                                                           joint);
                                            }

                                        if (wire.jump >= 0)
                                        {
                                            tree << " -> ";
                                            print_node(wire.from,
                                                       fpga::CB_NODE_SRC,
                                                       wire.jump);
                                            tree << " -> ";
                                            print_node(wire.to,
                                                       fpga::CB_NODE_DST,
                                                       wire.dst);
                                        }

                                    }

                                    else
                                        print_node(wire.from,
                                                   fpga::CB_NODE_LOCAL,
                                                   wire.local);
                                    tree << '\n';
                                }

                            }

                        }

                        tree << "TREE_TOTAL bindings=" << matching
                             << " fragments=" << fragments
                             << " tiles=" << tree_tiles.size()
                             << " selected_branch_starts=" << anchors.size()
                             << '\n';
                        if (!replay_ownership_index)
                            replay_ownership_index.emplace(replay_nets);
                        for (Tile *tile : tree_tiles)
                            fpga::auditTileCongestion(*tile, tree,
                                                      *replay_ownership_index);
                        replay_manifest << "source_tree="
                                        << (std::filesystem::path(
                                                failure_candidate_directory) /
                                            "source_tree.txt")
                                               .string()
                                        << '\n';
                    }

                    // Live tracing may be disabled, but failure replay still
                    // needs the FILE-based packing rejection/owner details, not
                    // just its boolean result.
                    if (!packing_trace)
                    {
                        packing_trace = std::shared_ptr<std::FILE>(
                            std::tmpfile(),
                            [](std::FILE *file)
                            {
                                if (file)
                                    std::fclose(file);
                            });
                        if (!packing_trace)
                            throw std::runtime_error(
                                "cannot open replay packing trace");
                        std::fprintf(packing_trace.get(), "net=%s\n",
                                     route_task.net_name.c_str());
                        failure_packing_trace = packing_trace;
                    }

                    unplace_detached_passthroughs("candidate-replay-start");
                    unplace_move_cluster("candidate-replay-start");
                    for (size_t i = 0; i < move_cluster.size(); ++i)
                        move_cluster[i]->pos = scan_start_positions[i];
                    replay_state_limit =
                        std::min(normal_forward.expanded, replay_output_limit);
                    replaying = true;
                    move_candidates = 0;
                    packing_note("CANDIDATE_REPLAY_BEGIN directory=" +
                                 failure_candidate_directory);
                    {
                        // Audit rejected exits and anchor tiles too, not only
                        // placement candidates. Build ownership evidence only
                        // in failure replay.
                        RouteCongestionTrace congestion(
                            route_task.net_name,
                            "Moving destination failure replay", replay_nets,
                            &replay_decisions);
                        scan_move_candidate(std::nullopt, std::numeric_limits<size_t>::max());
                    }

                    replay_manifest
                        << "replayed_states=" << forward.expanded
                        << "\nreplayed_candidates=" << replay_candidate
                        << "\nimages=" << replay_images
                        << "\ncompleted=" << !forward.cancelled
                        << "\ntruncated="
                        << (replay_truncated || replay_images_truncated)
                        << '\n';
                    packing_note(std::format(
                        "CANDIDATE_REPLAY_END candidates={} images={} "
                        "completed={}",
                        replay_candidate, replay_images, !forward.cancelled));
                }

                catch (const RouteSearchTimeout &)
                {
                    throw;
                }
                catch (const std::exception &error)
                {
                    packing_note("CANDIDATE_REPLAY_ERROR " +
                                 std::string(error.what()));
                    if (replay_manifest)
                        replay_manifest << "error=" << error.what() << '\n';
                }

                replaying = false;
                replay_decisions.close();
                replay_manifest.close();
                forward = normal_forward;
                move_candidates = normal_candidate_probes;
                placement_reject_reason = normal_reason;
            }

            restore_move_cluster();
            restore_detached_passthroughs();
            return false;
        };

        // Claim the proved trigger, reopen its incident routes, and finish them while the forward frame is live.
        // Called by finish_reached_sink() after the fixed-site retrace.
        const auto publish_move = [&](bool &published, MovingCandidateTiming *timing)
        {
            MovedRouteConnections connections;
            std::vector<RouteTask> affected;
            auto *moved_tasks = &affected;
            // The source-connected route is proven BEFORE accepting the placement.
            // Commit it before invalidating other incident bindings, and exclude
            // this now-complete trigger from the subsequent destination detachment
            // set.
            PNR_ASSERT(forward.success,
                       "Moving accepted a position without forward landing");
            const bool starts_at_source = active_starts == &source_starts;
            const bool retains_trigger =
                !starts_at_source && anchor_retains_trigger[forward.anchor];
            // A typed Takeoff needs the mapped output pin before its first arc can lease a node.
            if (starts_at_source && !forward.fragments.empty() &&
                forward.fragments.front().type == Wire::WIRE_ROUTE_EDGE &&
                forward.fragments.front().from_node_type == fpga::CB_NODE_LOCAL)
            {
                prependSourceEndpoint(forward.fragments, *route_task.from, route_task.from_port);
            }

            // Restore the candidate placement and any provisional leases on cancellation.
            // Called by sinkMoving() when the deadline expires before publishing its trigger.
            const auto restore_cancelled_placement = [&]
            {
                if (forward_leased)
                    fpga::releaseRouteLeases(forward.fragments);
                restore_move_cluster();
                restore_detached_passthroughs();
            };
            try
            {
                if (routeStageSearchCancelled())
                {
                    restore_cancelled_placement();
                    set_fail("routing cancelled before publishing the sink move");
                    return false;
                }
            }
            catch (const RouteSearchTimeout &)
            {
                restore_cancelled_placement();
                throw;
            }

            size_t rejected_fragment = forward.fragments.size();
            const bool leased = forward_leased || commitPreparedRoute(forward.fragments, &rejected_fragment);
            if (!leased)
            {
                std::string reason = "forward landing rejected during route lease";
                if (rejected_fragment < forward.fragments.size())
                {
                    const Wire &wire = forward.fragments[rejected_fragment];
                    reason += std::format(
                        " at fragment {} type={} pos={} from=({},{}) to=({},{}) "
                        "local={} src={} dst={} joint={} joint2={} edge={}:{}->{}:{}",
                        rejected_fragment, static_cast<int>(wire.type), wire.pos,
                        wire.from.x, wire.from.y, wire.to.x, wire.to.y, wire.local,
                        wire.jump, wire.dst, wire.joint, wire.joint2, wire.from_node_type,
                        wire.from_node, wire.to_node_type, wire.to_node);
                }
                restore_move_cluster();
                restore_detached_passthroughs();
                set_fail(std::move(reason));
                return false;
            }

            auto *binding = findNetRouteBinding(
                *route_task.net, *route_task.from, *route_task.to,
                route_task.from_port, route_task.to_port, route_task.net_name);
            MovedSourceTrunks output_trunks;
            {
                bool ready = false;
                // Undo the input and placement if an output fails or its timer interrupts the proof.
                // Called on leaving the output check in publish_move().
                // An occupied Takeoff can change other leases even at the same packed site.
                const auto rollback = on_return([&]
                {
                    if (ready)
                        return;
                    fpga::releaseRouteLeases(forward.fragments);
                    restore_move_cluster();
                    restore_detached_passthroughs_exact();
                });
                auto *rejections = !forward_leased && landing_order.rejected_outputs
                    ? &*landing_order.rejected_outputs : nullptr;
                if (allow_child_moves && rejections && std::ranges::any_of(*rejections, [&](const auto &prior)
                    { return prior.matches(moving_endpoint_closure, forward.fragments); }))
                {
                    set_fail("existing output branch already failed at this sink placement and input path");
                    return false;
                }
                ready = output_trunks.planReconnections(*this, incident_route_nets, moving_endpoint_set, true);
                if (!ready)
                {
                    if (!allow_child_moves && rejections && !InputRepairBudget::stopped() && !routeStageSearchCancelled())
                    {
                        auto &rejected = rejections->emplace_back();
                        rejected.site = placementKey(new_tile->coord, new_pos);
                        for (auto *cell : moving_endpoint_closure)
                            rejected.placement.emplace_back(cell, cell->tile.peer, cell->pos);
                        rejected.trigger = forward.fragments;
                    }
                    set_fail("new sink position could not reach an existing output branch");
                    return false;
                }
            }

            if (retains_trigger)
            {
                auto *existing = binding ? fpga::routeBindingStorage(*binding) : nullptr;
                const size_t keep = branch_prefixes[forward.anchor].size();
                if (!existing || keep == 0 || keep > existing->size() ||
                    (keep < existing->size() &&
                     !fpga::truncateNetRoute(
                         *route_task.net, binding - route_task.net->routes.data(),
                         keep)))
                {
                    fpga::releaseRouteLeases(forward.fragments);
                    restore_move_cluster();
                    restore_detached_passthroughs();
                    set_fail("forward landing could not retain its selected "
                             "private prefix");
                    return false;
                }

            }

            output_trunks.install();
            if (binding && !retains_trigger)
            {
                size_t index = binding - route_task.net->routes.data();
                fpga::discardNetBranch(*route_task.net, index);
            }

            std::vector<Wire> grounded;
            if (retains_trigger)
                grounded = *fpga::routeBindingStorage(*binding);
            else if (!starts_at_source)
                grounded = branch_prefixes[forward.anchor];
            size_t retry_prefix_size = grounded.size();
            if (!grounded.empty() && !forward.fragments.empty())
                fpga::leaseRebuiltArrival(grounded.back(), forward.fragments.front());
            grounded.insert(grounded.end(), forward.fragments.begin(),
                            forward.fragments.end());
            grounded.insert(grounded.end(), selected_borrowed_terminal.begin(),
                            selected_borrowed_terminal.end());
            if (starts_at_source)
            {
                prependSourceEndpoint(grounded, *route_task.from,
                                      route_task.from_port);
                const auto takeoff = std::ranges::find_if(grounded, [](const Wire &wire)
                {
                    return movingBranchAnchorDst(wire) >= 0;
                });
                if (takeoff != grounded.end())
                    retry_prefix_size = takeoff - grounded.begin() + 1;
            }
            binding = findNetRouteBinding(*route_task.net, *route_task.from,
                                          *route_task.to, route_task.from_port,
                                          route_task.to_port, route_task.net_name);
            auto *slot = binding ? fpga::routeBindingStorage(*binding) : nullptr;
            if (slot)
                *slot = std::move(grounded);
            else
            {
                route_task.to->wires.push_back(std::move(grounded));
                slot = &route_task.to->wires.back();
            }

            size_t storage = findRouteIndex(*route_task.to, slot);
            size_t committed = fpga::attachNetRoute(
                *route_task.net, *route_task.to, storage, route_task.from,
                route_task.to, route_task.from_port, route_task.to_port,
                route_task.net_name);
            const auto trigger_route_id = route_task.net->routes[committed].route_id;
            fpga::registerNetRouteTiles(*route_task.net, *slot, committed);
            auto is_grounded_trigger = [&](const rtl::NetRouteBinding &candidate)
            {
                return candidate.from == route_task.from &&
                       candidate.to == route_task.to &&
                       candidate.from_port == route_task.from_port &&
                       candidate.to_port == route_task.to_port &&
                       candidate.route_name == route_task.net_name;
            };

            route_changed = route_progress = true;
            for (rtl::Inst *member : move_cluster)
            {
                if (!member || !member->tile.peer)
                {
                    continue;
                }

                reopenMovedPlacement(*this, *member);
            }

            size_t unrouted = 1; // The triggering connection is already repaired.
            std::vector<RouteTask> moved_constant_tasks;
            std::vector<RouteTask> cut_outputs;
            auto appendMovedRouteTask = [&](const RouteTask &route_task)
            {
                if (routeWasCut(route_task))
                    return;

                if (route_task.net && route_task.net->distributed_source)
                {
                    appendUniqueRouteTask(moved_constant_tasks, route_task);
                    return;
                }

                for (RouteTask &old : *moved_tasks)
                {
                    if (!sameRouteTask(old, route_task))
                    {
                        continue;
                    }

                    old.fanout = old.fanout || route_task.fanout;
                    return;
                }

                moved_tasks->push_back(route_task);
            };

            RouteTask saved_debug_active_task = debug_active_route_task;
            bool saved_debug_active_task_valid = debug_active_route_task_valid;
            debug_active_route_task = route_task;
            debug_active_route_task_valid = true;
            if (!incident_route_nets.empty())
            {
                std::vector<fpga::NetRouteRef> moved_sink_routes;
                for (rtl::Net *net : incident_route_nets)
                {
                    if (!net)
                    {
                        continue;
                    }

                    // A moved clock sink is repaired by its dedicated tree router
                    // after ordinary routing. Keep the old protected leases
                    // reserved until then.
                    if (pnr::movementDefersProtectedTree(net->route_protected,
                                                         net->distributed_source))
                    {
                        clock_routes_dirty =
                            std::any_of(net->routes.begin(), net->routes.end(),
                                        [&](const rtl::NetRouteBinding &binding)
                                        {
                                            return moved_endpoint(binding.from) ||
                                                   moved_endpoint(binding.to);
                                        }) ||
                            clock_routes_dirty;
                        continue;
                    }

                    for (size_t route_index = 0; route_index < net->routes.size();
                         ++route_index)
                    {
                        rtl::NetRouteBinding &binding = net->routes[route_index];
                        // Co-moved sinks form one atomic invalidation set; routes
                        // starting at moved sources are handled by source-tree
                        // invalidation below.
                        if (!moved_endpoint(binding.from) &&
                            moved_endpoint(binding.to) &&
                            !is_grounded_trigger(binding))
                        {
                            moved_sink_routes.push_back({net, route_index});
                            const auto *route = fpga::routeBindingStorage(binding);
                            if (net->routeCanBePreempted() && route && !route->empty())
                                rememberCutRoute(*net, route_index);
                        }

                    }

                }

                fpga::invalidateMovedSinkRoutes(moved_sink_routes);
                for (const fpga::NetRouteRef &route_ref : moved_sink_routes)
                {
                    if (!route_ref.net || route_ref.net->routeCanBePreempted() ||
                        route_ref.net->distributed_source)
                    {
                        continue;
                    }

                    // Protected infrastructure will choose a fresh branch from its
                    // live tree; an old shared-prefix replica must not bias that
                    // later search.
                    fpga::discardNetBranch(*route_ref.net, route_ref.binding_index);
                }

                std::vector<std::pair<rtl::Inst *, std::string>> unrouted_sources;
                auto already_unrouted_source =
                    [&](rtl::Inst *source, const std::string &port)
                {
                    return std::any_of(
                        unrouted_sources.begin(), unrouted_sources.end(),
                        [&](const auto &old)
                        { return old.first == source && old.second == port; });
                };

                for (rtl::Net *net_ptr : incident_route_nets)
                {
                    if (!net_ptr)
                    {
                        continue;
                    }

                    rtl::Net &net = *net_ptr;
                    // Distributed protected sources are ordinary Moving work; only
                    // other infrastructure nets retain a separate repair owner.
                    if (!net.routeCanBePreempted() && !net.distributed_source)
                    {
                        continue;
                    }

                    for (size_t route_index = 0; route_index < net.routes.size();
                         ++route_index)
                    {
                        rtl::NetRouteBinding binding = net.routes[route_index];
                        if (is_grounded_trigger(binding))
                            continue;
                        if (!moved_endpoint(binding.from) &&
                            !moved_endpoint(binding.to))
                        {
                            continue;
                        }

                        if (!binding.from || binding.from_port.empty())
                        {
                            continue;
                        }

                        // Already connected branches remain attached to the replacement trunk.
                        if (moved_endpoint(binding.from))
                        {
                            if (already_unrouted_source(binding.from,
                                                        binding.from_port))
                            {
                                continue;
                            }

                            unrouted_sources.push_back(
                                {binding.from, binding.from_port});
                            if (moving_debug)
                            {
                                PNR_LOG1("ROUT",
                                         "routeDesign moving debug: unroute moved "
                                         "source='{}' "
                                         "port='{}' because route='{}' starts at "
                                         "moved inst",
                                         binding.from ? binding.from->makeName(
                                                            FULL_NAME_LIMIT)
                                                      : std::string{},
                                         binding.from_port, binding.route_name);
                            }

                            std::vector<RouteTask> changed_source;
                            unrouted += unrouteSourceTree(net, binding.from,
                                binding.from_port, changed_source, false, true, true, &output_trunks);
                            for (const auto &changed : changed_source)
                            {
                                if (routeWasCut(changed))
                                    appendUniqueRouteTask(cut_outputs, changed);
                                else
                                    appendMovedRouteTask(changed);
                            }

                            continue;
                        }

                        std::vector<Wire> *sink_route = fpga::routeBindingStorage(binding);
                        rtl::NetRouteBinding *current_binding =
                            &net.routes[route_index];
                        bool has_external_seed =
                            binding.from &&
                            hasOtherCompleteSourceBinding(
                                *binding.from, binding.from_port, current_binding);
                        size_t sink_route_size_before =
                            sink_route ? sink_route->size() : 0;
                        bool binding_debug =
                            moving_debug ||
                            routeDebugMatches("SCALEPNR_DEBUG_TASK_NET",
                                              binding.route_name);
                        size_t shared_prefix_before = 0;
                        if (sink_route)
                        {
                            while (shared_prefix_before < sink_route->size() &&
                                   (*sink_route)[shared_prefix_before].shared)
                            {
                                ++shared_prefix_before;
                            }

                        }

                        std::vector<Wire> route_before_invalidation =
                            binding_debug && sink_route ? *sink_route
                                                        : std::vector<Wire>{};
                        if (binding_debug)
                        {
                            PNR_LOG1(
                                "ROUT",
                                "routeDesign moving debug: unroute branch net='{}' "
                                "from='{}'/'{}' to='{}'/'{}' because moved inst is "
                                "sink; "
                                "fragments={}, shared_prefix={}, "
                                "private_or_nonprefix={}",
                                binding.route_name,
                                binding.from
                                    ? binding.from->makeName(FULL_NAME_LIMIT)
                                    : std::string{},
                                binding.from_port,
                                binding.to ? binding.to->makeName(FULL_NAME_LIMIT)
                                           : std::string{},
                                binding.to_port, sink_route_size_before,
                                shared_prefix_before,
                                sink_route_size_before - shared_prefix_before);
                        }

                        // Every moved sink invalidates its binding, including
                        // bindings whose route is already empty. Retain only a
                        // reusable source or shared prefix and always schedule the
                        // new destination. Moving changes only the sink endpoint,
                        // so retain the committed source takeoff and reroute the
                        // invalid destination suffix. The complete moved-sink set
                        // was detached atomically before this scheduling pass,
                        // including bindings whose route was already empty.
                        bool branch_removed = true;
                        bool needs_reroute = branch_removed;
                        if (binding_debug)
                        {
                            PNR_LOG1(
                                "ROUT",
                                "routeDesign moving debug: branch removal net='{}' "
                                "binding_removed={} sink_route_found={} "
                                "external_seed={} "
                                "needs_reroute={} size_before={} size_after={}",
                                binding.route_name, branch_removed,
                                sink_route != nullptr, has_external_seed,
                                needs_reroute, sink_route_size_before,
                                sink_route ? sink_route->size() : 0);
                            size_t retained = sink_route ? sink_route->size() : 0;
                            if (retained < route_before_invalidation.size())
                            {
                                std::vector<Wire> removed(
                                    route_before_invalidation.begin() +
                                        static_cast<std::ptrdiff_t>(retained),
                                    route_before_invalidation.end());
                                logMovedSuffixLeaseAudit(binding.route_name,
                                                         removed);
                            }

                        }

                        if (needs_reroute)
                        {
                            RouteTask branch_task{.from = binding.from,
                                                  .to = binding.to,
                                                  .net = &net,
                                                  .from_port = binding.from_port,
                                                  .to_port = binding.to_port,
                                                  .net_name = binding.route_name,
                                                  .fanout =
                                                      !net.distributed_source &&
                                                      has_external_seed};
                            if (binding_debug)
                            {
                                PNR_LOG1("ROUT",
                                         "routeDesign moving debug: schedule "
                                         "branch task fanout={} "
                                         "net='{}'",
                                         branch_task.fanout, branch_task.net_name);
                            }

                            ++unrouted;
                            appendMovedRouteTask(branch_task);
                        }

                    }

                }

            }

            debug_active_route_task = std::move(saved_debug_active_task);
            debug_active_route_task_valid = saved_debug_active_task_valid;

            if (moved_tasks)
            {
                // Keep the triggering route alive when it has no existing
                // NetRouteBinding yet.
                RouteTask live_task = route_task;
                // A moved endpoint needs one ordinary route at the new tile before
                // fanout branching can resume.
                if (moved_endpoint(live_task.from) || moved_endpoint(live_task.to))
                {
                    const std::vector<Wire> *live_route = findBoundRoute(
                        live_task.net, live_task.from, live_task.to,
                        live_task.from_port, live_task.to_port, live_task.net_name);
                    live_task.fanout =
                        !(live_task.net && live_task.net->distributed_source) &&
                        (live_task.fanout ||
                         (moved_endpoint(live_task.to) &&
                          routeStartsAtFork(live_route) &&
                          live_task.from &&
                          sourceTreeHasCompleteExit(*live_task.from,
                                                    live_task.from_port)));
                }

                bool live_task_already_scheduled =
                    std::any_of(moved_tasks->begin(), moved_tasks->end(),
                                [&](const RouteTask &scheduled)
                                { return sameRouteTask(scheduled, live_task); });
                if (!live_task_already_scheduled)
                {
                    appendUniqueRouteTask(*moved_tasks, live_task);
                    ++unrouted;
                }

                else if (unrouted == 0)
                {
                    unrouted = 1;
                }

                // A relocation owns the complete incident task set. Bindings that
                // were already empty still need to be routed before this focus can
                // finish.
                pnr::enqueueIncompleteAffectedTasks(
                    candidate_route_tasks,
                    [&](const RouteTask &candidate_task)
                    {
                        const std::vector<Wire> *candidate_route = findBoundRoute(
                            candidate_task.net, candidate_task.from,
                            candidate_task.to, candidate_task.from_port,
                            candidate_task.to_port, candidate_task.net_name);
                        return candidate_route && routeIsComplete(*candidate_route);
                    },
                    [&](const RouteTask &candidate_task)
                    {
                        size_t before = moved_tasks->size();
                        appendMovedRouteTask(candidate_task);
                        return moved_tasks->size() != before;
                    });
                // The candidate was checked against these physical output
                // endpoints. A fresh Generic task must not insert another source
                // passthrough here: its MUX may enter a different, disconnected
                // routing component even though the validated LUT output reaches
                // every unchanged load. Existing generated endpoints were already
                // rehomed and checked with the cluster.
                for (RouteTask &moved_task : *moved_tasks)
                {
                    if (moved_endpoint(moved_task.from))
                        moved_task.endpoints_prepared = true;
                }

                pnr::prioritizeMovingTrigger(
                    *moved_tasks, live_task,
                    [&](const RouteTask &queued, const RouteTask &trigger)
                    { return sameRouteTask(queued, trigger); });
                if (moving_debug)
                {
                    PNR_LOG1("ROUT",
                             "routeDesign moving debug: moved task list has {} "
                             "tasks after "
                             "moving inst='{}'",
                             moved_tasks->size(), inst->makeName(FULL_NAME_LIMIT));
                    for (const RouteTask &moved_task : *moved_tasks)
                    {
                        PNR_LOG1(
                            "ROUT",
                            "routeDesign moving debug: task fanout={} net='{}' "
                            "from='{}'/'{}' to='{}'/'{}'",
                            moved_task.fanout, moved_task.net_name,
                            moved_task.from
                                ? moved_task.from->makeName(FULL_NAME_LIMIT)
                                : std::string{},
                            moved_task.from_port,
                            moved_task.to ? moved_task.to->makeName(FULL_NAME_LIMIT)
                                          : std::string{},
                            moved_task.to_port);
                    }

                }

            }

            std::string constant_reroute_failure;
            if (!routeConstantTasksImmediately(moved_constant_tasks,
                                               &constant_reroute_failure))
            {
                published = true;
                set_fail(constant_reroute_failure);
                const auto failed_const = std::ranges::find_if(moved_constant_tasks,
                    [&](const RouteTask &load) { return !routeTaskIsComplete(load); });
                failRouting(failed_const == moved_constant_tasks.end() ? &route_task : &*failed_const,
                            constant_reroute_failure);
                return false;
            }

            if (unrouted == 0)
            {
                restore_move_cluster();
                restore_detached_passthroughs();
                set_fail("move produced no affected routes");
                return false;
            }

            if (moving_debug || envFlagEnabled("SCALEPNR_ROUTE_MOVE_DETAIL"))
            {
                PNR_LOG1("ROUT",
                         "routeDesign moving: inst='{}' type='{}' ({},{})/{} -> "
                         "({},{})/{}, tried={}, unrouted_routes={}",
                         inst->makeName(FULL_NAME_LIMIT), inst->cell_ref->type,
                         old_coord.x, old_coord.y, old_pos, new_tile->coord.x,
                         new_tile->coord.y, new_pos, tried.size(), unrouted);
            }

            // Capture destination occupancy immediately after relocation and before
            // rerouting changes it.
            if (moved_tasks && envFlagEnabled("SCALEPNR_ROUTE_MOVE_TARGET_DUMP"))
            {
                for (size_t task_index = 0; task_index < moved_tasks->size();
                     ++task_index)
                {
                    const RouteTask &moved_task = (*moved_tasks)[task_index];
                    if (routeDebugMatches("SCALEPNR_DEBUG_TASK_NET",
                                          moved_task.net_name))
                    {
                        dumpTargetCandidateSummaryLog(moved_task, task_index);
                    }

                }

            }

            for (auto *member : move_cluster)
                for (auto &input : movingInputTasks(*member, route_task.net))
                    appendMovingConnection(connections.inputs, input);
            connections.outputs = std::move(cut_outputs);
            for (const auto &affected : *moved_tasks)
            {
                if (sameMovingConnection(affected, route_task))
                    continue;
                if (moved_endpoint(affected.from))
                    appendMovingConnection(connections.outputs, affected);
                else
                    appendMovingConnection(connections.inputs, affected);
            }
            collectMovedConnections(move_cluster, route_task, connections);
            // Pending connections need the same packed source as displaced routes.
            // Inserting a mux here can leave it at a rejected placement.
            for (auto &output : connections.outputs)
                if (moved_endpoint(output.from))
                    output.endpoints_prepared = true;
            connections.cell = inst;
            connections.trigger_net = route_task.net;
            connections.trigger_route_id = trigger_route_id;
            connections.retained_prefix = retry_prefix_size;
            // Charge publication and incident-route collection to this placement search.
            RouteSearchBudget::expired(nullptr);
            published = true;
            if (timing)
                timing->report("publish");
            return finish_placement(connections, affected);
        };

        // Retrace the exact packed sink and finish its move before returning to the reached Forward arrival.
        // Called by the free and occupied searches in scan_move_candidate().
        finish_reached_sink = [&](std::span<const Wire> path, size_t anchor)
        {
            PNR_ASSERT(new_tile && inst->tile.peer == new_tile && inst->pos == new_pos,
                       "Moving reached a path without its packed sink");
            const auto site = placementKey(new_tile->coord, new_pos);
            // In the short nearby search, favor sites where the first pass
            // connected every input. Leave other slots uncharged and untried
            // so the ordinary search can still use them with child moves.
            if (prefer_connected_inputs && landing_order.free_sites.contains(site) &&
                !landing_order.connected_input_sites.contains(site))
            {
                discard_trial();
                return false;
            }
            if (!MovingRollback::beginPlacement(moving_depth_limit))
            {
                placement_depth_exhausted = true;
                discard_trial();
                return false;
            }
            std::optional<MovingCandidateTiming> timing;
            if (profile_placement)
                timing.emplace("sink", inst, std::nullopt);
            tried.push_back(site);
            if (moving_trunks_stage)
            {
                if (allow_child_moves)
                    landing_order.free_sites.erase(site);
                else
                    landing_order.free_sites.insert(site);
            }
            MovingRollback::trying(path);
            const size_t placement_depth = route_detail::routeSearchDepth(path);
            const size_t placement_fragments = path.size();
            auto saved_forward = std::move(forward);
            const auto *saved_starts = active_starts;
            auto saved_deadends = std::move(replay_deadends);
            const bool saved_timeout = move_scan_timed_out;
            const on_return restore_scan([&]
            {
                forward = std::move(saved_forward);
                active_starts = saved_starts;
                replay_deadends = std::move(saved_deadends);
                move_scan_timed_out = saved_timeout;
                routing_placed_sink = false;
                forward_leased = false;
                probe_base_states = nullptr;
                detailed_base_states.clear();
            });

            forward = {};
            selected_terminal.clear();
            selected_borrowed_terminal.clear();
            bool published = false;
            if (scan_move_candidate(anchor, placement_depth))
            {
                PNR_LOG1("ROUT",
                         "Moving sink fixed route: net='{}', placement_fragments={}, routed_fragments={}",
                         route_task.net_name, placement_fragments, forward.fragments.size());
                move_failed_scans.erase(inst_key);
                if (timing)
                    timing->report("retrace");
                if (publish_move(published, timing ? &*timing : nullptr))
                    return true;
            }
            else
            {
                restore_move_cluster();
                restore_detached_passthroughs();
                rememberFailureDecision(std::format(
                    "MOVING_FIXED_RETRACE_REJECT endpoint=sink net=\"{}\" placement_depth={}",
                    route_task.net_name, placement_depth));
                if (move_search_cancelled())
                    set_fail("routing cancelled during the fixed sink retrace");
            }

            ++rejected_placements;
            if (move_search_cancelled())
            {
                cancelled_published_move = published;
                return false;
            }
            if (published)
            {
                // The placement callback restored the incoming routes and original packing.
                // Rebuild the start list from that state before continuing the suspended path.
                incident_route_nets = incidentRouteNets(moving_endpoint_set, route_task.net);
                add_trigger_starts();
            }
            discard_trial();
            placement_depth_exhausted = !MovingRollback::canMove(moving_depth_limit);
            if (placement_depth_exhausted)
                return false;
            rememberFailureDecision(std::format(
                "MOVING_SINK_RESUME net=\"{}\" anchor={} placement_depth={}",
                route_task.net_name, anchor, placement_depth));
            return false;
        };

        if (scan_move_candidate(std::nullopt, std::numeric_limits<size_t>::max()))
            return true;
        if (routeStageSearchCancelled())
        {
            if (!cancelled_published_move)
            {
                restore_move_cluster();
                restore_detached_passthroughs();
                if (!fail_reason || fail_reason->empty())
                    set_fail("Moving stage deadline reached during candidate scan");
            }
            return false;
        }

        if (placement_depth_exhausted)
        {
            restore_move_cluster();
            restore_detached_passthroughs();
            set_fail("sink move reached the placement depth limit");
            return false;
        }
        return report_failed_placement();
    }
}

// Try a physical Takeoff from the input driver's placed output.
// Used in moving_test.cpp, source_boundary_restarts.cpp and source_candidate_inputs.cpp.
bool RouteDesign::routeInputSourceTry(
    rtl::Inst &driver, const std::string &port, Tile &route_tile, int src,
    BackwardTakeoffChoice &choice, const BackwardTakeoffStateView *state_view)
{
    Tile *resource = driver.tile.peer;
    // I/O endpoints can map to a CB several tiles away without canonical
    // attachment. Use the same typed, offset-aware endpoint lookup as routing,
    // then prove the exact takeoff against live and hypothetical reservations.
    if (!resource ||
        routeTileEndpointNodes(route_tile, driver, port, true) == NodeMask{})
    {
        choice.counts_toward_probe_limit = false;
        return false;
    }

    return routeOutTry(driver, *resource, driver.pos, port, route_tile, src,
                       choice, nullptr, state_view);
}

// Prove the required Takeoff and keep all outputs routable at the candidate placement.
// Called by RouteDesign::driverMoving() and RouteDesign::routeInputSourceTry(), with calls in 1.4_trace_docking_5x5.cpp and source_local_input.cpp.
// Check all driver outputs together, reserving each proposed Takeoff in the placement trial.
// Called by RouteDesign::driverMoving() and RouteDesign::routeInputSourceTry().
bool RouteDesign::routeOutTry(rtl::Inst &inst, Tile &resource_tile, int pos,
                              const std::string &required_port,
                              Tile &required_route_tile, int required_src,
                              BackwardTakeoffChoice &takeoff,
                              std::string *fail_reason,
                              const BackwardTakeoffStateView *state_view,
                              bool allow_busy_takeoff)
{
    auto fail = [&](const std::string &reason)
    {
        if (fail_reason)
        {
            *fail_reason = reason;
        }

        return false;
    };

    const bool debug_takeoff =
        sourceTimeoutTraceEnabled(*this) || RouteCongestionTrace::current ||
        routeDebugMatches("SCALEPNR_DEBUG_TASK_NET",
                          inst.makeName(FULL_NAME_LIMIT));
    auto debug_node_name =
        [](const CBType &type, fpga::CBNodeNameType node_type, int node)
    {
        const std::string *name = type.nodeName(node_type, node);
        return name ? *name : std::string{};
    };

    if (!inst.tile.peer || !inst.cell_ref.peer || pos < 0 || required_src < 0)
    {
        return fail("invalid placement or required source node");
    }

    Tile *saved_tile = &*inst.tile;
    Coord saved_coord = inst.coord;
    int saved_pos = inst.pos;
    const bool placement_changed =
        saved_tile != &resource_tile || saved_pos != pos;
    auto invalidate_reservations = [&]()
    {
        if (!placement_changed)
            return;
        for (Tile *resource : {saved_tile, &resource_tile})
            if (Tile *route = fpga->routeTile(*resource))
                route->input_joint_reservations_initialized = false;
    };

    invalidate_reservations();
    inst.tile.clear();
    inst.tile.set(static_cast<Referable<Tile> *>(&resource_tile));
    inst.coord = resource_tile.coord;
    inst.pos = pos;
    auto restore = [&]()
    {
        inst.tile.clear();
        inst.tile.set(static_cast<Referable<Tile> *>(saved_tile));
        inst.coord = saved_coord;
        inst.pos = saved_pos;
        invalidate_reservations();
    };

    struct OutputPort
    {
        std::string name;
        rtl::Net *net = nullptr;
        Coord target;
    };

    std::vector<OutputPort> outputs;
    auto append_output =
        [&](const std::string &name, rtl::Net *net, Coord target)
    {
        if (name.empty() || std::any_of(outputs.begin(), outputs.end(),
                                        [&](const OutputPort &old)
                                        { return old.name == name; }))
        {
            return;
        }

        outputs.push_back({name, net, target});
    };

    for (rtl::Conn &conn : inst.conns)
    {
        if (!conn.port_ref.peer || conn.port_ref->type != rtl::Port::PORT_OUT ||
            conn.port_ref->is_global || conn.peer)
        {
            continue;
        }

        Coord target = resource_tile.coord;
        for (auto *sink_ref : rtl::Conn::getSinks(conn))
        {
            rtl::Conn *sink =
                sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
            if (sink && sink->inst_ref.peer && sink->inst_ref->tile.peer)
            {
                target = sink->inst_ref->tile->coord;
                break;
            }

        }

        append_output(conn.port_ref->makeName(),
                      findNetByDesignator(inst, conn.port_ref->designator),
                      target);
    }

    append_output(required_port, nullptr, required_route_tile.coord);
    std::stable_partition(outputs.begin(), outputs.end(),
                          [&](const OutputPort &port)
                          { return port.name == required_port; });

    std::unordered_map<Tile *, CBState> states;
    std::unordered_map<Tile *, NodeMask> reserved_locals;
    auto initial_state = [&](Tile *tile)
    {
        if (state_view)
        {
            auto found = state_view->find(tile);
            if (found != state_view->end())
            {
                return found->second;
            }

        }

        return tile->cb;
    };

    bool required_selected = false;
    for (const OutputPort &output : outputs)
    {
        // A completed output at the current position already has its Takeoff.
        // A different placement still has to prove every output can leave it.
        if (!placement_changed && output.name != required_port &&
            sourceTreeHasCompleteExit(inst, output.name))
        {
            continue;
        }

        std::vector<Tile *> route_tiles =
            routeTileCandidates(inst, output.name, true, &output.target);
        if (output.name == required_port)
        {
            route_tiles.erase(
                std::remove_if(route_tiles.begin(), route_tiles.end(),
                               [&](Tile *tile)
                               { return tile != &required_route_tile; }),
                route_tiles.end());
        }

        bool selected = false;
        bool required_topology_candidate = false;
        if (debug_takeoff)
        {
            PNR_LOG1("ROUT",
                     "routeOutTry output: inst='{}', resource=({},{})/{}, "
                     "port='{}', required={}, route_candidates={}",
                     inst.makeName(FULL_NAME_LIMIT), resource_tile.coord.x,
                     resource_tile.coord.y, pos, output.name,
                     output.name == required_port, route_tiles.size());
        }

        for (Tile *route_tile : route_tiles)
        {
            if (!route_tile || !route_tile->cb_type)
            {
                continue;
            }

            NodeMask locals =
                routeTileEndpointNodes(*route_tile, inst, output.name, true);
            if (debug_takeoff)
            {
                PNR_LOG1("ROUT",
                         "routeOutTry route tile: coord=({},{}) type='{}', "
                         "port='{}', locals={}, required_src={}",
                         route_tile->coord.x, route_tile->coord.y,
                         route_tile->cb_type->name, output.name, locals.str(),
                         output.name == required_port ? required_src : -1);
            }

            selected = locals.for_each_set_bit(
                [&](int local)
                {
                    const bool reserved =
                        reserved_locals[route_tile].testBit(local);
                    const bool foreign_owner =
                        sourceLocalOwnedByDifferentEndpoint(
                            *route_tile, local, inst, output.name, output.net);
                    if (reserved || foreign_owner)
                    {
                        if (debug_takeoff)
                        {
                            PNR_LOG1(
                                "ROUT",
                                "routeOutTry local reject: coord=({},{}) "
                                "local={} "
                                "name='{}', reserved={}, foreign_owner={}",
                                route_tile->coord.x, route_tile->coord.y, local,
                                debug_node_name(*route_tile->cb_type,
                                                fpga::CB_NODE_LOCAL, local),
                                reserved, foreign_owner);
                        }

                        return false;
                    }

                    const bool required = output.name == required_port;
                    // Choose a typed driver departure without committing projected occupancy on failure.
                    // Called by routeOutTry() for required and optional mapped outputs.
                    const auto use_full_takeoff = [&]
                    {
                        BackwardTakeoffChoice selected;
                        bool selected_path = false;
                        CBState state = states.contains(route_tile)
                                            ? states[route_tile] : initial_state(route_tile);
                        const NodeMask reserved_joints = fpga::packedInputJointReservations(*route_tile);
                        const bool found = visitTakeoff(TakeoffMappedPath{
                            *route_tile, local,
                            [&](const LocalSearchNode &node)
                            {
                                switch (node.type)
                                {
                                case CB_NODE_LOCAL:
                                    return !state.local_busy.nodes.testBit(node.node) &&
                                           !route_tile->isPinNodeLeased(node.node) &&
                                           !inputLocalReserved(*route_tile, node.node) &&
                                           !reserved_locals[route_tile].testBit(node.node);
                                case CB_NODE_JOINT:
                                    return !state.joint_busy.nodes.testBit(node.node) &&
                                           !reserved_joints.testBit(node.node);
                                case CB_NODE_SRC:
                                    return !state.src_busy.nodes.testBit(node.node);
                                default:
                                    return false;
                                }
                            },
                            [&](const LocalNodePath &path)
                            {
                                const int src = path.node.node;
                                if ((required && src != required_src) ||
                                    route_tile->cb_type->dst_by_src.get(src).empty() ||
                                    (!required && pnr::TraceRouteForward::isDeadend(
                                        *route_tile, src, output.target)))
                                    return SearchStep::expand;

                                if (required)
                                {
                                    selected = BackwardTakeoffChoice{local};
                                    if (const auto compact = RouteEndpoints::compactEndpointPath(path))
                                    {
                                        selected.joint = compact->joint;
                                        selected.joint2 = compact->joint2;
                                    }

                                    else
                                        RouteEndpoints::appendLocalEndpointEdges(path,
                                            LocalSearchDirection::output, selected.local_edges);
                                }

                                for (auto *step = &path; step->parent; step = step->parent)
                                    RouteEndpoints::terminalMask(state, step->node.type).setBit(step->node.node);
                                selected_path = true;
                                return SearchStep::done;
                            }});
                        if (!found || !selected_path)
                            return false;
                        if (required)
                        {
                            takeoff = std::move(selected);
                            required_topology_candidate = true;
                            required_selected = true;
                        }
                        states[route_tile] = state;
                        reserved_locals[route_tile].setBit(local);
                        return true;
                    };
                    if (required && !allow_busy_takeoff)
                    {
                        const bool found = use_full_takeoff();
                        if (!found)
                            required_topology_candidate |=
                                findLocalPinPath(*route_tile->cb_type, LocalSearchDirection::output,
                                            local, required_src).has_value();
                        return found;
                    }

                    NodeMask excluded_srcs;
                    if (!required)
                        route_tile->cb.src_deadend.nodes.for_each_set_bit([&](int src)
                        {
                            if (TraceRouteForward::isDeadend(*route_tile, src, output.target))
                                excluded_srcs.setBit(src);
                            return false;
                        });
                    // Test one proposed output path against this placement and the other accepted outputs.
                    // Called by visitTakeoff() while the driver position is being checked.
                    const bool compact = pnr::visitTakeoff(pnr::TakeoffSources{
                        {route_tile, CB_NODE_LOCAL, local},
                        output.target - route_tile->coord, excluded_srcs, required ? required_src : -1,
                        [&] { return routeStageSearchCancelled(); }, [&](int src, LocalPath path)
                    {
                        if (route_tile->cb_type->dst_by_src.get(src).empty())
                        {
                            if (debug_takeoff)
                            {
                                PNR_LOG1(
                                    "ROUT",
                                    "routeOutTry src reject: coord=({},{}) "
                                    "local={} "
                                    "src={} name='{}', reason=no_dst_by_src",
                                    route_tile->coord.x, route_tile->coord.y,
                                    local, src,
                                    debug_node_name(*route_tile->cb_type,
                                                    fpga::CB_NODE_SRC, src));
                            }

                            return TakeoffDecision::skip;
                        }

                        const int joint = path.joint;
                        const int joint2 = path.joint2;
                        if (required)
                        {
                            required_topology_candidate = true;
                        }

                        CBState trial = states.contains(route_tile)
                                            ? states[route_tile]
                                            : initial_state(route_tile);
                        if (allow_busy_takeoff && required)
                        {
                            trial.src_busy.nodes.clearBit(src);
                            if (joint >= 0)
                                trial.joint_busy.nodes.clearBit(joint);
                            if (joint2 >= 0)
                                trial.joint_busy.nodes.clearBit(joint2);
                        }

                        if (!leaseLocalOutput(trial, src, path))
                        {
                            if (debug_takeoff)
                            {
                                PNR_LOG1("ROUT",
                                         "routeOutTry src reject: "
                                         "coord=({},{}) local={} "
                                         "src={} name='{}', joint={}/{} "
                                         "leased(local={},src={},"
                                         "joint={},joint2={})",
                                         route_tile->coord.x,
                                         route_tile->coord.y, local, src,
                                         debug_node_name(*route_tile->cb_type,
                                                         fpga::CB_NODE_SRC,
                                                         src),
                                         joint, joint2,
                                         trial.local_busy.nodes.testBit(local),
                                         trial.src_busy.nodes.testBit(src),
                                         joint >= 0 &&
                                             trial.joint_busy.nodes.testBit(joint),
                                         joint2 >= 0 &&
                                             trial.joint_busy.nodes.testBit(joint2));
                            }

                            return TakeoffDecision::skip;
                        }

                        states[route_tile] = trial;
                        reserved_locals[route_tile].setBit(local);
                        if (required)
                        {
                            takeoff =
                                BackwardTakeoffChoice{local, joint, joint2};
                            required_selected = true;
                        }

                        return TakeoffDecision::accept;
                    }});
                    return compact || (!required && use_full_takeoff());
                });
            if (selected)
            {
                break;
            }

        }

        if (!selected)
        {
            if (output.name == required_port && !required_topology_candidate)
            {
                // The reverse frontier reached a SRC that this placement cannot
                // drive. It is not a placement attempt and must not consume the
                // bounded probe window before a structurally compatible SRC is
                // examined.
                takeoff.counts_toward_probe_limit = false;
            }

            restore();
            return fail("output port '" + output.name +
                        "' has no simultaneously free takeoff");
        }

    }

    restore();
    return required_selected || fail("required output did not select takeoff");
}

// Complete one retained Generic prefix by routing backward from its sink to the newest reachable numeric anchor; no placement is changed here.
// No in-tree callers.
RouteDesign::MovingSourceAnchorResult
RouteDesign::tryCompleteMovingSourcePrefix(RouteTask &task, rtl::Inst &source,
                                           size_t max_expansions,
                                           fpga::NetRouteRef *missed_prefix,
                                           size_t *expanded)
{
    if (missed_prefix)
    {
        *missed_prefix = {};
    }

    if (expanded)
    {
        *expanded = 0;
    }

    if (!task.net || !task.to || !task.to->tile.peer || !source.tile.peer)
    {
        return MovingSourceAnchorResult::NoPrefix;
    }

    std::vector<Wire> *existing_route =
        findBoundRoute(task.net, task.from, task.to, task.from_port,
                       task.to_port, task.net_name);
    const bool had_incomplete_prefix = pnr::movingSourceUsesBackwardAnchor(
        existing_route && !existing_route->empty(),
        existing_route && routeIsComplete(*existing_route));
    if (!had_incomplete_prefix)
    {
        return MovingSourceAnchorResult::NoPrefix;
    }

    size_t existing_binding_index = std::numeric_limits<size_t>::max();
    for (size_t index = task.net->routes.size(); index > 0; --index)
    {
        if (fpga::routeBindingStorage(task.net->routes[index - 1]) == existing_route)
        {
            existing_binding_index = index - 1;
            break;
        }

    }

    if (existing_binding_index == std::numeric_limits<size_t>::max())
    {
        return MovingSourceAnchorResult::NoPrefix;
    }

    if (missed_prefix)
    {
        *missed_prefix = {task.net, existing_binding_index};
    }

    // Reverse route order makes the latest retained anchor the first anchor.
    RouteAnchorOffsets prefix_anchors;
    Tile *latest_anchor = nullptr;
    for (size_t index = existing_route->size(); index > 0; --index)
    {
        const Wire &fragment = (*existing_route)[index - 1];


        const int dst = fpga::routeAnchorDst(fragment);
        Tile *anchor = dst >= 0 ? fpga->getTile(fragment.to.x, fragment.to.y)
                                : nullptr;
        if (!anchor || !anchor->cb_type ||
            (fragment.anchor_unrouted && anchor->cb.dst_busy.nodes.testBit(dst)))
            continue;
        prefix_anchors.try_emplace(std::pair{anchor, dst}, index);
        if (!latest_anchor)
            latest_anchor = anchor;

    }

    if (prefix_anchors.empty())
    {
        return MovingSourceAnchorResult::Missed;
    }

    int anchor_distance =
        routeDistance(latest_anchor->coord, task.to->tile->coord);
    int source_distance =
        routeDistance(source.tile->coord, task.to->tile->coord);
    int anchor_radius =
        std::max(12, std::max(anchor_distance, source_distance) + 12);
    for (Tile *target_tile :
         routeTileCandidates(*task.to, task.to_port, false,
                             &latest_anchor->coord))
    {
        if (!target_tile)
        {
            continue;
        }

        NodeMask pin_nodes =
            routeTileInputNodes(*target_tile, *task.to, task.to_port);
        auto backward_index =
            backwardResolveIndex(task.to->tile->coord, anchor_radius);
        BackwardTakeoffRoute suffix = visitLanding({*target_tile, pin_nodes},
            prefix_anchors,
            {.max_depth = pnr::movingSourceSearchDepth(), .radius = anchor_radius, .index = &backward_index,
                .cancel = [&]() { return routeStageSearchCancelled(); },
                .max_expansions = max_expansions});
        if (expanded)
        {
            *expanded += suffix.expanded;
        }

        if (!suffix.success && suffix.failure_tile)
        {
            recordRouteTaskFailure(task, suffix.failure_tile->coord,
                                   fpga::CB_NODE_DST, suffix.failure_dst);
            rememberFailureVisualizationPath(task, suffix.diagnostic_fragments);
        }

        if (!suffix.success || !suffix.completed_from_anchor)
        {
            continue;
        }

        if (!suffix.fragments.empty() &&
            suffix.fragments.back().type == Wire::WIRE_TILE_PIN)
        {
            fillTilePinEndpoint(suffix.fragments.back(), *task.to,
                                   task.to_port, fpga::TILE_PIN_INPUT);
        }

        if (!commitPreparedRoute(suffix.fragments))
        {
            continue;
        }

        if (suffix.anchor_id == 0 ||
            suffix.anchor_id > existing_route->size() ||
            (suffix.anchor_id < existing_route->size() &&
             !fpga::truncateNetRoute(*task.net, existing_binding_index,
                                     suffix.anchor_id)))
        {
            fpga::releaseRouteLeases(suffix.fragments);
            continue;
        }

        if (!existing_route->empty() && !suffix.fragments.empty())
            fpga::leaseRebuiltArrival(existing_route->back(), suffix.fragments.front());
        existing_route->insert(existing_route->end(), suffix.fragments.begin(),
                               suffix.fragments.end());
        fpga::registerNetRouteTiles(*task.net, *existing_route,
                                    existing_binding_index);
        moving_source_probe_offsets.erase(movingClusterKey(&source));
        route_changed = true;
        route_progress = true;
        PNR_LOG1(
            "ROUT",
            "routeDesign source partial trunk completed in place: net='{}', "
            "anchor=({},{})/{}, suffix_fragments={}, reverse_expanded={}, "
            "anchor_candidates={}",
            task.net_name, suffix.source_tile->coord.x,
            suffix.source_tile->coord.y, suffix.fragments.front().local,
            suffix.fragments.size(), suffix.expanded, suffix.anchor_candidates);
        return MovingSourceAnchorResult::Completed;
    }

    return MovingSourceAnchorResult::Missed;
}

// Reconstruct moved inputs from physical bindings and the remaining logical connections.
// Called by sinkMoving(), moveUnfinishedTrunk(), driverMoving() and the Moving and PnR regressions.
std::vector<RouteDesign::RouteTask>
RouteDesign::movingInputTasks(rtl::Inst &inst, rtl::Net *physical_net)
{
    std::vector<RouteTask> inputs;
    // Generated endpoints can have a physical binding without a logical Conn.
    // Keep its route name so recursive completion updates the existing binding.
    for (rtl::Net *net : incidentRouteNets({&inst}, physical_net))
    {
        if (!net || (net->route_protected && !net->distributed_source))
            continue;
        for (const auto &binding : net->routes)
        {
            if (binding.to != &inst || !binding.from ||
                binding.from->pnr_pending ||
                netEndpointIsVoid(*net, &inst, binding.to_port))
                continue;
            RouteTask input{
                binding.from,      &inst,           net,
                binding.from_port, binding.to_port, binding.route_name};
            canonicalizeRouteTaskSource(input);
            input.fanout =
                !net->distributed_source &&
                sourceTreeHasCompleteExit(*input.from, input.from_port);
            appendUniqueRouteTask(inputs, input);
        }

    }

    for (auto &conn : inst.conns)
    {
        if (!conn.port_ref.peer || conn.port_ref->type != rtl::Port::PORT_IN ||
            conn.port_ref->is_global ||
            (tech && inst.cell_ref.peer &&
             tech->check_clocked(inst.cell_ref->type, conn.port_ref->name)))
            continue;
        auto *driver = conn.follow();
        if (!driver || !driver->inst_ref.peer || !driver->port_ref.peer ||
            driver->inst_ref->pnr_pending)
            continue;
        // RouteVCC owns the physical distributed task; the literal alias is not
        // a second input from the unplaced top-level Conn.
        if (driver->port_ref->is_global)
            continue;
        auto *net = findNetByDesignator(inst, conn.port_ref->designator);
        if (!net || net->designatorIsVoid(conn.port_ref->designator))
            continue;
        RouteTask input{driver->inst_ref.peer,
                        &inst,
                        net,
                        driver->port_ref->makeName(),
                        conn.port_ref->makeName(),
                        conn.makeNetName(nullptr, FULL_NAME_LIMIT)};
        canonicalizeRouteTaskSource(input);
        // A generated source chain can extend past the output that owns the
        // route. Keep that binding when the logical connection resolves to
        // the same driver pin, or Moving will ask for the occupied input twice.
        // Match one sink port to its existing binding across generated source adapters.
        // Called by movingInputTasks() when reading a logical input.
        const auto bound = std::ranges::find_if(inputs, [&](const RouteTask &candidate)
        {
            return candidate.to_port == input.to_port &&
                   samePhysicalSource(candidate.from, candidate.from_port, input.from, input.from_port);
        });
        if (bound != inputs.end())
        {
            if (bound->net != net && routeTaskDebugMatches(input))
                PNR_LOG1("ROUT", "Moving input uses physical binding: connection='{}', "
                         "physical_net='{}', logical_net='{}'",
                         input.net_name, bound->net->name, net->name);
            continue;
        }
        input.fanout = !net->distributed_source &&
                       sourceTreeHasCompleteExit(*input.from, input.from_port);
        appendUniqueRouteTask(inputs, input);
    }

    return inputs;
}

// Capture the failed input's terminal owners and test free reachability.
// Called by RouteDesign::moveInputSources().
static void auditMovingInputFailure(RouteDesign &router,
                                    const RouteDesign::RouteTask &input)
{
    if (!routeDebugMatches("SCALEPNR_AUDIT_MOVING_INPUT", input.net_name) ||
        !input.net || !input.from || !input.to)
        return;

    std::ofstream out(failureArtifactDirectory() / "moving_input_failure.txt",
                      std::ios::app);
    if (!out)
        return;
    out << "MOVING_INPUT_FAILURE net=" << std::quoted(input.net_name) << '\n';
    dumpRouteTileCandidates(out, input.from, input.from_port, true);
    dumpRouteTileCandidates(out, input.to, input.to_port, false);
    const rtl::NetRouteBinding endpoints{
        .from = input.from, .to = input.to,
        .from_port = input.from_port, .to_port = input.to_port,
        .route_name = input.net_name};
    std::vector<rtl::Net *> design_nets;
    if (router.tech)
        for (auto &module : router.tech->design.modules)
            for (auto &net : module.nets)
                design_nets.push_back(&net);
    const auto drivers = routeTileCandidates(*input.from, input.from_port, true);
    for (auto *target : routeTileCandidates(*input.to, input.to_port, false))
    {
        if (!target || !target->cb_type)
            continue;
        const auto pins = routeTileInputNodes(*target, *input.to, input.to_port);
        auto index = router.backwardResolveIndex(target->coord,
                                                  fpga::ROUTE_DIAGNOSTIC_RADIUS);
        dumpBackwardTerminalReport(*target, pins, index, fpga::ROUTE_DIAGNOSTIC_RADIUS,
                                   design_nets, out, fpga::packedInputJointReservations(
                                       *target, input.to, input.to_port));
        out.flush();
        pins.for_each_set_bit([&](int pin)
        {
            Wire sink;
            sink.type = Wire::WIRE_TILE_PIN;
            sink.from = target->coord;
            sink.local = pin;
            for (auto *driver : drivers)
            {
                if (!driver || !driver->cb_type)
                    continue;
                routeTileEndpointNodes(*driver, *input.from, input.from_port,
                                       true).for_each_set_bit([&](int local)
                {
                    Wire source;
                    source.type = Wire::WIRE_TILE_PIN;
                    source.from = driver->coord;
                    source.local = local;
                    fpga::auditUnroutedReachability(*input.net, endpoints,
                                                  source, sink, out);
                    return false;
                });
            }

            return false;
        });
    }

}

// Finish the requested inputs and report failure after an exhausted published move.
// Called in 7.7_nested_trunk_displaced_fanout.cpp,
// 8.2_moving_source_fix_inputs.cpp, 8.7_moving_trunks_bounds_fixed_forward_probe.cpp,
// moving_input_peer_scope.cpp, moving_numeric_input_anchor.cpp and moving_test.cpp.
bool RouteDesign::moveInputSources(std::vector<RouteTask> &inputs, std::string *reason)
{
    MovingConnectionFailure failure;
    const bool completed = moveInputSources(inputs, reason, failure);
    if (!completed && failure.published_move && !route_stage_failed &&
        !route_stage_deadline_expired && !route_stage_watchdog_expired)
    {
        if (reason)
            *reason = failure.reason;
        if (failure.task)
            failRouting(&*failure.task, failure.reason);
    }
    return completed;
}


// Reconnect an incident route at the placed endpoints for callers outside the placement passes.
// Called by rerouteMovedOutputs() after a failed sink move and by the placed input regressions.
bool RouteDesign::reconnectPlacedConnection(RouteTask &task, MovingForwardProbe probe)
{
    return reconnectPlacedConnection(task, probe, nullptr, nullptr);
}

// Reconnect a placed route with one replacement allowance for its candidate paths.
// Called by moveInputSources(), rerouteMovedOutputs() and reconnectPlacedConnection().
bool RouteDesign::reconnectPlacedConnection(RouteTask &task, MovingForwardProbe probe,
                                            MovingConnectionFailure *placement_failure, bool *needs_child_moves)
{
    if (routeStageSearchCancelled())
        return false;
    canonicalizeRouteTaskSource(task);
    if (task.from && task.fanout)
        task.fanout = sourceTreeHasCompleteExit(*task.from, task.from_port);

    const bool previous_complete_only = complete_routes_only;
    const on_return restore([&]
    {
        complete_routes_only = previous_complete_only;
    });
    // After a failed sink move, all branches of the placed retry share one
    // allowance. Otherwise each occupied path can spend a full replacement search.
    const size_t replacement_states = probe == MovingForwardProbe::normal ? moving_trace_budget
        : probe == MovingForwardProbe::displaced_output_trunk ? 2 * moving_trace_budget
        : 2 * full_search_states_per_hop;
    const RouteReplacementBudget replacement_budget(replacement_states);
    complete_routes_only = true;
    return routeNetTask(task, 0, probe, placement_failure, needs_child_moves) && routeTaskIsComplete(task);
}

static constexpr size_t large_fanout = moving_trace_budget / full_search_states_per_hop;

// Check whether moving this cell could displace many downstream connections.
// Called by moveInputSources(), rerouteMovedOutputs(), routeWithDriverMoving() and driverMoving().
// Each output has a distinct logical sink list, independent of the Crossbar masks.
static bool drivesAtLeast(rtl::Inst *cell, size_t minimum)
{
    return cell && std::ranges::any_of(cell->conns, [minimum](rtl::Conn &port)
    {
        return port.port_ref.peer && port.port_ref->type == rtl::Port::PORT_OUT &&
               !port.port_ref->is_global && !port.peer &&
               rtl::Conn::getSinks(port).size() >= minimum;
    });
}

// Reconnect inputs at the placed endpoints, allowing upstream relocation only in the second placement pass.
// Called by moveInputSources(), moveSinkAndReconnect(), routeWithDriverMoving() and finishUnfinishedMovedConnections().
bool RouteDesign::moveInputSources(std::vector<RouteTask> &inputs,
                                   std::string *reason, MovingConnectionFailure &failure,
                                   bool newly_placed, std::span<const RouteTask> displaced_outputs,
                                   bool *needs_child_moves)
{
    if (const auto invalid = movingInputEndpointFailure(inputs);
        !invalid.empty())
    {
        if (reason)
            *reason = invalid;
        return false;
    }

    // Completing one input by evicting another cannot complete this relocation.
    // Unrelated transit owners remain eligible under the existing cut policy.
    InputRouteProtection protection(*this, inputs);
    if (!routeConstantTasksImmediately(inputs, reason))
        return false;
    // A driver already in this recursion cannot move to rescue this placement.
    // Try inputs from these drivers first, preserving relative order within each group.
    if (newly_placed && inputs.size() > 1)
        std::stable_partition(inputs.begin(), inputs.end(), [&](const RouteTask &input)
        {
            return moving_input_cells.contains(movingSourcePlacementOwner(input.from));
        });
    MovingInputLandings landings(*this, displaced_outputs);
    if (newly_placed && !landings.allocate(inputs))
    {
        if (reason)
            *reason = "the new placement could not lease Landing for all of its inputs";
        return false;
    }
    // An output back to a held sink cannot be rescued by moving that sink.
    // Keep the new input leases while testing it, before displacing other drivers.
    // The caller still checks all outputs after the input recursion returns.
    if (newly_placed && !inputs.empty() && !displaced_outputs.empty())
    {
        std::vector<RouteTask> held_outputs;
        for (const auto &output : displaced_outputs)
            if (movingOutputSinkHeld(*this, output, movingPlacementTarget(output.to)) &&
                !routeTaskIsComplete(output))
                held_outputs.push_back(output);
        if (!held_outputs.empty() && !rerouteMovedOutputs(held_outputs, reason, failure, needs_child_moves, false))
            return false;
    }
    for (size_t index = 0; index < inputs.size();)
    {
        auto &input = inputs[index];
        canonicalizeRouteTaskSource(input);
        // Recursive endpoint legalization may introduce a new physical source.
        protection.protect(input.from, input.from_port);
        if (routeTaskIsComplete(input))
        {
            landings.handoff(input);
            landings.reclaimShared();
            ++index;
            continue;
        }

        // Preserve the deepest unfinished input for the enclosing Moving attempt.
        // Called on cancellation of placed Repair and after unsuccessful source relocation.
        const auto fail_input = [&](std::string_view detail,
                                    MovingConnectionFailure nested = {})
        {
            std::string input_reason = std::format(
                "recursive input '{}' ({}/{} -> {}/{}): {}", input.net_name,
                instNameForDump(input.from), input.from_port,
                instNameForDump(input.to), input.to_port, detail);
            if (!nested.task)
            {
                nested.task = RouteTask{
                    .from = input.from, .to = input.to, .net = input.net,
                    .from_port = input.from_port, .to_port = input.to_port,
                    .net_name = input.net_name, .fanout = input.fanout,
                    .failure_coord = input.failure_coord,
                    .failure_sequence = input.failure_sequence,
                    .failure_node_type = input.failure_node_type,
                    .failure_node = input.failure_node};
                nested.reason = input_reason;
            }
            nested.published_move |= failure.published_move;
            failure = std::move(nested);
            if (reason)
                *reason = std::move(input_reason);
            return false;
        };

        ActiveRouteRequest repair(*this, input, true);
        if (routeStageSearchCancelled())
        {
            repair.finish(false);
            return fail_input("routing cancelled before reconnecting fixed placements");
        }

        const auto probe = moving_input_cells.contains(movingSourcePlacementOwner(input.from))
            ? MovingForwardProbe::protected_endpoint
            : MovingForwardProbe::before_endpoint_relocation;
        landings.handoff(input);
        // Try Landing at the existing driver before rejecting a position or moving a neighbor.
        // Called by moveInputSources() when normal reconnection at the placed endpoints fails.
        const auto probe_placed_input = [&]
        {
            if (!newly_placed || !route_preemption_enabled || probe == MovingForwardProbe::protected_endpoint ||
                !input.from || !input.to || !input.from->tile.peer || !input.to->tile.peer ||
                routeStageSearchCancelled())
                return false;
            const auto *prefix = input.net ? findBoundRoute(input.net, input.from, input.to, input.from_port,
                                                           input.to_port, input.net_name) : nullptr;
            const bool retained = prefix && !prefix->empty();
            // With neighbors held, the caller cannot enter routeWithDriverMoving()
            // to try a retained prefix or an existing output at its current site.
            if (needs_child_moves && (retained || sourceTreeHasCompleteExit(*input.from, input.from_port)))
                return probePlacedDriverLanding(*this, input, nullptr, DriverPlacementSearch::current_site_probe) &&
                       routeTaskIsComplete(input);
            if (retained || input.fanout ||
                !withinSearchWindow(input.from->tile->coord, input.to->tile->coord,
                                    2 * fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
                return false;
            const RouteReplacementBudget replacements(moving_trace_budget, RouteReplacementBudget::Limit::cap);
            return probePlacedDriverLanding(*this, input, nullptr, DriverPlacementSearch::displaced_output_probe) &&
                   routeTaskIsComplete(input);
        };
        const bool placed = reuseMovedConnection(input) ||
                            reconnectPlacedConnection(input, probe, &failure, needs_child_moves);
        if (!placed && failure.task)
        {
            repair.finish(false);
            if (reason)
                *reason = failure.reason;
            return false;
        }
        if (placed || probe_placed_input())
        {
            if (!repair.finish(true))
                return false;
            landings.reclaimShared();
            index = 0;
            continue;
        }

        if (routeStageSearchCancelled())
        {
            repair.finish(false);
            return fail_input("routing cancelled while reconnecting fixed placements");
        }

        if (needs_child_moves)
        {
            *needs_child_moves = true;
            repair.finish(false);
            return fail_input("placed reconnection failed with neighboring cells held");
        }

        MovingConnectionFailure nested_failure;
        std::string relocation_reason;
        logRouteTaskDecision("moving.input.source.begin", input);
        const bool complete = repair.finish(
            routeWithDriverMoving(input, nullptr, &relocation_reason, nullptr, nullptr, nullptr,
                         &nested_failure));
        if (!complete)
        {
            auditMovingInputFailure(*this, input);
            return fail_input(relocation_reason.empty() ? "relocation failed" : relocation_reason,
                              std::move(nested_failure));
        }

        landings.reclaimShared();
        // A nested move may invalidate an earlier input. Finish it
        // synchronously instead of relying on an outer queue whose completed
        // copy may be retired.
        index = 0;
    }

    return true;
}

// Reconnect displaced outputs at placed endpoints before considering downstream relocation.
// Called by both Moving placement completions, moveInputSources(), finishUnfinishedMovedConnections(), routeNetTask(), movePreemptedEndpoints() and placed output regressions.
bool RouteDesign::rerouteMovedOutputs(std::span<RouteTask> outputs, std::string *reason,
                                      MovingConnectionFailure &failure, bool *needs_child_moves,
                                      bool prioritize_large_sinks)
{
    // Rank the remaining placed sinks by distance from their common driver.
    // Used by the in-place output scan before it can relocate a sink.
    const auto placed_distance = [](const RouteTask &output)
    {
        if (!output.from || !output.to || !output.from->tile.peer || !output.to->tile.peer)
            return std::numeric_limits<int>::max();
        return routeDistance(output.from->tile->coord, output.to->tile->coord);
    };
    if (outputs.size() > 1)
    {
        const auto &first = outputs.front();
        const bool one_driver = first.from && std::ranges::all_of(outputs, [&](const RouteTask &output)
        {
            return samePhysicalSource(first.from, first.from_port, output.from, output.from_port);
        });
        if (one_driver && !sourceTreeHasCompleteExit(*first.from, first.from_port))
        {
            std::ranges::stable_sort(outputs, std::ranges::less{}, placed_distance);
            // Test expensive sinks while a failed connection can still change this site.
            // A recursive move of an earlier sibling would commit us to this placement.
            // Prefer a sink that drives a large tree while preserving distance order within both groups.
            // Called by rerouteMovedOutputs() for a small set of displaced outputs with no surviving trunk.
            if (prioritize_large_sinks && outputs.size() < large_fanout)
                std::stable_partition(outputs.begin(), outputs.end(), [](const RouteTask &output)
                {
                    return drivesAtLeast(output.to, large_fanout);
                });
            // With no nearby sink, a short trunk can leave the next sink without a branch
            // inside its overshoot bounds. Start a large tree near its loads, then
            // keep the distance order for the remaining outputs and for ties.
            if (outputs.size() >= large_fanout &&
                placed_distance(outputs.back()) != std::numeric_limits<int>::max() &&
                std::ranges::none_of(outputs, [&](const auto &output)
                {
                    return withinSearchWindow(output.from->tile->coord, output.to->tile->coord,
                                              fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
                }))
            {
                int64_t x = 0, y = 0;
                for (const auto &output : outputs)
                {
                    x += output.to->tile->coord.x;
                    y += output.to->tile->coord.y;
                }
                const auto count = static_cast<int64_t>(outputs.size());
                const Coord center{static_cast<int>(x / count), static_cast<int>(y / count)};
                const auto central = std::ranges::min_element(outputs, std::ranges::less{}, [&](const auto &output)
                {
                    return routeDistance(output.to->tile->coord, center);
                });
                std::rotate(outputs.begin(), central, central + 1);
            }
        }
    }

    for (size_t index = 0; index < outputs.size();)
    {
        auto &output = outputs[index];
        canonicalizeRouteTaskSource(output);
        if (routeTaskIsComplete(output))
        {
            ++index;
            continue;
        }
        if (output.from && output.net && !output.net->distributed_source)
            output.fanout = sourceTreeHasCompleteExit(*output.from, output.from_port);

        // Preserve the physical output that stopped its enclosing relocation.
        // Called before Repair, after cancelled Repair, and after a failed sink move.
        const auto fail_output = [&](std::string_view detail)
        {
            failure.task = output;
            failure.reason = std::format("recursive output '{}' ({} -> {}): {}",
                output.net_name, instNameForDump(output.from), instNameForDump(output.to), detail);
            failure.published_move = true;
            if (reason)
                *reason = failure.reason;
            return false;
        };

        if (routeStageSearchCancelled())
            return fail_output("routing cancelled before reconnecting fixed placements");
        if (reuseMovedConnection(output))
        {
            ++index;
            continue;
        }
        auto *sink = movingPlacementTarget(output.to);
        const bool protected_sink = movingOutputSinkHeld(*this, output, sink);
        const bool can_move_sink = sink && sink->tile.peer &&
            (!sink->outline.fixed || sink->pnr_completed || sink->pnr_reopened) &&
            !protected_sink && !isIoBuffer(*sink, Tech::current().buffers_ports);
        auto probe = MovingForwardProbe::normal;
        if (protected_sink)
            probe = MovingForwardProbe::protected_endpoint;
        else if (can_move_sink)
        {
            // A displaced trunk needs the occupied Takeoff search before its sink moves.
            // Keep the Forward limit even when there is no retained branch to try.
            probe = route_preemption_enabled && !output.fanout
                ? MovingForwardProbe::displaced_output_trunk
                : MovingForwardProbe::before_endpoint_relocation;
        }
        const MovingInputLandings::HeldInputHandoff handoff(*this, output, protected_sink);
        if (reconnectPlacedConnection(output, probe, &failure, needs_child_moves))
        {
            ++index;
            continue;
        }

        if (failure.task)
        {
            if (reason)
                *reason = failure.reason;
            return false;
        }
        if (routeStageSearchCancelled())
            return fail_output("routing cancelled while reconnecting fixed placements");
        if (protected_sink)
        {
            // The enclosing request needs this sink to stay in place. Prove
            // both endpoint jumps from Landing before rejecting the move.
            if (route_preemption_enabled && routeWithDriverMoving(
                    output, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                    /*fixed_endpoints=*/true) && routeTaskIsComplete(output))
            {
                PNR_LOG1("ROUT", "Moving held output routed backward: net='{}'", output.net_name);
                ++index;
                continue;
            }
            if (routeStageSearchCancelled())
                return fail_output("routing cancelled during backward proof at the held sink");
            return fail_output("placed reconnection failed with the sink held by an enclosing move");
        }
        if (can_move_sink && route_preemption_enabled)
        {
            // Find a completed displaced branch of this physical output.
            // Called before the bounded backward probe in rerouteMovedOutputs().
            // Each earlier binding holds its own source and completion state.
            const bool sibling_reconnected = std::ranges::any_of(outputs.first(index),
                [&](const RouteTask &sibling)
            {
                return samePhysicalSource(sibling.from, sibling.from_port, output.from, output.from_port) &&
                       routeTaskIsComplete(sibling);
            });
            // Trace back from Landing before moving this sink. Once the
            // same output has rebuilt a sibling, leave occupied Takeoffs for
            // the normal Fanout and Moving searches.
            const RouteReplacementBudget replacement_budget(moving_trace_budget, RouteReplacementBudget::Limit::cap);
            const auto search = sibling_reconnected ? DriverPlacementSearch::displaced_fanout_after_sibling
                                                    : DriverPlacementSearch::displaced_output_probe;
            if (probePlacedDriverLanding(*this, output, nullptr, search) &&
                routeTaskIsComplete(output))
            {
                ++index;
                continue;
            }
            if (routeStageSearchCancelled())
                return fail_output("routing cancelled during backward search with fixed endpoints");
        }
        if (needs_child_moves)
        {
            // This pass holds the output sink in place. Use the held endpoint
            // allowance for its last Fanout attempt so the enclosing move can
            // still try another placement or reconnect with its neighbors free.
            if (probe == MovingForwardProbe::before_endpoint_relocation && route_preemption_enabled &&
                reconnectPlacedConnection(output, MovingForwardProbe::protected_endpoint,
                                          &failure, needs_child_moves))
            {
                ++index;
                continue;
            }
            if (failure.task)
            {
                if (reason)
                    *reason = failure.reason;
                return false;
            }
            *needs_child_moves |= can_move_sink && !routeStageSearchCancelled();
            return fail_output("placed reconnection failed with neighboring cells held");
        }
        std::string relocation_reason;
        MovingConnectionFailure downstream_failure;
        logRouteTaskDecision("moving.output.sink.begin", output);
        if (routeWithSinkMoving(output, nullptr, &relocation_reason, false, &downstream_failure) &&
            routeTaskIsComplete(output))
        {
            // A sink move can invalidate an earlier sibling on this same driver.
            index = 0;
            continue;
        }

        if (downstream_failure.published_move)
        {
            failure = std::move(downstream_failure);
            if (!failure.task)
                return fail_output(relocation_reason.empty() ? "downstream relocation failed" : relocation_reason);
            if (reason)
                *reason = failure.reason;
            return false;
        }

        if (probe == MovingForwardProbe::before_endpoint_relocation &&
            route_preemption_enabled && !routeStageSearchCancelled())
        {
            logRouteTaskDecision("moving.output.placed_recovery", output);
            if (reconnectPlacedConnection(output, MovingForwardProbe::normal))
            {
                index = 0;
                continue;
            }
        }

        return fail_output(relocation_reason.empty() ? "relocation failed" : relocation_reason);
    }

    return true;
}

namespace pnr::route_detail
{
// Trace from Landing to a placed driver under the requested fixed-position search policy.
// Called by visitMovingConnectionImpl(), RouteDesign::moveInputSources() and RouteDesign::rerouteMovedOutputs().
static bool probePlacedDriverLanding(RouteDesign &router, RouteDesign::RouteTask &task,
                                      size_t *occupied_only_work, RouteDesign::DriverPlacementSearch search)
{
    RouteDesign::ActiveRouteRequest request(router, task, true);
    RouteDesign::MovedRouteConnections connections;
    std::vector<Wire> last_placement_trace;
    const bool routed = router.driverMoving(task, nullptr, nullptr, nullptr, nullptr,
        connections, false, search, last_placement_trace, occupied_only_work);
    return request.finish(routed);
}
}

// Prove a free local trunk and leave enough resources for the packing candidate's Const inputs.
// Called by RouteDesign::driverMoving().
static std::vector<Wire> groundLocalTrunk(Tile &crossbar, Tile &resource,
    const RouteDesign::RouteTask &task, int driver_pos, const NodeMask &pins,
    const NodeMask &reserved_joints, std::span<const fpga::ElementPackingChoice> placements);

// Route an unfinished trunk with Moving enabled and finish its displaced routes.
// Called by RouteDesign::moveUnfinishedDestinationImpl(),
// RouteDesign::routeMovingConnections() and RouteDesign::routeTaskOrFail(), with calls in
// 1.1_start_from_local_also_preemption.cpp, 1.3_trace_backward_moving_source.cpp, 1.4_trace_docking_5x5.cpp,
// 4.2_docking_driver_preemption.cpp, 4.3_docking_driver_io.cpp, 8.1_moving_source_find_place_preemption.cpp,
// 8.2_moving_source_fix_inputs.cpp, 8.3_moving_trunks_move_landing_preemption.cpp, 8.8_nested_trunk_allows_parent_retry.cpp,
// 9.1_const_repair_during_preemption.cpp, destination_triangle.cpp, moving_fixed_cells.cpp, moving_test.cpp,
// recursive_moving.cpp, source_candidate_inputs.cpp, source_exhausted_retry.cpp,
// source_input_branch_preemption.cpp, source_input_frontier.cpp, source_input_path_reuse.cpp,
// source_input_preemption.cpp, source_input_preflight.cpp, source_local_input.cpp, source_local_output.cpp,
// source_shared_terminal.cpp and src/tests/pnr/pnr.cpp.
bool RouteDesign::moveUnfinishedTrunk(
    RouteTask &task, std::vector<RouteTask> *moved_tasks,
    std::string *fail_reason, size_t *released_prefixes, bool *source_moved,
    bool *candidate_retryable)
{
    return routeWithDriverMoving(task, moved_tasks, fail_reason, released_prefixes, source_moved,
                        candidate_retryable);
}

// Include incident inputs and affected outputs while retaining untouched queued Fanouts.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving() and RouteDesign::routeWithDriverMoving().
// Each queue entry has independent endpoint placement, stage and route storage.
void RouteDesign::collectMovedConnections(std::span<rtl::Inst *const> cluster,
                                         const RouteTask &trigger,
                                         MovedRouteConnections &connections)
{
    const auto moved = [&](rtl::Inst *inst)
    {
        return std::ranges::find(cluster, inst) != cluster.end();
    };
    for (const auto *tasks : {&route_todo, &fanout_route_todo, &moving_destination_todo,
                             &moving_deferred_todo})
    {
        // Bound routes displaced by the move were collected when their
        // bindings were removed. Future Fanouts still have their own stage.
        const bool later_fanouts = route_progress_stage == MOVING_TRUNKS_STAGE_INDEX &&
            tasks == &fanout_route_todo;
        const bool scheduled_moving_destinations =
            route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX &&
            (tasks == &route_todo || tasks == &moving_destination_todo);
        for (const auto &queued : *tasks)
        {
            const bool moved_sink = moved(queued.to) || moved(movingPlacementTarget(queued.to));
            if (!moved_sink && (later_fanouts ||
                (!moved(queued.from) && !moved(movingSourcePlacementOwner(queued.from)))))
                continue;
            RouteTask task = queued;
            canonicalizeRouteTaskSource(task);
            if (sameMovingConnection(task, trigger) || routeTaskIsComplete(task) ||
                routeWasCut(task))
                continue;
            const bool moved_source = moved(task.from) || moved(movingSourcePlacementOwner(task.from));
            if (later_fanouts && moved_source)
                continue;
            if (scheduled_moving_destinations && task.fanout && moved_source && !moved_sink &&
                !findBoundRoute(task.net, task.from, task.to, task.from_port, task.to_port,
                                task.net_name))
                continue;
            if (moved_source)
                appendMovingConnection(connections.outputs, task);
            else
                appendMovingConnection(connections.inputs, task);
        }
    }
}

// Select the original LUT output while only the request's unfinished prefix can use the old output.
// Called by RouteDesign::routeWithDriverMoving() after the generated output's attempts fail.
static bool selectOriginalTrunkOutput(RouteDesign &router, RouteDesign::RouteTask &task)
{
    if (!task.net || !task.from)
        return false;
    auto [upstream, port] = rtl::routeSourceEndpoint(task.from, task.from_port);
    auto *original = const_cast<rtl::Inst *>(upstream);
    if (!original || original == task.from || !original->tile.peer ||
        moveElementClass(original) != MoveElementClass::lut ||
        routeTileCandidates(*original, port, true).empty())
        return false;

    router.indexSourceRoute(task.net, task.from, task.from_port);
    const auto key = sourceRouteKey(task.from, task.from_port);
    const auto &nets = router.source_route_nets.at(key);
    const auto request = task.net->findRouteBinding(
        task.from, task.to, task.from_port, task.to_port, task.net_name);
    bool release_prefix = false;
    for (auto *net : nets)
        for (auto &binding : net->routes)
        {
            const auto *path = fpga::routeBindingStorage(binding);
            if (!path || path->empty() ||
                !samePhysicalSource(binding.from, binding.from_port, task.from, task.from_port))
                continue;
            if (net != task.net || request.count != 1 ||
                &binding != &net->routes[request.index] || routeIsComplete(*path))
                return false;
            release_prefix = true;
        }

    if (release_prefix)
    {
        MovingRollback::changing(task.net);
        fpga::unrouteNetRoute(*task.net, request.index);
    }

    MovingRollback::changingSourceRetarget(router, key);
    router.source_endpoint_retargets.insert_or_assign(key, std::pair{original, port});
    for (auto *net : nets)
    {
        MovingRollback::changing(net);
        fpga::retargetNetRouteSourceBindings(*net, task.from, task.from_port, original, port);
    }

    task.from = original;
    task.from_port = std::move(port);
    task.endpoints_prepared = false;
    task.fanout = false;
    task.search.clear();
    return true;
}

// Choose a Trunk output and reconnect the moved endpoint before displacing its neighbors.
// Called by moveUnfinishedTrunk(), moveSinkAndReconnect(), moveInputSources(), rerouteMovedOutputs(),
// moveUnfinishedDestinationImpl(), routeMovingConnections() and routeTaskOrFail().
bool RouteDesign::routeWithDriverMoving(
    RouteTask &task, std::vector<RouteTask> *moved_tasks, std::string *fail_reason,
    size_t *released_prefixes, bool *source_moved, bool *candidate_retryable,
    MovingConnectionFailure *parent_failure, bool fixed_endpoints)
{
    canonicalizeRouteTaskSource(task);
    ActiveRouteRequest repair(*this, task, true);
    TaskCongestionDiagnostic diagnostic(*this, task, __func__);
    const bool placed_sink = task.to && task.to->tile.peer;
    MovingRollback original(&active_route_request->cuts);
    MovingRollback::changing(task.net);
    MovingRollback::rememberStorage(task.to);
    const auto sink_origin = placed_sink ? std::pair{task.to->tile->coord, task.to->pos}
                                         : std::pair{Coord{-1, -1}, -1};
    MovingConnectionFailure input_failure;
    std::string local_reason;
    if (!fail_reason)
        fail_reason = &local_reason;
    bool driver_moved = false;
    std::vector<RouteTask> displaced_outputs;
    std::vector<Wire> last_placement_trace;
    const bool depth_limited = !original.canMove(moving_depth_limit);
    const bool allow_sink_move = parent_failure == nullptr && !fixed_endpoints && !depth_limited;
    // Moving a sink can leave only a prefix of its driver's last complete
    // route. Try the existing driver from Landing before displacing it.
    const auto *retained_input = parent_failure && task.net
        ? findBoundRoute(task.net, task.from, task.to, task.from_port, task.to_port, task.net_name)
        : nullptr;
    const bool probe_current_site = !fixed_endpoints && task.from &&
        !moving_input_cells.contains(movingSourcePlacementOwner(task.from)) &&
        ((retained_input && !retained_input->empty()) ||
         sourceTreeHasCompleteExit(*task.from, task.from_port));
    if (!source_moved)
        source_moved = &driver_moved;
    *source_moved = false;
    bool stop_candidates = false;
    bool needs_child_moves = false;
    bool *held_neighbors = &needs_child_moves;
    // An occupied endpoint seen in a preview must not skip another fixed-neighbor placement.
    bool blocked_by_owner = false;
    original.holdNeighbors(&blocked_by_owner);
    auto *driver = movingSourcePlacementOwner(task.from);
    const Coord driver_origin = driver && driver->tile.peer ? driver->tile->coord : Coord{-1, -1};
    const int driver_origin_pos = driver ? driver->pos : -1;
    auto &tried = move_tried_placements[driver ? movingClusterKey(driver) : 0];
    const size_t earlier_choices = tried.size();
    const on_return leave_trace([&] { if (parent_failure) tried.resize(earlier_choices); });
    const auto sink_key = allow_sink_move && placed_sink ? movingClusterKey(task.to) : uintptr_t{0};
    const size_t earlier_sink_choices = sink_key ? move_tried_placements[sink_key].size() : 0;
    const int earlier_sink_scans = sink_key ? move_failed_scans[sink_key] : 0;
    std::optional<uint64_t> connected_input_site;
    // Finish a candidate's incident connections under the current pass's movement policy.
    // Called by trace_driver() and driverMoving() through finish_candidate.
    // Each input and output has its own route binding.
    const auto reconnect_driver = [&](MovedRouteConnections &connections)
    {
        std::optional<MovingCandidateTiming> timing;
        if (driver && driver->tile.peer && routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
            timing.emplace("driver", driver, held_neighbors != nullptr);
        const bool was_moving = moving_stage, was_moving_trunks = moving_trunks_stage;
        moving_stage = moving_trunks_stage = true;
        const bool protect = connections.cell && moving_input_cells.insert(connections.cell).second;
        const on_return restore([&]
        {
            moving_stage = was_moving;
            moving_trunks_stage = was_moving_trunks;
            if (protect)
                moving_input_cells.erase(connections.cell);
        });
        for (const auto &output : connections.outputs)
            if (!sameMovingConnection(output, task) && !routeWasCut(output))
                appendUniqueRouteTask(displaced_outputs, output);

        MovingConnectionFailure current_failure;
        bool connected = moveInputSources(connections.inputs, fail_reason, current_failure,
                                          connections.trigger_net != nullptr, displaced_outputs, held_neighbors);
        if (connected)
        {
            // If only a displaced output needs a child move, try this site before
            // relocating an upstream driver to rescue an earlier placement.
            if (held_neighbors && parent_failure && !connected_input_site && connections.cell &&
                connections.trigger_net && !connections.inputs.empty() && !displaced_outputs.empty())
                connected_input_site = placementKey(connections.cell->coord, connections.cell->pos);
            const InputRouteProtection protected_inputs(*this, connections.inputs);
            connected = rerouteMovedOutputs(displaced_outputs, fail_reason, current_failure, held_neighbors, false);
            if (connected)
                connected = finishUnfinishedMovedConnections(*this, input_failure, fail_reason, current_failure,
                                                             held_neighbors);
        }
        if (connected)
        {
            if (routeStageSearchCancelled())
            {
                stop_candidates = true;
                return false;
            }
            fail_reason->clear();
            return true;
        }

        if (timing)
            timing->report("reconnect", *fail_reason);
        input_failure.task = std::move(current_failure.task);
        input_failure.reason = std::move(current_failure.reason);
        stop_candidates = routeStageSearchCancelled();
        displaced_outputs.clear();
        original.restore();
        if (timing)
            timing->report("rollback");
        logRouteTaskDecision("source.recursive_connection_reject", task, *fail_reason);
        return false;
    };
    FinishDriverPlacement finish_candidate{reconnect_driver, {}};

    // Run one driver search policy and finish the placed route or incident work it returns.
    // Called by the current-site probe and by the route rooted at each sink placement.
    const auto trace_driver = [&](DriverPlacementSearch placement_search)
    {
        if (!depth_limited && !MovingRollback::canMove(moving_depth_limit))
            return false;
        if ((fixed_endpoints || depth_limited) && placement_search == DriverPlacementSearch::relocation_allowed)
            placement_search = DriverPlacementSearch::held_endpoints;
        bool moved_driver = false;
        MovedRouteConnections connections;
        const bool allow_sink_relocation =
            allow_sink_move && placement_search == DriverPlacementSearch::relocation_allowed;
        bool connected = driverMoving(task, fail_reason, released_prefixes, &moved_driver,
            candidate_retryable, connections, allow_sink_relocation,
            placement_search, last_placement_trace, nullptr, &finish_candidate,
            nullptr);
        *source_moved |= moved_driver && connected;

        const bool has_unfinished_connections = !input_failure.unfinished_inputs.empty() ||
                                                !input_failure.unfinished_outputs.empty();
        if (connected && (connections.trigger_net || has_unfinished_connections))
            connected = reconnect_driver(connections);
        if (stop_candidates && !input_failure.reason.empty())
            *fail_reason = input_failure.reason;
        return connected;
    };

    bool traced_sink = false;
    SinkLandingOrder sink_landing_order;
    bool prefer_reached_sink = false;
    bool current_site_unreachable = false;
    // Trace from the fixed driver and finish candidate sinks inside the forward trace.
    // Called by search_placements() once per movement policy.
    const auto trace_sink = [&](RouteTask &trigger)
    {
        // moveSinkAndReconnect owns a fresh placement count. The driver's
        // last rejected slot cannot consume the sink's first trial.
        if (traced_sink || !allow_sink_move || routeStageSearchCancelled())
            return false;
        traced_sink = true;
        auto *source = movingSourcePlacementOwner(trigger.from);
        const bool protect = source && moving_input_cells.insert(source).second;
        const on_return release_source([&]
        {
            if (protect)
                moving_input_cells.erase(source);
        });
        if (!routeTaskIsComplete(trigger))
        {
            const bool connected = moveSinkAndReconnect(trigger, moved_tasks, &trigger, fail_reason, false, nullptr,
                &input_failure, held_neighbors, sink_origin,
                /*allow_child_moves=*/held_neighbors == nullptr, &sink_landing_order);
            return connected;
        }

        MovingConnectionFailure current_failure;
        if (finishUnfinishedMovedConnections(*this, input_failure, fail_reason, current_failure, held_neighbors))
            return true;
        keepUnfinishedMovedConnections(*this, input_failure, std::move(current_failure), {}, {});
        return false;
    };

    // Try the driver first when no held sink site connected its only other signal input.
    // Called by routeWithDriverMoving() with neighbors held and then, if needed, movable.
    const auto search_placements = [&]
    {
        traced_sink = false;
        bool has_other_sink_inputs = false;
        bool preserve_sink_inputs = false;
        const bool fixed_driver = driver && driver->outline.fixed &&
            !driver->pnr_completed && !driver->pnr_reopened;
        const bool movable_sink = allow_sink_move && placed_sink &&
            (!task.to->outline.fixed || task.to->pnr_completed || task.to->pnr_reopened);
        // A failed relocation restores the original driver. With no retained
        // exit to probe, both sink passes start from the same driver output.
        if (movable_sink && held_neighbors && moving_trunks_stage && (fixed_driver || !probe_current_site))
            sink_landing_order.rejected_outputs.emplace();
        if (movable_sink && (fixed_driver || task.fanout || prefer_reached_sink) && trace_sink(task))
            return true;
        bool completed = false;
        if (probe_current_site && !current_site_unreachable && driver && driver->tile.peer &&
            driver->tile->coord == driver_origin && driver->pos == driver_origin_pos)
        {
            completed = trace_driver(DriverPlacementSearch::current_site_probe);
            // Child moves change incident routing only after a placement is reached.
            // Rollback restores the exact occupancy of a failed fixed-site probe.
            current_site_unreachable = !completed && !needs_child_moves;
        }
        if (!probe_current_site || (!completed && !stop_candidates && !routeStageSearchCancelled()))
        {
            // Moving a driver disconnects its existing output tree. Keeping it fixed
            // can also block every sink position if the return path cannot reach it.
            // Use the short Landing entries to choose which endpoint to move first.
            if (probe_current_site && allow_sink_move && driver && driver->tile.peer && task.to && task.to->tile.peer)
            {
                const auto inputs = movingInputTasks(*driver);
                // Prefer keeping the feedback driver when its input has a route or a free compact Landing.
                // Called by search_placements() after the original driver fails at its current site.
                // Each pin has distinct paths with separate DST and JOINT leases.
                const auto prefer_fixed_feedback_driver = [&](const RouteTask &input)
                {
                    if (input.from != task.to)
                        return false;
                    if (routeTaskIsComplete(input))
                        return true;
                    auto *target = Device::current().routeTile(*driver->tile.peer);
                    if (!target || !target->cb_type)
                        return true;
                    const auto pins = routeTileEndpointNodes(*target, *driver, input.to_port, false);
                    const auto reserved = fpga::packedInputJointReservations(*target, driver, input.to_port);
                    const auto incoming = incomingDstMaskForRouteTile(*target);
                    return pins.for_each_set_bit([&](int pin)
                    {
                        return std::ranges::any_of(localSearchEntries(*target->cb_type, pin), [&](const auto &entry)
                        {
                            return incoming.testBit(entry.dst) && !reserved.testBit(entry.joint) &&
                                !reserved.testBit(entry.joint2) && canUseLocalInput(target->cb, entry.dst, pin,
                                    {entry.joint, entry.joint2});
                        });
                    });
                };
                if (std::ranges::any_of(inputs, prefer_fixed_feedback_driver))
                {
                    auto fanout = task;
                    fanout.fanout = true;
                    completed = trace_sink(fanout);
                }
            }
            // Preserve completed inputs first. For an isolated sink, try moving
            // it toward its sources before moving the larger group of inputs.
            if (!completed && !probe_current_site && allow_sink_move && placed_sink &&
                !task.fanout && task.from && task.from->tile.peer)
            {
                struct InputCost
                {
                    size_t complete = 0;
                    size_t other = 0;
                    int farthest = 0;
                    int farthest_at_sink = 0;
                    bool any_nearby = false;
                    bool all_nearby = true;
                    bool has_feedback = false;
                    bool all_routed_sources = true;
                };
                const Coord driver_at = task.from->tile->coord;
                const Coord sink_at = task.to->tile->coord;
                RoutePlacementBounds sources{driver_at, driver_at};
                // Count the inputs at risk and enclose the sink's ordinary sources.
                // Called by search_placements() for the sink and the driver's placement owner.
                // Each input has its own binding and physical coordinates.
                const auto input_cost = [&](rtl::Inst &cell)
                {
                    InputCost cost;
                    for (const auto &input : movingInputTasks(cell))
                    {
                        if (!input.net || input.net->distributed_source)
                            continue;
                        const bool complete = routeTaskIsComplete(input);
                        cost.complete += complete;
                        cost.has_feedback |= input.from == task.to;
                        if (input.to == task.to && input.to_port == task.to_port)
                            continue;
                        ++cost.other;
                        if (cost.all_routed_sources && (!input.from ||
                            !sourceTreeHasCompleteExit(*input.from, input.from_port)))
                            cost.all_routed_sources = false;
                        const bool placed = input.from && input.from->tile.peer;
                        // An unknown source cannot establish that the sink is isolated.
                        const Coord at = placed ? input.from->tile->coord : sink_at;
                        if (placed && cell.tile.peer)
                            cost.farthest = std::max(cost.farthest, routeDistance(at, cell.tile->coord));
                        if (&cell != task.to)
                            cost.farthest_at_sink = std::max(cost.farthest_at_sink,
                                placed ? routeDistance(at, sink_at) : std::numeric_limits<int>::max());
                        const bool close = placed && cell.tile.peer &&
                            withinSearchWindow(at, cell.tile->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
                        cost.any_nearby |= close;
                        cost.all_nearby &= close;
                        if (&cell == task.to)
                        {
                            sources.minimum.x = std::min(sources.minimum.x, at.x);
                            sources.minimum.y = std::min(sources.minimum.y, at.y);
                            sources.maximum.x = std::max(sources.maximum.x, at.x);
                            sources.maximum.y = std::max(sources.maximum.y, at.y);
                        }
                    }
                    return cost;
                };
                const auto driver = input_cost(*movingSourcePlacementOwner(task.from));
                const auto sink = input_cost(*task.to);
                has_other_sink_inputs = sink.other != 0;
                // Moving toward the sink should shorten both the longest pending driver
                // input and the requested connection, even after accounting for that input.
                preserve_sink_inputs = !driver.complete && sink.complete && sink.complete == sink.other &&
                    driver.farthest_at_sink < std::min(driver.farthest, routeDistance(driver_at, sink_at));
                const Coord closest{std::clamp(sink_at.x, sources.minimum.x, sources.maximum.x),
                                    std::clamp(sink_at.y, sources.minimum.y, sources.maximum.y)};
                constexpr int nearby = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
                const bool isolated_sink = sink.other && !withinSearchWindow(closest, sink_at, nearby);
                const bool nearby_inputs = driver.all_nearby && sink.all_nearby &&
                    withinSearchWindow(driver_at, sink_at, nearby);
                // On the same Tile a sink with only the requested signal input
                // can move without reconnecting the driver's distant inputs.
                const bool single_input_same_tile = driver_at == sink_at && !sink.other;
                // Preserve a nearby input when moving the driver would also require
                // reconnecting a longer input than any of the sink's other inputs.
                const bool distant_driver_input = !driver.complete && sink.other && driver.other >= sink.other &&
                    driver.any_nearby && !driver.all_nearby && withinSearchWindow(driver_at, sink_at, nearby) &&
                    driver.farthest > sink.farthest + routeDistance(driver_at, sink_at);
                // Recognize feedback even before the return route exists.
                // Compare the remaining inputs to keep the driver in place
                // when the sink has fewer signals to reconnect.
                const bool feedback = driver.has_feedback && !sink.complete && driver.other > sink.other + 1;
                // Avoid dragging established input trees toward a distant sink with no connected inputs.
                const bool shared_inputs = !driver.complete && !sink.complete && driver.other >= 2 &&
                    driver.all_routed_sources && !sink.all_routed_sources &&
                    !withinSearchWindow(driver_at, sink_at, 2 * nearby);
                // With more inputs a failed site may still have reconnected several of them.
                const bool other_input_failed = !held_neighbors && sink.other == 1 &&
                    sink_landing_order.held_trigger_routes && !sink_landing_order.first_held_site;
                const bool prefer_sink = feedback || distant_driver_input || shared_inputs ||
                    (driver.complete > sink.complete && withinSearchWindow(driver_at, sink_at, 2 * nearby)) ||
                    (!driver.complete && !sink.complete && driver.other > sink.other &&
                     (nearby_inputs || isolated_sink || single_input_same_tile));
                if (prefer_sink && !other_input_failed)
                    completed = trace_sink(task);
            }
            if (!completed && !(held_neighbors && needs_child_moves) && !routeStageSearchCancelled())
            {
                fail_reason->clear();
                completed = trace_driver(DriverPlacementSearch::relocation_allowed);
                // Both passes restore the driver after a rejected placement. Moving the
                // sink can keep that driver and its existing input connections in place.
                if (!completed && !stop_candidates && movable_sink &&
                    !traced_sink && !*source_moved && !routeStageSearchCancelled())
                {
                    std::string driver_reason = *fail_reason;
                    const bool driver_blocked = held_neighbors && blocked_by_owner && !needs_child_moves;
                    completed = trace_sink(task);
                    // A partial pass proves more than the trigger route only if it
                    // also reconnected at least one other signal input.
                    const auto &reached = sink_landing_order.first_held_site;
                    const bool nearby_sink = has_other_sink_inputs && reached && withinSearchWindow(
                        *reached, task.from->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
                    const bool full_pass = sink_landing_order.held_trigger_routes == moving_depth_limit;
                    const bool retry_driver = driver_blocked && preserve_sink_inputs && reached;
                    prefer_reached_sink = needs_child_moves && (nearby_sink ||
                        (full_pass && (driver_blocked || reached) && !retry_driver));
                    if (!completed && !input_failure.task && !driver_reason.empty())
                        *fail_reason = std::move(driver_reason);
                }
            }
        }
        return completed;
    };

    // Use the LUT output only when no completed branch depends on the generated output.
    // Called by routeWithDriverMoving() after the held pass or after the child pass.
    const auto try_original_output = [&]
    {
        if (!moving_trunks_stage || fixed_endpoints || routeStageSearchCancelled())
            return false;
        RouteTask direct = task;
        if (!selectOriginalTrunkOutput(*this, direct))
            return false;

        logRouteTaskDecision("source.placement.original_output", direct);
        std::string direct_failure;
        bool connected = reconnectPlacedConnection(direct, MovingForwardProbe::protected_endpoint);
        if (!connected && allow_sink_move && !routeStageSearchCancelled())
        {
            const bool protect = moving_input_cells.insert(direct.from).second;
            // Permit later moves of the LUT after its sink search ends.
            // Called on leaving the sink search in try_original_output().
            const on_return release([&]
            {
                if (protect)
                    moving_input_cells.erase(direct.from);
            });
            connected = moveSinkAndReconnect(direct, moved_tasks, &direct, &direct_failure,
                false, nullptr, nullptr, nullptr, sink_origin);
        }
        if (connected)
        {
            std::swap(task, direct);
            if (repair.finish(true))
                return true;
            std::swap(task, direct);
        }

        original.restore();
        if (!direct_failure.empty())
            logRouteTaskDecision("source.placement.original_output_reject", direct, direct_failure);
        return false;
    };

    bool tried_original_output = false;
    bool completed = tryFirstMovingAttempt(*this, task, original, !fixed_endpoints,
                                           needs_child_moves, search_placements);
    needs_child_moves |= blocked_by_owner;
    if (!completed && (needs_child_moves || sink_landing_order.skipped_transit) && !fixed_endpoints && !routeStageSearchCancelled())
    {
        original.restore();
        *source_moved = false;
        input_failure = {};
        displaced_outputs.clear();
        tried.resize(earlier_choices);
        if (sink_key)
        {
            move_tried_placements[sink_key].resize(earlier_sink_choices);
            move_failed_scans[sink_key] = earlier_sink_scans;
        }
        stop_candidates = false;
        last_placement_trace.clear();
        original.restartWithChildMoves();
        held_neighbors = nullptr;
        fail_reason->clear();
        finish_candidate.child_pass = true;
        // A slot with every input connected takes precedence over a proved Landing alone.
        if (connected_input_site)
            finish_candidate.preferred_site = connected_input_site;
        // With no sink reached from the generated output, try the other
        // Takeoff before moving the drivers of the LUT's own inputs.
        if (traced_sink && !sink_landing_order.held_trigger_routes && !task.fanout && task.from != driver)
        {
            tried_original_output = true;
            if (try_original_output())
                return true;
        }

        if (prefer_reached_sink)
            logRouteTaskDecision("source.placement.prefer_reached_sink", task);
        logRouteTaskDecision("source.placement.restart_allow_child_moves", task);
        completed = search_placements();
    }
    if (completed)
    {
        canonicalizeRouteTaskSource(task);
        completed = routeTaskIsComplete(task);
        if (!completed && fail_reason)
            *fail_reason = "nested input routing left the triggering connection incomplete";
    }
    if (!completed && depth_limited && fail_reason)
        *fail_reason = "driver move reached the placement depth limit";
    if (!completed)
    {
        original.restore();
        *source_moved = false;
        input_failure.published_move = false;
        if (!tried_original_output && try_original_output())
            return true;

        // Keep the placement stop condition alongside the more specific
        // incident connection failure that we return to the caller.
        std::string search_detail;
        if (input_failure.task && !input_failure.reason.empty() && !depth_limited)
        {
            if (!fail_reason->empty() && *fail_reason != input_failure.reason)
                search_detail = std::format(" search_stop=\"{}\"", *fail_reason);
            *fail_reason = input_failure.reason;
        }
        if (!fail_reason->empty())
            rememberFailureDecision(std::format("MOVING_TRUNK_REJECT net=\"{}\" reason=\"{}\"{}",
                                                task.net_name, *fail_reason, search_detail));
        if (parent_failure)
            *parent_failure = std::move(input_failure);
        return false;
    }
    if (!repair.finish(true))
    {
        original.restore();
        *source_moved = false;
        return false;
    }

    if (moved_tasks)
        for (const auto &output : displaced_outputs)
            appendUniqueRouteTask(*moved_tasks, output);
    return true;
}

struct TrunkLanding
{
    BackwardTerminalIngress ingress;
    std::optional<fpga::RouteCutNode> incoming_cut;

    // Borrow the current suffix only while its owning ingress is alive.
    // Called by trunkLandingCuts(), visitTrunkLanding() and driverMoving().
    LandingTerminalPath path() const
    {
        const auto &first = ingress.suffix.front();
        if (first.type == Wire::WIRE_CROSSBAR)
            return {ingress.dst, first.joint, first.joint2};
        return {ingress.dst, -1, -1, std::span<const Wire>{ingress.suffix}.first(ingress.suffix.size() - 1)};
    }
};

struct RouteDesign::ReachedDriverPlacement
{
    Tile *resource;
    int pos;
    std::span<const fpga::ElementPackingChoice> placements;
    const BackwardTakeoffRoute &trunk;
    const TrunkLanding *occupied_landing;
    TrunkScanWork &fixed_scan;
    std::vector<std::vector<fpga::RouteCutNode>> &rejected_landing_cuts;
    bool local;
    bool wider_corridor;
    bool retrace_current_site = false;
    FinishDriverPlacement *owner;
    mutable bool replacement_refused = false;
};

// Identify the occupied resources shared by all approaches to this Landing.
// Called by driverMoving() when recording a refused replacement or selecting the next cut.
static std::vector<fpga::RouteCutNode> trunkLandingCuts(const TrunkLanding &landing)
{
    auto cuts = landingTerminalCuts(*landing.ingress.tile, landing.path());
    if (landing.incoming_cut)
        cuts.push_back(*landing.incoming_cut);
    return cuts;
}

// Prove an exact occupied Landing and its eligible cuts without clearing learned JOINT marks.
// Called by search_trunk() in driverMoving() for placed, paired and relocated Landing attempts.
static bool visitTrunkLanding(
    RouteDesign &router, const RouteDesign::RouteTask &task, Tile &target,
    NodeMask pins, size_t route_depth_limit, size_t &work, absl::FunctionRef<bool()> cancelled,
    const std::function<bool(TrunkLanding &)> &accept,
    BackwardResolveIndex *incoming_index = nullptr,
    absl::FunctionRef<bool(int)> eligible_arrival = [](int) { return true; })
{
    const NodeMask incoming = incomingDstMaskForRouteTile(target);
    // An exact Landing through an occupied DST can use a formerly blocked
    // JOINT. Check the current packing reservations and prove the replacement.
    const NodeMask reserved = fpga::packedInputJointReservations(target, task.to, task.to_port);
    // Stop the local walk when the enclosing occupied scan has no work left.
    // Called by visitTrunkLanding() and visitAllLocalBackward() and visitAllLocalForward().
    const auto stopped = [&] { return !work || cancelled() || router.routeStageSearchCancelled(); };
    // Offer an occupied Landing with its exact internal path and optional incoming SRC.
    // Called by the compact entry scan and the visitAllLocalBackward() and visitAllLocalForward() callback in visitTrunkLanding().
    // Each physical predecessor can have a different owner and replacement route.
    const auto offer = [&](BackwardTerminalIngress ingress)
    {
        TrunkLanding landing{std::move(ingress), std::nullopt};
        const int dst = landing.ingress.dst;
        // Pass the complete suffix to both the replacement check and the reverse trace.
        // Called by offer() with the local cuts alone or with the incoming JUMP.
        const auto preview = [&](const fpga::RouteCutNode *cut)
        {
            std::vector<fpga::RouteCutNode> releases;
            return router.preemptLandingTerminal(target, landing.ingress.pin, incoming, reserved,
                task, landing.path(), &releases, true, landing.ingress.suffix, cut).dst >= 0 && accept(landing);
        };
        if (!incoming_index)
            return preview(nullptr);
        if (!target.cb.dst_busy.nodes.testBit(dst))
            return false;
        const auto sources = resolveBackwardSources(*incoming_index, {target.coord.x, target.coord.y, dst}, true);
        if (!sources)
            return false;
        for (const auto &source : *sources)
        {
            if (!source.tile->cb.src_busy.nodes.testBit(source.src))
                continue;
            landing.incoming_cut = {source.tile->coord, fpga::CB_NODE_SRC, source.src};
            if (preview(&*landing.incoming_cut) || stopped())
                return true;
        }
        return false;
    };
    // A preemption can displace transit nodes but cannot take the mapped pin itself.
    // Called before each compact and typed pin scan.
    const auto pin_free = [&](int pin)
    {
        return !target.isPinNodeLeased(pin) && !target.cb.local_busy.nodes.testBit(pin);
    };
    if (pins.for_each_set_bit([&](int pin)
    {
        if (!pin_free(pin))
            return false;
        for (const auto &entry : localSearchEntries(*target.cb_type, pin))
        {
            if (stopped())
                return true;
            if (size_t((entry.joint >= 0) + (entry.joint2 >= 0)) > route_depth_limit ||
                !incoming.testBit(entry.dst) || reserved.testBit(entry.joint) ||
                reserved.testBit(entry.joint2) || !eligible_arrival(entry.dst) ||
                canUseLocalInput(target.cb, entry.dst, pin, {entry.joint, entry.joint2}))
                continue;
            if (offer(RouteEndpoints::compactIngress(target, pin, entry)))
                return true;
        }
        return false;
    }))
        return true;

    // This scan accepts only the current exact depth. A shorter prefix in the
    // same pass cannot substitute for it. Keep one visit per node per pass
    // and apply the depth check at admission, before charging relay work.
    bool cutoff = false;
    LocalSearchDepth depth{2, &cutoff};
    while (depth.remaining - 1 <= route_depth_limit)
    {
        cutoff = false;
        const bool finished = pins.for_each_set_bit([&](int pin)
        {
            if (stopped())
                return true;
            if (!pin_free(pin))
                return false;
            // Offer each noncompact path once at its first eligible depth.
            // Called by visitAllLocalBackward() at every predecessor of this pin.
            const auto enter = [&](const LocalNodePath &path)
            {
                if (path.node.type != CB_NODE_DST)
                {
                    if (path.parent && !--work)
                        return SearchStep::done;
                    return SearchStep::expand;
                }
                const int dst = path.node.node;
                if (path.size != depth.remaining + 1 || RouteEndpoints::compactEndpointPath(path) ||
                    !incoming.testBit(dst) || !eligible_arrival(dst) ||
                    (incoming_index && !target.cb.dst_busy.nodes.testBit(dst)))
                    return SearchStep::stop;
                BackwardTerminalIngress ingress{&target, dst, pin};
                RouteEndpoints::TerminalSearch::appendNodes(path, ingress.nodes);
                if (std::ranges::none_of(ingress.nodes, [](const auto &node)
                    { return RouteEndpoints::terminalMask(*node.tile, node.type).testBit(node.node); }))
                    return SearchStep::stop;
                RouteEndpoints::TerminalSearch::appendSuffix(path, target, pin, ingress.suffix);
                return offer(std::move(ingress)) || stopped() ? SearchStep::done : SearchStep::stop;
            };
            // Leave busy transit nodes visible for preemption while respecting packing reservations.
            // Called by visitAllLocalBackward() before entering each predecessor.
            const auto available = [&](const LocalNodePath &path, const LocalSearchNode &node)
            {
                const bool allowed = node.type == CB_NODE_LOCAL
                    ? !target.isPinNodeLeased(node.node) && !inputLocalReserved(target, node.node)
                    : node.type == CB_NODE_JOINT ? !reserved.testBit(node.node) : node.type == CB_NODE_DST;
                return allowed && depth.allows(path.size);
            };
            const LocalPathSearch search{
                .enter = enter,
                .available = available, .exhausted = [](const LocalNodePath &) {},
                .count_root = false, .stopped = stopped,
                .check_joint_deadends = false,
                .dst_callback_runs_nested_search = true};
            return visitAllLocalBackward(LocalPinWalk{search, {{&target, CB_NODE_LOCAL, pin}, nullptr}});
        });
        if (finished || stopped())
            return true;
        if (!cutoff)
            break;
        ++depth.remaining;
    }
    return false;
}

// Collect the nodes a proved trunk uses on a candidate Crossbar.
// Called by driverMoving() to check the candidate's other inputs.
// Compact JUMPs and typed edges encode their node use on different Tiles.
static PlacementLandingNodes trunkRouteNodesOnTile(std::span<const Wire> route, Coord tile)
{
    PlacementLandingNodes nodes;
    for (const auto &wire : route)
    {
        if (wire.type == Wire::WIRE_ROUTE_EDGE)
        {
            if (wire.from == tile && wire.from_node_type >= CB_NODE_LOCAL && wire.from_node_type <= CB_NODE_DST)
                nodes[wire.from_node_type].setBit(wire.from_node);
            if (wire.to == tile && wire.to_node_type >= CB_NODE_LOCAL && wire.to_node_type <= CB_NODE_DST)
                nodes[wire.to_node_type].setBit(wire.to_node);
        }
        else if (wire.type == Wire::WIRE_CROSSBAR)
        {
            if (wire.from == tile)
            {
                nodes[wire.pos == ROUTE_POS_SOURCE ? CB_NODE_LOCAL : CB_NODE_DST].setBit(wire.local);
                nodes[CB_NODE_JOINT].setBit(wire.joint);
                nodes[CB_NODE_JOINT].setBit(wire.joint2);
                nodes[CB_NODE_SRC].setBit(wire.jump);
            }
            if (wire.to == tile)
                nodes[CB_NODE_DST].setBit(wire.dst);
        }
        else if (wire.type == Wire::WIRE_TILE_PIN && wire.from == tile)
            nodes[CB_NODE_LOCAL].setBit(wire.local);
    }
    return nodes;
}

// Ground a trunk inside one Crossbar while checking the candidate's Const inputs.
// Called by RouteDesign::driverMoving() for local packing and fixed retracing.
static std::vector<Wire> groundLocalTrunk(Tile &crossbar, Tile &resource,
    const RouteDesign::RouteTask &task, int driver_pos, const NodeMask &pins,
    const NodeMask &reserved_joints, std::span<const fpga::ElementPackingChoice> placements)
{
    const auto outputs = localTrunkOutputNodes(crossbar, resource, *task.from, task.from_port, driver_pos);

    // Resolve the input's physical driver for the packed LOCAL reservation.
    // Called while checking the mapped sink pin in groundLocalTrunk().
    const auto input = std::ranges::find_if(task.to->conns, [&](const rtl::Conn &conn)
    {
        return conn.port_ref.peer && conn.port_ref.peer->type == rtl::Port::PORT_IN &&
               conn.port_ref.peer->makeName() == task.to_port;
    });
    auto *input_driver = input == task.to->conns.end() ? nullptr : input->follow();
    std::vector<Wire> route;
    // Try each mapped output LOCAL that the candidate can drive.
    // Called once for each mapped output by groundLocalTrunk().
    outputs.for_each_set_bit([&](int output)
    {
        if (crossbar.cb.local_busy.nodes.testBit(output) || crossbar.isPinNodeLeased(output) ||
            sourceLocalOwnedByDifferentEndpoint(crossbar, output, *task.from, task.from_port, task.net))
            return false;
        // Prove the available local path and preserve the candidate's Const inputs.
        // Called for each mapped sink pin in groundLocalTrunk().
        // The exact path determines which LOCALs and JOINTs each Const check must avoid.
        return pins.for_each_set_bit([&](int pin)
        {
            if (crossbar.input_local_reservations.contains(pin) &&
                !fpga::inputLocalReservedByDriver(crossbar, pin, input_driver))
                return false;
            if (!appendLocalLanding(crossbar, output, pin, reserved_joints, route))
                return false;

            NodeMask used_locals = NodeMask{0, 1} << output;
            used_locals.setBit(pin);
            NodeMask used_joints;
            for (const Wire &edge : route)
                (edge.to_node_type == fpga::CB_NODE_LOCAL ? used_locals : used_joints).setBit(edge.to_node);
            if (!std::ranges::all_of(placements, [&](const auto &placement)
            {
                return fpga::constantInputsAvailableForPlacement(resource, *placement.inst, placement.pos,
                    crossbar, used_locals, used_joints);
            }))
            {
                route.clear();
                return false;
            }

            auto &terminal = route.emplace_back();
            terminal.type = Wire::WIRE_TILE_PIN;
            terminal.from = terminal.to = crossbar.coord;
            terminal.local = pin;
            return true;
        });
    });
    return route;
}

// Trace driver placements, preferring sites with connected inputs before retrying other slots.
// Called by RouteDesign::routeWithDriverMoving(), probePlacedDriverLanding(), driverMoving() and checkCachedDriverAfterRollback().
bool RouteDesign::driverMoving(
    RouteTask &task,
    std::string *fail_reason, size_t *released_prefixes, bool *source_moved,
    bool *candidate_retryable,
    MovedRouteConnections &connections,
    bool can_trace_sink, DriverPlacementSearch placement_search,
    std::vector<Wire> &last_placement_trace, size_t *occupied_landing_probe_work,
    FinishDriverPlacement *finish_candidate,
    const ReachedDriverPlacement *reached, std::optional<std::pair<Coord, int>> search_origin)
{
    const bool fixed_endpoints = placement_search != DriverPlacementSearch::relocation_allowed;
    if (route_stage_failed)
        return false;
    TaskCongestionDiagnostic diagnostic(*this, task, __func__);
    if (const char *path = std::getenv("SCALEPNR_DRIVER_MOVE_SNAPSHOT"))
    {
        const char *attempt = std::getenv("SCALEPNR_DRIVER_MOVE_SNAPSHOT_ATTEMPT");
        if (attempt && std::to_string(diagnostic.attempt) == attempt)
        {
            // Record all live Tiles before the selected attempt changes placement or leases.
            // Called by driverMoving() for the selected diagnostic attempt.
            RouteSearchBudget::Connection::writeDiagnosticSnapshot([&]
            {
                std::ofstream snapshot(path);
                snapshot << "DRIVER_MOVE attempt=" << diagnostic.attempt
                         << " parent=" << diagnostic.parent_attempt
                         << " net=" << std::quoted(task.net_name) << '\n';
                dumpFailureTileContents(*fpga, snapshot);
                snapshot.close();
                if (!snapshot)
                    throw std::runtime_error(std::string("Cannot write driver move snapshot: ") + path);
            });
            diagnostic.started = scalepnr::ElapsedClock::now();
            diagnostic.cpu_started = scalepnr::processCpuMicroseconds();
        }
    }
    if (released_prefixes)
    {
        *released_prefixes = 0;
    }

    if (source_moved)
    {
        *source_moved = false;
    }

    if (candidate_retryable)
    {
        *candidate_retryable = false;
    }

    if (routeTaskIsComplete(task))
        return true;

    // Nested calls use Moving Trunks policy even when their parent is a
    // Destination move. Restore the parent's stage on return.
    struct SourceMode
    {
        RouteDesign &router;
        bool sources, moving;

        // Restore the previous Moving and Moving Trunks stage flags.
        // Called on scope exit in RouteDesign::driverMoving().
        ~SourceMode()
        {
            router.moving_trunks_stage = sources;
            router.moving_stage = moving;
        }

    } source_mode{*this, moving_trunks_stage, moving_stage};

    moving_trunks_stage = moving_stage = true;
    if (task.to && task.to->tile.peer)
    {
        recordRouteTaskFailure(task, task.to->tile->coord, fpga::CB_NODE_LOCAL,
                               -1);
    }

    else if (task.from && task.from->tile.peer)
    {
        recordRouteTaskFailure(task, task.from->tile->coord,
                               fpga::CB_NODE_LOCAL, -1);
    }

    // Record the intended numeric destination entry before eligibility checks;
    // some source clusters fail before reverse expansion can produce a suffix.
    bool endpoint_recorded = false;
    if (task.to && task.to->tile.peer)
    {
        for (Tile *target_tile :
             routeTileCandidates(*task.to, task.to_port, false))
        {
            if (!target_tile || !target_tile->cb_type)
            {
                continue;
            }

            NodeMask pin_nodes =
                routeTileInputNodes(*target_tile, *task.to, task.to_port);
            pin_nodes.for_each_set_bit(
                [&](int pin)
                {
                    const auto &entries = localSearchEntries(*target_tile->cb_type, pin);
                    if (entries.empty())
                        return false;
                    const auto &selected_entry = entries.front();
                    const int selected_dst = selected_entry.dst;

                    Wire enter;
                    enter.from = target_tile->coord;
                    enter.to = target_tile->coord;
                    enter.local = selected_dst;
                    enter.joint = selected_entry.joint;
                    enter.joint2 = selected_entry.joint2;
                    enter.pos = ROUTE_POS_TRANSIT;
                    if (const std::string *name =
                            target_tile->cb_type->nodeName(fpga::CB_NODE_DST,
                                                           selected_dst))
                    {
                        enter.dst_wire_name = *name;
                    }

                    Wire tile_pin;
                    tile_pin.type = Wire::WIRE_TILE_PIN;
                    tile_pin.from = target_tile->coord;
                    tile_pin.to = target_tile->coord;
                    tile_pin.local = pin;
                    tile_pin.pos = ROUTE_POS_TRANSIT;
                    recordRouteTaskFailure(task, target_tile->coord,
                                           fpga::CB_NODE_DST, selected_dst);
                    rememberFailureVisualizationPath(task, {enter, tile_pin});
                    endpoint_recorded = true;
                    return true;
                });
            if (endpoint_recorded)
            {
                break;
            }

        }

    }

    rtl::Inst *source = movingSourcePlacementOwner(task.from);
    auto fail = [&](const std::string &reason)
    {
        if (fail_reason)
        {
            *fail_reason = reason;
        }

        logRouteTaskDecision("source.reverse.failed", task, reason);
        return false;
    };

    if (!source || !task.from || !source->tile.peer || !task.from->tile.peer ||
        !task.to || !task.to->tile.peer || !task.net)
    {
        return fail("source is not eligible for route-first relocation");
    }

    // A feedback connection can still route to an active driver. Its parent
    // owns that placement and will finish the driver's inputs.
    const bool active_driver = !moving_input_cells.insert(source).second;
    const bool fixed_io_driver = isIoBuffer(*source, Tech::current().buffers_ports);
    const bool reconnect_driver_inputs = !active_driver && !fixed_endpoints && !fixed_io_driver;

    struct ActiveInputCell
    {
        std::unordered_set<rtl::Inst *> &active;
        rtl::Inst *cell;
        bool already_active;

        // Remove this cell from active input recursion if the scope inserted it.
        // Called on scope exit in RouteDesign::driverMoving().
        ~ActiveInputCell()
        {
            if (!already_active)
                active.erase(cell);
        }

    } active_input{moving_input_cells, source, active_driver};

    const bool can_move_sink = can_trace_sink && !active_driver && !reached;
    bool tried_current_site = false;
    const size_t occupied_takeoff_allowance = route_preemption_enabled
        ? moving_trace_budget : 0;
    size_t held_takeoff_work_left = moving_trace_budget + occupied_takeoff_allowance;
    struct RejectedDriverRoute
    {
        Tile *resource;
        int pos;
        std::vector<Wire> fragments;
    };
    std::vector<RejectedDriverRoute> rejected_routes;
    // The enclosing call may have just exhausted a probe of the current slot.
    if (!last_placement_trace.empty())
        rejected_routes.push_back({&*source->tile, source->pos, last_placement_trace});
    std::vector<std::vector<fpga::RouteCutNode>> own_rejected_landing_cuts;
    auto &rejected_landing_cuts = reached ? reached->rejected_landing_cuts : own_rejected_landing_cuts;
    // Skip a refused single JOINT on detours and compare multi-node cuts as complete sets.
    // Called before trying or remembering an occupied Landing in driverMoving().
    const auto landing_cut_was_rejected = [&](const auto &cuts)
    {
        return std::ranges::any_of(rejected_landing_cuts, [&](const auto &rejected)
        {
            // Compare physical resources independently of their position in a Landing.
            // Called by landing_cut_was_rejected() for exact cuts and JOINT detours.
            const auto same_node = [](const auto &left, const auto &right)
            {
                return left.tile == right.tile && left.type == right.type && left.node == right.node;
            };
            if (rejected.size() == 1 && rejected.front().type == CB_NODE_JOINT)
                return std::ranges::any_of(cuts, [&](const auto &cut) { return same_node(rejected.front(), cut); });
            return std::ranges::is_permutation(rejected, cuts, same_node);
        });
    };
    TrunkScanWork placement_scan, own_fixed_scan;
    auto &fixed_scan = reached ? reached->fixed_scan : own_fixed_scan;
    // Finish a reached candidate and bound feedback work before returning to the fixed sink trace.
    // Called by driverMoving().
    const auto route_from_sink = [&]() -> bool
    {
        // A nested input can legalize this output through a passthrough.
        // Pack and route the live driver cluster on the next attempt.
        canonicalizeRouteTaskSource(task);
        // The I/O buffer contributes a mapped Takeoff, but has no movable packing cluster.
        auto cluster = fixed_io_driver ? std::vector<rtl::Inst *>{source} : strictMoveCluster(source);
        if (cluster.empty())
            cluster.push_back(source);
        if (std::ranges::find(cluster, task.from) == cluster.end())
            cluster.push_back(task.from);
        auto packing_order = cluster;
        PNR_ASSERT(fpga::ElementPackingPreview::orderPack(packing_order),
                   "invalid local dependency order in source cluster");
        for (auto *member : cluster)
        {
            if (!member || !member->tile.peer ||
                (member != source && isIoBuffer(*member, Tech::current().buffers_ports)))
                return fail("source cluster contains a non-movable member");
            if (reconnect_driver_inputs)
            {
                if (const auto invalid = movingInputEndpointFailure(movingInputTasks(*member));
                    !invalid.empty())
                    return fail(invalid);
            }
        }
        // The current driver site and the fixed retrace after a move each get this allowance.
        constexpr size_t occupied_input_scan_budget = 2 * moving_trace_budget;
        const bool profile_source = routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name);
        const bool feedback = active_driver && !occupied_landing_probe_work &&
            (!fixed_endpoints || (placement_search == DriverPlacementSearch::held_endpoints &&
                                  moving_input_cells.contains(movingPlacementTarget(task.to))));
        if (feedback && profile_source)
            std::cout << std::format("MOVING_FEEDBACK net=\"{}\" driver=({},{})/{} sink=({},{})/{}\n",
                task.net_name, source->tile->coord.x, source->tile->coord.y, source->pos,
                task.to->tile->coord.x, task.to->tile->coord.y, task.to->pos);
        const bool probe_existing_site = placement_search == DriverPlacementSearch::current_site_probe;
        const bool required_by_enclosing_move = (reconnect_driver_inputs || probe_existing_site) &&
                                                enclosingMoveUsesPlacementFrom(*this, cluster);
        const bool keep_driver_placement = !reconnect_driver_inputs || required_by_enclosing_move;
        // Apply the same distinction between fixed and previously admitted placements.
        // Called when driverMoving() selects a search for the current driver cluster.
        const bool fixed_cluster_member = std::ranges::any_of(cluster, [](const rtl::Inst *member)
        {
            return member->outline.fixed && !member->pnr_completed && !member->pnr_reopened;
        });
        const bool fixed_driver = keep_driver_placement || fixed_cluster_member;
        const bool after_sibling = placement_search == DriverPlacementSearch::displaced_fanout_after_sibling;
        const bool displaced_probe = after_sibling ||
            placement_search == DriverPlacementSearch::displaced_output_probe;
        // The sink of the enclosing Trunk can also drive an input of the newly placed driver.
        const auto *parent = active_route_request ? active_route_request->previous : nullptr;
        const bool return_to_driver = displaced_probe && parent && parent->request.from == task.to &&
            parent->request.to == task.from;
        // A single downstream route can justify a longer proof for the first sibling.
        // After rebuilding a sibling, reserve that work for sinks with large Fanouts.
        const bool preserve_fanouts = displaced_probe && drivesAtLeast(task.to, after_sibling ? large_fanout : 1);
        if (displaced_probe || required_by_enclosing_move || feedback)
        {
            // A held driver cannot move closer. When the parent is placing
            // the sink, it also needs time to try the next position.
            placement_scan.free = moving_trace_budget / 2;
            placement_scan.occupied = preserve_fanouts ? moving_trace_budget : 2 * initial_moving_placement_states;
            // A trunk already tried the forward search and mapped Takeoffs.
            // Check its Landing briefly before displacing another cell.
            if (displaced_probe && !task.fanout)
            {
                // Moving the other end of a feedback connection would undo the trunk just proved.
                // Let the free return use a full root budget before considering that relocation.
                placement_scan.free = return_to_driver ? moving_trace_budget : initial_moving_placement_states;
                placement_scan.occupied = initial_moving_placement_states;
            }
        }
        // Neither endpoint can move in this call. Leave time for the enclosing
        // move to try a different site if occupied Landings cannot connect.
        if (placement_search == DriverPlacementSearch::held_endpoints && task.fanout &&
            !occupied_landing_probe_work)
            placement_scan.occupied = 2 * initial_moving_placement_states;
        const bool probe_movable_input = probe_existing_site && !fixed_cluster_member &&
            !required_by_enclosing_move && moving_input_cells.contains(movingPlacementTarget(task.to));
        const bool short_input_probe = probe_movable_input && cluster.size() == 1 &&
            !drivesAtLeast(source, large_fanout);
        if (probe_existing_site)
        {
            placement_scan.free = std::min(placement_scan.free, initial_moving_placement_states);
            // Try other occupied entries before displacing a held sink's input driver.
            const size_t occupied_limit = probe_movable_input ? occupied_input_scan_budget : initial_moving_placement_states;
            placement_scan.occupied = std::min(placement_scan.occupied, occupied_limit);
        }
        const bool held_placement = fixed_endpoints || (fixed_driver && !can_move_sink);
        bool finished_reached_driver = false;
        bool try_sink_after_refusal = false;
        bool retry_extra_cuts = false;
        bool placement_depth_exhausted = false;
        bool leased_retraced_path = false;
        RouteSearchBudget::NodeProbeTimer scan_timer;
        // Honor cancellation observed in nested routing before sampling another batch of driver probes.
        // Called by stop_backward(), stop_scan(), candidate_positions() and placement_probe().
        const auto scan_cancelled = [&]
        {
            return placement_depth_exhausted || route_stage_failed || InputRepairBudget::stopped() ||
                   ((route_stage_deadline_expired || route_stage_watchdog_expired || scan_timer.due()) &&
                    routeStageSearchCancelled());
        };
        // Stop an exhausted held proof so the caller can try a different enclosing placement.
        // Called by search_trunk() and the placement retries in driverMoving().
        const auto stop_backward = [&]
        {
            return scan_cancelled() || (held_placement && held_takeoff_work_left == 0) ||
                   try_sink_after_refusal || finished_reached_driver || leased_retraced_path;
        };

        Tile *old_tile = &*source->tile;
        Coord old_coord = old_tile->coord;
        int old_pos = source->pos;
        const Coord trace_origin = search_origin ? search_origin->first : old_coord;
        const bool prioritize_placed_driver =
            fixed_driver || !search_origin || *search_origin == std::pair{old_coord, old_pos};
        uintptr_t source_cluster_key = movingClusterKey(source);
        const bool selected_debug_source = routeTaskDebugMatches(task);
        const auto debug_source = [&]()
        { return selected_debug_source || route_deadline_diagnostics; };
        if (debug_source())
        {
            logRouteTaskDecision("source.reverse.begin", task);
        }

        std::vector<Wire> *existing_route =
            findBoundRoute(task.net, task.from, task.to, task.from_port,
                           task.to_port, task.net_name);
        BackwardTakeoffStateView route_first_states;
        auto state_for = [&](Tile *tile) -> CBState &
        {
            return route_first_states.try_emplace(tile, tile->cb).first->second;
        };

        auto owned_only_by_existing =
            [&](Tile &tile, fpga::CBNodeNameType type, int node)
        {
            if (!existing_route || node < 0)
            {
                return false;
            }

            std::vector<fpga::NetRouteRef> owners =
                fpga::findNetOwnersByNode(tile, type, node, false);
            return owners.empty() ||
                   std::all_of(
                       owners.begin(), owners.end(),
                       [&](const auto &owner)
                       {
                           return owner.net &&
                                  owner.binding_index <
                                      owner.net->routes.size() &&
                                  fpga::routeBindingStorage(
                                      owner.net->routes[owner.binding_index]) ==
                                      existing_route;
                       });
        };

        auto clear_owned_node =
            [&](Tile *tile, fpga::CBNodeNameType type, int node)
        {
            if (!tile || !owned_only_by_existing(*tile, type, node))
            {
                return;
            }

            NodeMask keep = ~(NodeMask{0, 1} << node);
            CBState &view = state_for(tile);
            switch (type)
            {
            case fpga::CB_NODE_LOCAL:
                view.local_busy.nodes &= keep;
                break;
            case fpga::CB_NODE_JOINT:
                view.joint_busy.nodes &= keep;
                break;
            case fpga::CB_NODE_SRC:
                view.src_busy.nodes &= keep;
                break;
            case fpga::CB_NODE_DST:
                view.dst_busy.nodes &= keep;
                break;
            case fpga::CB_NODE_JUMP:
                // Generic name-only jump identities do not identify a lease
                // namespace.
                break;
            }

        };

        auto project_existing_route = [&]
        {
            route_first_states.clear();
            if (!existing_route)
                return;
            for (const Wire &fragment : *existing_route)
            {
                if (fragment.type == Wire::WIRE_CROSSBAR)
                {
                    Tile *from_tile =
                        fpga->getTile(fragment.from.x, fragment.from.y);
                    Tile *anchor_tile =
                        fpga->getTile(fragment.to.x, fragment.to.y);
                    if (!fragment.shared)
                    {
                        clear_owned_node(from_tile, fpga::CB_NODE_SRC,
                                         fragment.jump);
                        clear_owned_node(from_tile, fpga::CB_NODE_JOINT,
                                         fragment.joint);
                        clear_owned_node(from_tile, fpga::CB_NODE_JOINT,
                                         fragment.joint2);
                        clear_owned_node(from_tile,
                                         fragment.pos == 0 ? fpga::CB_NODE_LOCAL
                                                           : fpga::CB_NODE_DST,
                                         fragment.local);
                    }

                    if (fragment.owns_anchor)
                    {
                        clear_owned_node(anchor_tile, fpga::CB_NODE_DST,
                                         fragment.dst);
                    }

                }

                else if (fragment.type == Wire::WIRE_ROUTE_EDGE &&
                         !fragment.shared)
                {
                    // The first typed edge of a retained island can own its
                    // input without a preceding JUMP to expose that node.
                    if (fragment.owns_from)
                        clear_owned_node(fpga->getTile(fragment.from.x, fragment.from.y),
                                         static_cast<fpga::CBNodeNameType>(fragment.from_node_type),
                                         fragment.from_node);
                    Tile *to_tile = fpga->getTile(fragment.to.x, fragment.to.y);
                    clear_owned_node(to_tile,
                                     static_cast<fpga::CBNodeNameType>(
                                         fragment.to_node_type),
                                     fragment.to_node);
                }

            }

        };

        // Expose exclusively owned nodes of the active route in the temporary Backward view.
        // Called by route_from_sink() in driverMoving() before searching for a driver placement.
        project_existing_route();
        Tile *selected_resource = nullptr;
        int selected_pos = -1;
        // Skip a refused path for its exact driver slot even after restoring that placement.
        // Called by visitBackwardTraceToTakeoff() on open and fixed driver retries.
        const TakeoffPathAccept accept_new_route = [&](std::span<const Wire> route)
        {
            Tile *resource = selected_resource ? selected_resource : old_tile;
            const int pos = selected_resource ? selected_pos : old_pos;
            const bool accepted = std::ranges::none_of(rejected_routes, [&](const auto &rejected)
            {
                return rejected.resource == resource && rejected.pos == pos &&
                    samePhysicalPath(rejected.fragments, route);
            });
            if (!accepted && profile_source)
                PNR_LOG1("ROUT", "MOVING_TRUNK_SKIP_REJECTED_ROUTE net='{}' resource=({},{})/{} depth={}",
                         task.net_name, resource->coord.x, resource->coord.y, pos, route_detail::routeSearchDepth(route));
            return accepted;
        };
        std::vector<fpga::ElementPackingChoice> selected_placements;
        std::string last_probe_failure;
        int search_distance = routeDistance(old_coord, task.to->tile->coord);
        int reverse_radius = std::max(12, search_distance + 12);
        BackwardTakeoffRoute backward_route;
        std::optional<TrunkLanding> occupied_landing;
        bool prefer_free_takeoff_to_occupied_landing = false;
        size_t single_endpoint_work_left = 2 * full_search_states_per_hop;
        bool selected_local_path = false;
        bool proved_placed_takeoff = false;
        const size_t driver_step = fastSearchStep(old_coord, task.to->tile->coord);
        size_t placement_fragments = 0;
        size_t placement_depth = 0;
        size_t fixed_retry_depth = 0;
        bool placement_used_wider_corridor = false;
        size_t reverse_expanded = 0;
        size_t reverse_incoming_edges = 0;
        size_t reverse_near_source_edges = 0;
        size_t reverse_probe_calls = 0;
        size_t reverse_tile_visit_rejects = 0;
        bool trunk_scan_limit_reached = false;
        bool free_terminal_ingress = false;
        size_t candidate_tiles_probed = 0;
        size_t candidate_positions_found = 0;

        // Keep failed endpoint choices local to this fixed driver placement. A new STEP
        // may extend an unfinished path, but must not repeat a rejected replacement.
        absl::flat_hash_map<Tile *, NodeMask> refused_departures;
        std::function<bool(const BackwardTakeoffRoute &, const TrunkLanding *)> finish_fixed_occupied;
        // Install one slot and finish its incident routes before returning to the active trace.
        // Called by the physical Takeoff and local Landing candidate probes.
        const auto finish_reached_position = [&](const BackwardTakeoffRoute &trunk,
                                                  const TrunkLanding *landing, bool local, bool wider)
        {
            if (trunk.used_fixed_takeoff)
            {
                selected_resource = old_tile;
                selected_pos = old_pos;
                selected_placements.clear();
                for (auto *member : packing_order)
                    selected_placements.push_back({member, member->pos});
            }
            if (!selected_resource || stop_backward())
                return false;
            const bool current_site = selected_resource == source->tile.peer &&
                std::ranges::all_of(selected_placements, [&](const auto &choice)
                {
                    return choice.inst->tile.peer == selected_resource && choice.inst->pos == choice.pos;
                });
            if (current_site && tried_current_site)
                return false;
            ReachedDriverPlacement candidate{selected_resource, selected_pos, selected_placements,
                                             trunk, landing, fixed_scan, rejected_landing_cuts,
                                             local, wider, current_site && !trunk.used_fixed_takeoff,
                                             finish_candidate};
            const auto position = placementKey(candidate.resource->coord, candidate.pos);
            if (!routeSearchHasStackRoom())
            {
                move_tried_placements[source_cluster_key].push_back(position);
                return false;
            }
            // Fixed-site routing and the selected driver's own retrace are not new placements.
            const bool trial = finish_candidate && reconnect_driver_inputs;
            // With the sink held, leave the last trial for the slot that connected
            // before child moves were allowed. A visit earlier in this pass counts.
            if (trial && !can_move_sink && finish_candidate->child_pass && finish_candidate->preferred_site)
            {
                if (position == *finish_candidate->preferred_site)
                    finish_candidate->preferred_site.reset();
                else if (MovingRollback::remainingPlacements(moving_depth_limit) == 1)
                    return false;
            }

            if (trial && !MovingRollback::beginPlacement(moving_depth_limit))
            {
                placement_depth_exhausted = true;
                return false;
            }
            // Only hand off a driver registered by this search. A feedback
            // connection must leave its enclosing move in charge of the inputs.
            if (!active_driver)
                moving_input_cells.erase(source);
            const on_return restore([&]
            {
                if (!active_driver)
                    moving_input_cells.insert(source);
            });
            MovedRouteConnections incident;
            std::vector<Wire> candidate_trace;
            MovingRollback::trying(trunk.fragments);
            bool moved = false;
            std::string installation_reason;
            // Either an occupied Takeoff or an occupied Landing can fail replacement.
            // On the second pass leave retrace work for the next driver slot.
            const bool continue_after_refusal = can_move_sink && trial && finish_candidate->child_pass &&
                                                (landing || trunk.takeoff_needs_preemption);
            const size_t reserved = continue_after_refusal && fixed_scan.occupied > moving_trace_budget
                ? fixed_scan.occupied - moving_trace_budget : 0;
            fixed_scan.occupied -= reserved;
            const bool installed = driverMoving(task, &installation_reason, released_prefixes, &moved,
                candidate_retryable, incident, false, placement_search, candidate_trace,
                nullptr, nullptr, &candidate);
            fixed_scan.occupied += reserved;
            if (!installed && fail_reason)
                *fail_reason = installation_reason;
            if (profile_source)
                std::cout << std::format("MOVING_DRIVER_SITE net=\"{}\" site=({},{})/{} installed={} occupied_landing={} replacement_refused={} movable_sink={}\n",
                    task.net_name, candidate.resource->coord.x, candidate.resource->coord.y, candidate.pos,
                    installed, landing != nullptr, candidate.replacement_refused, can_move_sink);
            if (!installed && !current_site)
                MovingRollback::rejectDriver();
            if (installed && (!finish_candidate || !reconnect_driver_inputs))
            {
                if (source_moved)
                    *source_moved |= moved;
                connections = std::move(incident);
                finished_reached_driver = true;
                return true;
            }
            // An occupied Landing can come after every free one. Remember the
            // first installed slot so a failed input can try it with child moves.
            if (installed && moved && landing && !can_move_sink && !finish_candidate->child_pass &&
                !finish_candidate->preferred_site)
                finish_candidate->preferred_site = position;
            finished_reached_driver = installed && finish_candidate->reconnect(incident);
            if (finished_reached_driver && source_moved)
                *source_moved |= moved;
            if (!finished_reached_driver)
            {
                if (trial)
                {
                    const auto &reason = installed && fail_reason ? *fail_reason : installation_reason;
                    rememberFailureDecision(std::format(
                        "MOVING_DRIVER_REJECT net=\"{}\" site=({},{})/{} phase={} reason=\"{}\"",
                        task.net_name, candidate.resource->coord.x, candidate.resource->coord.y,
                        candidate.pos, installed ? "reconnect" : "install", reason));
                }
                // Restoring binding storage may have invalidated the old vector address.
                existing_route = findBoundRoute(task.net, task.from, task.to, task.from_port,
                                               task.to_port, task.net_name);
                if (installed)
                {
                    if (current_site)
                        rememberFailureDecision(std::format("MOVING_DRIVER_RESUME net=\"{}\" current_site=true",
                                                            task.net_name));
                }
                placement_depth_exhausted = trial && !MovingRollback::canMove(moving_depth_limit);
                tried_current_site |= moved || (current_site && installed);
                if (!current_site || installed)
                {
                    auto &positions = move_tried_placements[source_cluster_key];
                    if (std::ranges::find(positions, position) == positions.end())
                        positions.push_back(position);
                }
                else if (!trunk.fragments.empty())
                {
                    rejected_routes.push_back({candidate.resource, candidate.pos, trunk.fragments});
                    if (probe_existing_site && candidate.replacement_refused)
                        last_placement_trace = trunk.fragments;
                }
                // Give the sink a chance on the first pass. With child moves
                // enabled, let the active backward trace try the next slot.
                try_sink_after_refusal = !continue_after_refusal && can_move_sink && landing && candidate.replacement_refused &&
                    (!task.to->outline.fixed || task.to->pnr_completed || task.to->pnr_reopened);
                retry_extra_cuts |= continue_after_refusal && candidate.replacement_refused;
                if (current_site && landing && candidate.replacement_refused)
                {
                    auto cuts = trunkLandingCuts(*landing);
                    if (!landing_cut_was_rejected(cuts))
                        rejected_landing_cuts.push_back(std::move(cuts));
                }
            }
            return finished_reached_driver;
        };

        struct CandidatePosition
        {
            Tile *tile = nullptr;
            int source_pos = -1;
            int endpoint_pos = -1;
            std::vector<fpga::ElementPackingChoice> placements;
            bool original_placement = false;
            std::unique_ptr<DriverInputRefusal> refusal{};
        };

        // Check local Landing or search for a trunk from a legal driver placement.
        // Called by driverMoving() before relocating either endpoint and before leasing a moved trunk.
        // Trace from the fixed sink toward the driver's inputs and validate each placement in the trace.
        // Called by driverMoving() and the fixed driver validation below.
        const auto search_trunk = [&](bool fixed_placement,
                                      std::span<rtl::Inst *const> detached_cluster = {},
                                      bool local_landing_only = false)
        {
            const auto started = profile_source ? scalepnr::ElapsedClock::now()
                                                : scalepnr::ElapsedClock::time_point{};
            // Report the complete search time, including packing checks outside each reverse scan.
            // Called on return from search_trunk().
            const on_return report_time([&]
            {
                if (profile_source && !route_stage_failed)
                    PNR_LOG1("ROUT", "MOVING_TRUNK_SEARCH net='{}' fixed_placement={} local_only={} elapsed_us={} success={}",
                        task.net_name, fixed_placement, local_landing_only,
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            scalepnr::ElapsedClock::now() - started).count(),
                        backward_route.success);
            });
            const bool retracing_free_placement = fixed_placement && backward_route.success &&
                !backward_route.takeoff_needs_preemption && !occupied_landing;
            const bool retracing_occupied_endpoints = fixed_placement &&
                backward_route.success && backward_route.takeoff_needs_preemption &&
                backward_route.source_tile && occupied_landing && !backward_route.fragments.empty();
            // Identify a placement whose occupied Takeoff and Landing use the same JUMP.
            // Called by search_trunk() before clearing the tentative route for a fixed retrace.
            const bool shared_endpoint_jump = [&]
            {
                if (!retracing_occupied_endpoints)
                    return false;
                const auto &first = backward_route.fragments.front();
                const auto &landing = *occupied_landing;
                const auto &takeoff_joints = backward_route.source_tile->cb.joint_busy.nodes;
                return first.type == Wire::WIRE_CROSSBAR && first.pos == ROUTE_POS_SOURCE &&
                    first.to == landing.ingress.tile->coord && first.dst == landing.ingress.dst &&
                    !takeoff_joints.testBit(first.joint) && !takeoff_joints.testBit(first.joint2) &&
                    std::ranges::none_of(landing.ingress.nodes, [](const auto &node)
                    {
                        return node.type != CB_NODE_DST &&
                            RouteEndpoints::terminalMask(*node.tile, node.type).testBit(node.node);
                    }) &&
                    (!landing.incoming_cut || (landing.incoming_cut->tile == first.from &&
                                                landing.incoming_cut->node == first.jump));
            }();
            // Keep the placement arrival and pin available for the active fixed retrace.
            // Called by search_trunk() before clearing the tentative route and its Landing.
            const auto placement_landing = [&]() -> std::optional<BackwardTerminalIngress>
            {
                if (!fixed_placement || fixed_retry_depth || !occupied_landing ||
                    !placement_depth)
                    return std::nullopt;
                const auto &ingress = occupied_landing->ingress;
                return BackwardTerminalIngress{ingress.tile, ingress.dst, ingress.pin, {}, {}};
            }();
            prefer_free_takeoff_to_occupied_landing |= retracing_occupied_endpoints && !shared_endpoint_jump;
            backward_route = {};
            occupied_landing.reset();
            if (!fixed_placement)
            {
                selected_local_path = false;
                proved_placed_takeoff = false;
                placement_used_wider_corridor = false;
            }
            auto &scan = fixed_placement ? fixed_scan : placement_scan;
            const size_t initial_depth = fixed_placement ? fixed_retry_depth :
                last_placement_trace.empty() ? 0 : route_detail::routeSearchDepth(last_placement_trace) + 1;
            auto &free_scan_work = scan.free;
            auto &occupied_scan_work = occupied_landing_probe_work ? *occupied_landing_probe_work : scan.occupied;
            if (occupied_landing_probe_work)
                free_scan_work = 0;
            trunk_scan_limit_reached = free_scan_work == 0 ||
                                      (route_preemption_enabled && occupied_scan_work == 0);
            Tile *driver_resource = fixed_placement ? selected_resource : old_tile;
            std::unordered_map<Tile *, std::vector<CandidatePosition>>
                candidates_by_route_tile;
            std::optional<fpga::PinLookupCache> pin_lookup_cache;
            if (!fpga::PinLookupCache::active() &&
                !std::getenv("SCALEPNR_ENDPOINT_DEBUG"))
                pin_lookup_cache.emplace();

            std::vector<FixedDriverTakeoff> placed_takeoffs;
            // A placement left by the held pass is eligible in the new trace.
            // Only the original placement gets the early mapped Takeoff probes.
            if ((fixed_placement || (prioritize_placed_driver && !tried_current_site)) &&
                std::ranges::all_of(cluster, [&](const rtl::Inst *member)
                {
                    return member->tile.peer == driver_resource && member->pos >= 0;
                }))
            {
                for (Tile *tile : routeTileCandidates(*task.from, task.from_port, true))
                {
                    NodeMask locals = routeTileEndpointNodes(*tile, *task.from, task.from_port, true);
                    NodeMask foreign_locals;
                    locals.for_each_set_bit([&](int local)
                    {
                        if (sourceLocalOwnedByDifferentEndpoint(*tile, local, *task.from,
                                                                task.from_port, task.net))
                            foreign_locals.setBit(local);
                        return false;
                    });
                    locals &= ~foreign_locals;
                    if (locals != NodeMask{})
                        placed_takeoffs.push_back({tile, locals});
                }

            }
            const auto fixed_takeoffs = fixed_driver || fixed_placement
                ? std::span<const FixedDriverTakeoff>{placed_takeoffs}
                : std::span<const FixedDriverTakeoff>{};
            size_t wider_placed_landing_work = 2 * initial_moving_placement_states;
            using TakeoffPreviewKey = std::tuple<std::pair<int, int>, std::pair<int, int>,
                int, int, int, int, int, bool, unsigned>;
            absl::flat_hash_set<TakeoffPreviewKey> refused_takeoffs;
            auto preview_revision = fpga::routeMutationRevision();
            size_t reused_preview_count = 0;
            const bool retracing_held_sink = fixed_placement && !can_move_sink &&
                (held_placement || moving_input_cells.contains(movingPlacementTarget(task.to)));
            // Reuse a declined Takeoff preview while retracing a fixed driver to a held sink.
            // Called by placement_probe() and run_backward() when different Landings reach that Takeoff.
            const auto preview_takeoff = [&](const Wire &first, bool traced_anchor, bool preview_placement)
            {
                std::vector<fpga::RouteCutNode> released;
                const auto preview = [&]
                {
                    return preemptTakeoff(this, first, task, true, &released,
                                          preview_placement, traced_anchor, {}, detached_cluster);
                };
                if (!retracing_held_sink)
                    return preview();
                const auto *departure = fpga->getTile(first.from.x, first.from.y);
                const auto *arrival = fpga->getTile(first.to.x, first.to.y);
                if (!departure || !arrival)
                    return preview();
                const bool busy_src = departure->cb.src_busy.nodes.testBit(first.jump);
                const bool busy_dst = !traced_anchor && arrival->cb.dst_busy.nodes.testBit(first.dst);
                if (!busy_src && !busy_dst)
                    return preview();
                const auto revision = fpga::routeMutationRevision();
                if (revision != preview_revision)
                {
                    refused_takeoffs.clear();
                    preview_revision = revision;
                }
                // The reverse and forward traces can hold temporary JOINTs or the arrival.
                const unsigned occupied = busy_src | (busy_dst << 1) |
                    (departure->cb.joint_busy.nodes.testBit(first.joint) << 2) |
                    (departure->cb.joint_busy.nodes.testBit(first.joint2) << 3);
                const TakeoffPreviewKey key{{first.from.x, first.from.y}, {first.to.x, first.to.y},
                    first.local, first.jump, first.dst, first.joint, first.joint2, preview_placement, occupied};
                if (refused_takeoffs.contains(key))
                {
                    ++reused_preview_count;
                    return false;
                }
                if (preview())
                    return true;
                // Only a JOINT-only cut can use the local Const replacement path.
                if (!routeStageSearchCancelled())
                    refused_takeoffs.insert(key);
                return false;
            };

            Coord source_hint = fixed_placement ? driver_resource->coord : trace_origin;
            std::optional<RoutePlacementBounds> input_bounds;
            if (!fixed_placement && !fixed_driver)
            {
                std::optional<Coord> held_input;
                int64_t total_x = 0, total_y = 0, drivers = 0;
                for (const auto &input : movingInputTasks(*source))
                {
                    if (!input.from || !input.from->tile.peer || !input.net || input.net->distributed_source)
                        continue;
                    const auto at = input.from->tile->coord;
                    if ((input.from == task.to && can_move_sink && finish_candidate && finish_candidate->child_pass) ||
                        (!moving_input_cells.empty() &&
                         enclosingMoveUsesPlacementFrom(*this, strictMoveCluster(input.from))))
                    {
                        held_input = at;
                        break;
                    }
                    if (!input_bounds)
                        input_bounds.emplace(at, at);
                    input_bounds->minimum.x = std::min(input_bounds->minimum.x, at.x);
                    input_bounds->minimum.y = std::min(input_bounds->minimum.y, at.y);
                    input_bounds->maximum.x = std::max(input_bounds->maximum.x, at.x);
                    input_bounds->maximum.y = std::max(input_bounds->maximum.y, at.y);
                    total_x += at.x;
                    total_y += at.y;
                    ++drivers;
                }
                // Keep a feedback source first. Otherwise aim the placement trace toward
                // the inputs the driver must reconnect after leaving its original site.
                if (held_input)
                {
                    source_hint = *held_input;
                    input_bounds.emplace(*held_input, *held_input);
                }
                else
                {
                    if (drivers >= 2)
                        source_hint = {static_cast<int>(total_x / drivers), static_cast<int>(total_y / drivers)};
                    // A driver supplying an enclosing move can have other sinks to restore.
                    // The current input and sink rectangle omits those branches.
                    // Keep a short connection close to its input sources. On a long
                    // trace an outlying site can be the first usable Takeoff.
                    if (drivers < 2 || moving_input_cells.contains(movingPlacementTarget(task.to)) ||
                        !withinSearchWindow(trace_origin, task.to->tile->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
                        input_bounds.reset();
                }
            }
            const auto targets = routeTileCandidates(*task.to, task.to_port, false, &source_hint);
            for (Tile *target_tile : targets)
            {
                if (!target_tile)
                {
                    continue;
                }

                NodeMask pin_nodes = routeTileInputNodes(
                    *target_tile, *task.to, task.to_port);
                if (!fixed_placement)
                {
                    selected_resource = nullptr;
                    selected_pos = -1;
                }
                // The existing packed position is globally preferable to
                // relocation. Probe it as soon as its attached route tile
                // reaches the reverse walk.
                auto current_placement_probe =
                    [&](Tile &route_tile, int src,
                        BackwardTakeoffChoice &choice)
                {
                    choice.counts_toward_probe_limit = false;
                    if (fixed_placement || tried_current_site)
                        return false;
                    bool owns_old_resource =
                        &route_tile == old_tile ||
                        std::find(
                            route_tile.attached_resource_tiles.begin(),
                            route_tile.attached_resource_tiles.end(),
                            old_tile) !=
                            route_tile.attached_resource_tiles.end();
                    if (!owns_old_resource || !task.from->tile.peer ||
                        &*task.from->tile != old_tile ||
                        task.from->pos < 0 || source->pos < 0)
                    {
                        return false;
                    }

                    std::vector<fpga::ElementPackingChoice> placements;
                    placements.reserve(cluster.size());
                    // Replacing a retained trunk can repack this same placement.
                    // Its dedicated inputs must be installed before their mux.
                    for (rtl::Inst *member : packing_order)
                    {
                        if (!member || !member->tile.peer ||
                            &*member->tile != old_tile || member->pos < 0)
                        {
                            return false;
                        }

                        placements.push_back({member, member->pos});
                    }

                    BackwardTakeoffChoice current_takeoff;
                    if (!routeOutTry(*task.from, *old_tile, task.from->pos,
                                     task.from_port, route_tile, src,
                                     current_takeoff, &last_probe_failure,
                                     nullptr))
                    {
                        choice = current_takeoff;
                        return false;
                    }

                    selected_resource = old_tile;
                    selected_pos = source->pos;
                    selected_placements = std::move(placements);
                    choice = current_takeoff;
                    return true;
                };

                // Cache legal driver packings that still need an output check on this pass.
                // Called by placement_probe(), try_local_driver() and trace_placements().
                auto candidate_positions = [&](Tile &route_tile)
                    -> std::vector<CandidatePosition> &
                {
                    auto [known, inserted] =
                        candidates_by_route_tile.try_emplace(&route_tile);
                    if (inserted && fixed_placement)
                    {
                        if (std::ranges::any_of(fixed_takeoffs, [&](const FixedDriverTakeoff &takeoff)
                            { return takeoff.tile == &route_tile; }))
                            known->second.push_back({selected_resource, selected_pos,
                                                     task.from->pos, selected_placements});
                        return known->second;
                    }
                    if (inserted)
                    {
                        std::vector<Tile *> resource_candidates;
                        auto append_resource = [&](Tile *candidate)
                        {
                            if (candidate &&
                                std::find(resource_candidates.begin(),
                                          resource_candidates.end(),
                                          candidate) ==
                                    resource_candidates.end())
                            {
                                resource_candidates.push_back(candidate);
                            }

                        };

                        append_resource(&route_tile);
                        for (Tile *attached :
                             route_tile.attached_resource_tiles)
                        {
                            append_resource(attached);
                        }

                        for (Tile *candidate : resource_candidates)
                        {
                            if (scan_cancelled())
                            {
                                break;
                            }

                            ++candidate_tiles_probed;
                            if (auto *trace =
                                    fpga::RouteSearchTrace::current)
                                trace->stream()
                                    << "SOURCE_PACKING_PREVIEW tile=("
                                    << candidate->coord.x << ','
                                    << candidate->coord.y << ")\n";
                            if (candidate == old_tile && !tried_current_site)
                            {
                                std::vector<fpga::ElementPackingChoice>
                                    placements;
                                bool complete = true;
                                for (rtl::Inst *member : packing_order)
                                {
                                    if (!member || !member->tile.peer ||
                                        &*member->tile != candidate ||
                                        member->pos < 0)
                                    {
                                        complete = false;
                                        break;
                                    }

                                    placements.push_back(
                                        {member, member->pos});
                                }

                                if (complete && task.from->tile.peer &&
                                    &*task.from->tile == candidate &&
                                    task.from->pos >= 0 && source->pos >= 0)
                                {
                                    ++candidate_positions_found;
                                    known->second.push_back(
                                        {candidate, source->pos,
                                         task.from->pos,
                                         std::move(placements), true});
                                }

                            }

                            // The current lane has first priority. Other movable lanes in
                            // the same resource Tile can expose a different output LOCAL.
                            if (keep_driver_placement || (candidate == old_tile && fixed_driver) ||
                                !candidate || !candidate->tile_type || candidate->tile_type->elements.empty())
                            {
                                continue;
                            }

                            struct SavedPlacement
                            {
                                rtl::Inst *inst = nullptr;
                                Referable<Tile> *tile = nullptr;
                                Coord coord;
                                int pos = -1;
                            };

                            const int current_endpoint_pos = task.from->pos;
                            std::vector<SavedPlacement> saved;
                            saved.reserve(cluster.size());
                            for (rtl::Inst *member : cluster)
                            {
                                saved.push_back({member, member->tile.peer,
                                                 member->coord,
                                                 member->pos});
                                member->tile.clear();
                                member->pos = -1;
                            }

                            if (candidate == old_tile)
                                candidate->invalidatePlacementCaches();
                            fpga::ElementPackingPreview preview(*candidate);
                            for (int endpoint_pos :
                                 candidate->candidatePositions(task.from))
                            {
                                if (candidate == old_tile && endpoint_pos == current_endpoint_pos)
                                    continue;
                                const auto checkpoint = preview.checkpoint();
                                const fpga::ElementPackingChoice endpoint{
                                    task.from, endpoint_pos};
                                // A driver with dedicated inputs can only be
                                // admitted after its upstream members are packed.
                                if (!movingPackingFits(*candidate, preview, packing_order,
                                                       0, {}, &endpoint, true))
                                {
                                    if (debug_source())
                                        PNR_LOG1(
                                            "ROUT",
                                            "source packing reject: "
                                            "net='{}' resource=({},{})/{} "
                                            "reason=cluster_conflict",
                                            task.net_name,
                                            candidate->coord.x,
                                            candidate->coord.y,
                                            endpoint_pos);
                                    continue;
                                }

                                std::vector<fpga::ElementPackingChoice> placements;
                                placements.reserve(packing_order.size());
                                for (auto *member : packing_order)
                                    placements.push_back({member, member->pos});

                                // The held pass proved this exact packing cannot restore
                                // its output tree before any neighbor can move. Keep it out
                                // of the cached positions for every Takeoff on this Tile.
                                if (finish_candidate && finish_candidate->rejected(candidate, placements))
                                {
                                    preview.rollback(checkpoint);
                                    continue;
                                }

                                auto source_choice = std::find_if(
                                    placements.begin(), placements.end(),
                                    [&](const fpga::ElementPackingChoice
                                            &choice)
                                    { return choice.inst == source; });
                                bool complete_cluster =
                                    pnr::routeFirstClusterPlacementComplete(
                                        cluster, placements,
                                        [](const fpga::ElementPackingChoice
                                               &choice)
                                        { return choice.inst; });
                                if (complete_cluster &&
                                    source_choice != placements.end() &&
                                    !placementWasTried(
                                        move_tried_placements
                                            [source_cluster_key],
                                        candidate->coord,
                                        source_choice->pos))
                                {
                                    ++candidate_positions_found;
                                    known->second.push_back(
                                        {candidate, source_choice->pos,
                                         endpoint_pos, placements});
                                }

                                else if (debug_source())
                                {
                                    PNR_LOG1(
                                        "ROUT",
                                        "source packing reject: net='{}' "
                                        "resource=({},{})/{} reason={}",
                                        task.net_name, candidate->coord.x,
                                        candidate->coord.y, endpoint_pos,
                                        !complete_cluster ||
                                                source_choice ==
                                                    placements.end()
                                            ? "incomplete_cluster"
                                            : "placement_already_tried");
                                }

                                preview.rollback(checkpoint);
                            }

                            for (const SavedPlacement &old : saved)
                            {
                                old.inst->tile.clear();
                                if (old.tile)
                                {
                                    old.inst->tile.set(old.tile);
                                }

                                old.inst->coord = old.coord;
                                old.inst->pos = old.pos;
                            }

                        }

                    }

                    return known->second;
                };

                // Exclude slots tried since their packing preview in the current pass.
                // Called by placement_probe() and try_local_driver() before checking the route.
                const auto position_available = [&](const CandidatePosition &position)
                {
                    // A rejected move can retire the original slot after this Tile was cached.
                    // Offering it again would retry the same Takeoff without advancing the trace.
                    return fixed_placement ||
                        (!(position.original_placement && tried_current_site) &&
                         !placementWasTried(move_tried_placements[source_cluster_key],
                                            position.tile->coord, position.source_pos));
                };

                const BackwardTerminalIngress *projected_landing = nullptr;
                const TrunkLanding *candidate_landing = nullptr;
                std::span<const fpga::RouteCutNode> candidate_landing_cuts;
                bool allow_extra_cuts = false;
                bool skipped_extra_cuts = false;
                bool skipped_remote_site = false;
                const bool held_trunk_input = route_progress_stage == MOVING_TRUNKS_STAGE_INDEX &&
                    !can_move_sink && moving_input_cells.contains(movingPlacementTarget(task.to));
                // Preserve the feedback heading. On long traces the first useful
                // Takeoff can lie outside the rectangle, just as for input_bounds.
                auto preferred_sites = input_bounds;
                if (held_trunk_input && !fixed_placement && !fixed_driver && !preferred_sites &&
                    withinSearchWindow(trace_origin, task.to->tile->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
                    preferred_sites.emplace(trace_origin, trace_origin);
                if (preferred_sites)
                {
                    const auto at = target_tile->coord;
                    const Coord margin{route_overshoot_tiles, route_overshoot_tiles};
                    auto &[lo, hi] = *preferred_sites;
                    lo = Coord{std::min(lo.x, at.x), std::min(lo.y, at.y)} - margin;
                    hi = Coord{std::max(hi.x, at.x), std::max(hi.y, at.y)} + margin;
                }
                // Check Takeoff and simultaneous input Landing for each candidate driver slot.
                // Called by run_backward() for free placement and by its blocked Takeoff callbacks.
                auto placement_probe =
                    [&](Tile &route_tile, int src,
                        BackwardTakeoffChoice &choice,
                        Tile *takeoff_anchor = nullptr, int anchor_dst = -1,
                        bool current_only = false)
                {
                    // Numeric reverse frontiers without a packable source
                    // location are cheap skips, not failed
                    // placement/takeoff probes.
                    choice.counts_toward_probe_limit = false;
                    if (scan_cancelled())
                    {
                        return false;
                    }

                    // A direct JUMP can use the same replacement at both ends.
                    // Leave a separate occupied Takeoff for the final scan.
                    const bool direct_landing = projected_landing && projected_landing->tile == takeoff_anchor &&
                                                projected_landing->dst == anchor_dst;
                    if (projected_landing && takeoff_anchor && !direct_landing && !fixed_placement &&
                        !fixed_driver && !current_only && !allow_extra_cuts)
                    {
                        skipped_extra_cuts = true;
                        return false;
                    }

                    if (preferred_sites && !current_only && !allow_extra_cuts &&
                        !preferred_sites->contains(route_tile.coord))
                    {
                        skipped_remote_site = true;
                        return false;
                    }

                    auto &positions = candidate_positions(route_tile);

                    if (debug_source())
                    {
                        PNR_LOG1("ROUT",
                                 "source placement candidates: net='{}' "
                                 "route_tile=({},{}) "
                                 "src={} positions={}",
                                 task.net_name, route_tile.coord.x,
                                 route_tile.coord.y, src, positions.size());
                    }

                    for (CandidatePosition &candidate_pos : positions)
                    {
                        if (!candidate_pos.tile ||
                            candidate_pos.source_pos < 0 ||
                            candidate_pos.endpoint_pos < 0 ||
                            !position_available(candidate_pos))
                        {
                            continue;
                        }

                        if (current_only && (candidate_pos.tile != old_tile ||
                            candidate_pos.source_pos != old_pos ||
                            candidate_pos.endpoint_pos != task.from->pos))
                            continue;

                        if (held_trunk_input && !fixed_placement && !current_only && !allow_extra_cuts &&
                            finish_candidate && finish_candidate->child_pass && finish_candidate->preferred_site &&
                            placementKey(candidate_pos.tile->coord, candidate_pos.source_pos) != *finish_candidate->preferred_site)
                        {
                            skipped_remote_site = true;
                            continue;
                        }

                        BackwardTakeoffChoice candidate_takeoff;
                        if (!routeOutTry(
                                *task.from, *candidate_pos.tile,
                                candidate_pos.endpoint_pos, task.from_port,
                                route_tile, src, candidate_takeoff,
                                &last_probe_failure, nullptr, takeoff_anchor != nullptr))
                        {
                            if (debug_source())
                            {
                                PNR_LOG1(
                                    "ROUT",
                                    "routeDesign source takeoff candidate "
                                    "reject: "
                                    "source='{}', resource=({},{}) "
                                    "source_pos={} "
                                    "endpoint_pos={} route_tile=({},{}) "
                                    "src={} reason='{}' "
                                    "counts_toward_limit={}",
                                    task.from->makeName(FULL_NAME_LIMIT),
                                    candidate_pos.tile->coord.x,
                                    candidate_pos.tile->coord.y,
                                    candidate_pos.source_pos,
                                    candidate_pos.endpoint_pos,
                                    route_tile.coord.x, route_tile.coord.y,
                                    src, last_probe_failure,
                                    candidate_takeoff
                                        .counts_toward_probe_limit);
                            }

                            choice = candidate_takeoff;
                            continue;
                        }

                        NodeMask takeoff_locals, takeoff_joints;
                        takeoff_locals.setBit(candidate_takeoff.local);
                        takeoff_joints.setBit(candidate_takeoff.joint);
                        takeoff_joints.setBit(candidate_takeoff.joint2);
                        for (const Wire &edge : candidate_takeoff.local_edges)
                        {
                            if (edge.to_node_type == fpga::CB_NODE_LOCAL)
                                takeoff_locals.setBit(edge.to_node);
                            else if (edge.to_node_type == fpga::CB_NODE_JOINT)
                                takeoff_joints.setBit(edge.to_node);
                        }

                        // Packing choices survive several reverse paths. Check
                        // their Const inputs against the suffix leased right now.
                        if (!std::ranges::all_of(candidate_pos.placements, [&](const auto &placement)
                            {
                                return fpga::constantInputsAvailableForPlacement(
                                    *candidate_pos.tile, *placement.inst, placement.pos,
                                    route_tile, takeoff_locals, takeoff_joints);
                            }))
                        {
                            last_probe_failure = "candidate Const input blocked by trunk";
                            if (debug_source())
                                PNR_LOG1("ROUT", "source placement rejected: net='{}' resource=({},{})/{} reason='{}'",
                                    task.net_name, candidate_pos.tile->coord.x, candidate_pos.tile->coord.y,
                                    candidate_pos.source_pos, last_probe_failure);
                            continue;
                        }

                        // Several reverse paths can reach the same occupied Takeoff. Reject it
                        // before repeating the simultaneous input search for this placement.
                        if (takeoff_anchor)
                        {
                            Wire first;
                            first.from = route_tile.coord;
                            first.to = takeoff_anchor->coord;
                            first.local = candidate_takeoff.local;
                            first.jump = src;
                            first.dst = anchor_dst;
                            first.joint = candidate_takeoff.joint;
                            first.joint2 = candidate_takeoff.joint2;
                            first.pos = ROUTE_POS_SOURCE;
                            // A trace lease has no live owner. An occupied transit
                            // anchor must appear in the cut, unless exact Landing
                            // has already proved that it can release this same DST.
                            const bool traced_anchor = direct_landing ||
                                fpga::findNetOwnersByNode(
                                    *takeoff_anchor, fpga::CB_NODE_DST, anchor_dst).empty();
                            if (!preview_takeoff(first, traced_anchor, !fixed_placement))
                                continue;
                        }

                        if (!fixed_placement && !current_only)
                        {
                            PlacementLandingNodes used;
                            used[CB_NODE_LOCAL] = takeoff_locals;
                            used[CB_NODE_JOINT] = takeoff_joints;
                            used[CB_NODE_SRC].setBit(src);
                            bool skipped_transit = false;
                            const auto probe_start = profile_source ? scalepnr::ElapsedClock::now()
                                : scalepnr::ElapsedClock::time_point{};
                            size_t input_work = moving_trace_budget;
                            const bool feasible = placementInputsCanGround(
                                *this, *candidate_pos.tile, candidate_pos.placements, route_tile, &used,
                                nullptr, {}, {}, nullptr, false,
                                allow_extra_cuts ? nullptr : &skipped_transit,
                                &candidate_pos.refusal, &input_work);
                            if (profile_source)
                            {
                                const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                                    scalepnr::ElapsedClock::now() - probe_start).count();
                                if (us >= 1000 || !input_work)
                                    std::cerr << std::format(
                                        "MOVING_INPUT_CHECK site=({},{})/{} src={} cuts={} feasible={} "
                                        "states={} refusal={} crossbar=({},{}) remote={} elapsed_us={}\n",
                                        candidate_pos.tile->coord.x, candidate_pos.tile->coord.y,
                                        candidate_pos.source_pos, src, allow_extra_cuts,
                                        feasible, moving_trace_budget - input_work,
                                        static_cast<bool>(candidate_pos.refusal), route_tile.coord.x, route_tile.coord.y,
                                        candidate_pos.refusal ? candidate_pos.refusal->remote_busy.size() : 0, us);
                            }
                            if (!feasible)
                            {
                                skipped_extra_cuts |= skipped_transit;
                                last_probe_failure = "candidate inputs cannot ground together";
                                continue;
                            }
                        }

                        selected_resource = candidate_pos.tile;
                        selected_pos = candidate_pos.source_pos;
                        selected_placements = candidate_pos.placements;
                        if (debug_source())
                        {
                            PNR_LOG1("ROUT",
                                     "source placement accepted: net='{}' "
                                     "resource=({},{})/{} "
                                     "route_tile=({},{}) src={} local={}",
                                     task.net_name,
                                     candidate_pos.tile->coord.x,
                                     candidate_pos.tile->coord.y,
                                     candidate_pos.source_pos,
                                     route_tile.coord.x, route_tile.coord.y,
                                     src, candidate_takeoff.local);
                        }

                        choice = candidate_takeoff;
                        return true;
                    }

                    return false;
                };

                const NodeMask reserved = fpga::packedInputJointReservations(
                    *target_tile, task.to, task.to_port);
                // Check a zero-JUMP route through the mapped outputs of packable driver positions.
                // Called for the current placement, after the free trace, and when retracing a selected local placement.
                const auto try_local_driver = [&](bool placed_only)
                {
                    if (!target_tile->cb_type || pin_nodes == NodeMask{} || stop_backward())
                        return false;
                    // Accept the exact local route at a legal driver position.
                    // Called for a selected placement or each candidate in try_local_driver().
                    const auto connect = [&](Tile *resource, int source_pos, int endpoint_pos,
                                             std::span<const fpga::ElementPackingChoice> placements)
                    {
                        if (!resource || fpga->routeTile(*resource) != target_tile)
                            return false;
                        auto route = groundLocalTrunk(*target_tile, *resource, task,
                            endpoint_pos, pin_nodes, reserved, placements);
                        if (route.empty())
                            return false;
                        if (!fixed_placement && !placed_only)
                        {
                            PlacementLandingNodes used;
                            for (const auto &edge : route)
                            {
                                if (edge.type != Wire::WIRE_ROUTE_EDGE)
                                    continue;
                                used[edge.from_node_type].setBit(edge.from_node);
                                used[edge.to_node_type].setBit(edge.to_node);
                            }
                            if (!placementInputsCanGround(*this, *resource, placements,
                                                          *target_tile, &used, &task))
                                return false;
                        }
                        if (!fixed_placement)
                        {
                            selected_resource = resource;
                            selected_pos = source_pos;
                            selected_placements.assign(placements.begin(), placements.end());
                        }

                        selected_local_path = true;
                        backward_route.fragments = std::move(route);
                        backward_route.success = true;
                        if (!fixed_placement && finish_candidate && reconnect_driver_inputs &&
                            !finish_reached_position(backward_route, nullptr, true, false))
                        {
                            backward_route = {};
                            return false;
                        }
                        return true;
                    };
                    if (fixed_placement)
                        return connect(selected_resource, selected_pos, task.from->pos, selected_placements);
                    if (placed_only)
                    {
                        if (tried_current_site || fpga->routeTile(*old_tile) != target_tile ||
                            std::ranges::none_of(placed_takeoffs, [&](const FixedDriverTakeoff &takeoff)
                            { return takeoff.tile == target_tile; }))
                            return false;
                        std::vector<fpga::ElementPackingChoice> placements;
                        placements.reserve(packing_order.size());
                        for (auto *member : packing_order)
                            placements.push_back({member, member->pos});
                        return connect(old_tile, old_pos, task.from->pos, placements);
                    }
                    // Check each legal cluster position that can map to the sink Crossbar.
                    // Called by try_local_driver() during the placement scan.
                    return std::ranges::any_of(candidate_positions(*target_tile), [&](const CandidatePosition &candidate)
                    {
                        return position_available(candidate) &&
                               connect(candidate.tile, candidate.source_pos, candidate.endpoint_pos,
                                       candidate.placements);
                    });
                };
                if ((!fixed_placement || selected_local_path) && try_local_driver(true))
                {
                    if (debug_source() || routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
                        PNR_LOG1("ROUT", "Moving Trunks grounded without a JUMP: net='{}' Crossbar=({},{})",
                                 task.net_name, target_tile->coord.x, target_tile->coord.y);
                    return true;
                }

                if (local_landing_only)
                    continue;
                auto backward_index = backwardResolveIndex(
                    task.to->tile->coord, reverse_radius);
                const bool held_fanout_input = route_progress_stage == MOVING_DESTINATIONS_STAGE_INDEX &&
                    !can_move_sink && moving_input_cells.contains(movingPlacementTarget(task.to));
                // A nested driver must leave both Moving stages time to try other sink positions.
                // Share placement work across Landings and occupied retrace work at this sink.
                if ((held_trunk_input || held_fanout_input) && !fixed_driver && !occupied_landing_probe_work)
                {
                    if (!fixed_placement)
                        free_scan_work = std::min(free_scan_work, moving_trace_budget);
                    occupied_scan_work = std::min(occupied_scan_work, fixed_placement
                        ? occupied_input_scan_budget : 2 * initial_moving_placement_states);
                }
                const bool probe_wider_fanout_landing = held_fanout_input && !fixed_driver &&
                    !fixed_placement && !placed_takeoffs.empty();
                bool wider_anchor_seen = false;
                bool free_ingress_disconnected = false;
                // Keep a disconnected sink out of further free traces with the same leases.
                // Called before placed, wider and alternate-heading free passes.
                const auto can_trace_free = [&]
                {
                    return !free_ingress_disconnected && free_scan_work && !stop_backward();
                };
                // A new placement through a busy Landing must retrace that Landing.
                // Called by search_landing(), run_backward() and stop_scan() after nested driver attempts.
                const auto occupied_retrace_exhausted = [&]
                {
                    return !fixed_scan.allowsOccupiedLanding(fixed_driver, fixed_placement,
                                                               occupied_landing_probe_work);
                };
                // Trace one Landing and allow a free Takeoff to detour after a rejected cut.
                // Called by search_trunk() for placed probes, heading refinements, Takeoff retries and Landing alternatives.
                const auto run_backward = [&](BackwardBlockedTakeoffProbe blocked = {},
                                              const BackwardTerminalIngress *landing = nullptr,
                                              bool original_heading = false,
                                              bool occupied_phase = false,
                                              size_t expansion_limit = moving_trace_budget,
                                              bool wider_held_route = false,
                                              size_t placed_probe_limit = 0,
                                              bool bound_local_landing = false,
                                              size_t hop_limit = std::numeric_limits<size_t>::max(),
                                              size_t trace_work_limit = std::numeric_limits<size_t>::max())
                {
                    // Each scan holds one exact Landing. Reject its cut without excluding
                    // another route through the same DST and a different occupied JOINT.
                    const size_t refused_before = rejected_landing_cuts.size();
                    if (fixed_placement && candidate_landing && refused_before &&
                        landing_cut_was_rejected(candidate_landing_cuts))
                        return BackwardTakeoffRoute{};
                    // A direct free JUMP can still be checked after packing
                    // without calling the fixed-position search.
                    const bool direct_only = !fixed_scan.free && occupied_retrace_exhausted();
                    if (direct_only)
                        hop_limit = std::min<size_t>(hop_limit, 1);
                    const auto scan_started = profile_source ? scalepnr::ElapsedClock::now()
                                                             : scalepnr::ElapsedClock::time_point{};
                    auto &scan_work = occupied_phase ? occupied_scan_work : free_scan_work;
                    const bool placed_only = placed_probe_limit != 0;
                    const size_t work_limit = std::min(placed_only ? placed_probe_limit : trace_work_limit,
                                                       scan_work);
                    size_t work_left = work_limit;
                    // After a refused Takeoff, try one alternative before spending
                    // the remaining states on other Landings at the same site.
                    const bool probing_takeoff = probe_movable_input && occupied_phase &&
                                                 !landing && !fixed_placement;
                    const size_t refusals_before = rejected_routes.size();
                    // Stop the active scan when its Landing cut fails or its retrace work runs out.
                    // Called by trace_placements() and run_backward() before starting another pass.
                    const auto stop_scan = [&]
                    {
                        const bool needs_retrace = landing || (occupied_phase && !fixed_scan.free) ||
                                                   (!direct_only && !fixed_scan.free);
                        return work_left == 0 || (needs_retrace && occupied_retrace_exhausted()) ||
                            (probing_takeoff && rejected_routes.size() >= refusals_before + 2) ||
                            (fixed_placement && candidate_landing && rejected_landing_cuts.size() != refused_before) ||
                            (wider_held_route ? scan_cancelled() : stop_backward());
                    };
                    const bool held_relocation = held_fanout_input && !fixed_driver &&
                        !fixed_placement && !placed_only;
                    const bool free_return = return_to_driver && !occupied_phase;
                    // Avoid displacing a second route at the driver when the sink already
                    // needs an incoming JUMP. Keep the current STEP and state budget.
                    const bool free_takeoff_detour = prefer_free_takeoff_to_occupied_landing && !blocked && landing &&
                        candidate_landing && candidate_landing->incoming_cut && !rejected_landing_cuts.empty();
                    const RouteOvershoot overshoot{
                        .tiles = (free_return || free_takeoff_detour) ? std::max(32, held_route_overshoot_tiles) :
                            wider_held_route ? held_route_overshoot_tiles : route_overshoot_tiles,
                        .wider_anchor_seen = (held_placement || placed_only || probe_wider_fanout_landing) &&
                            !wider_held_route
                            ? &wider_anchor_seen : nullptr,
                        .held_sink = (wider_held_route || held_relocation)
                            ? std::optional{target_tile->coord} : std::nullopt,
                        .bound_local_landing = bound_local_landing};
                    const auto mapped_takeoffs = tried_current_site && !fixed_placement
                        ? std::span<const FixedDriverTakeoff>{}
                        : placed_only ? std::span<const FixedDriverTakeoff>{placed_takeoffs} : fixed_takeoffs;
                    const auto takeoffs = original_heading
                        ? std::span<const FixedDriverTakeoff>{} : mapped_takeoffs;
                    const size_t nearby_takeoff_limit = free_return ? expansion_limit :
                        placed_only && wider_held_route && !fixed_driver
                        ? expansion_limit / 2 : full_search_states_per_hop;
                    std::optional<Coord> fixed_driver_position;
                    if (mapped_takeoffs.size() == 1)
                        fixed_driver_position = mapped_takeoffs.front().tile->coord;
                    // Keep the free retrace and the feedback return independent of occupied Takeoffs.
                    if (!occupied_phase && (retracing_free_placement || free_return))
                        blocked = {};
                    FixedTakeoffPreemptionProbe fixed_preemption;
                    if (blocked && !takeoffs.empty())
                        fixed_preemption = [&](const Wire &first, bool traced_anchor)
                        { return preview_takeoff(first, traced_anchor, false); };
                    // Try the short placement depths before exploring a held Fanout's occupied entry deeply.
                    const bool prefer_shallow_placement = !fixed_driver && !fixed_placement && !placed_only &&
                        ((held_trunk_input && !occupied_phase) ||
                         (held_fanout_input && occupied_phase && landing));
                    // A free first JUMP can lead to a disconnected group of Tiles.
                    // Repeating shallow depths from the sink cannot prove that Takeoff.
                    size_t start_depth = initial_depth;
                    if (!fixed_driver && !fixed_placement && !placed_only && !occupied_phase &&
                        !original_heading && !prefer_shallow_placement && !initial_depth &&
                        expansion_limit > full_search_states_per_hop && backward_route.expansion_limit_reached)
                    {
                        // Keep nearby depths when a blocked driver reached packable sites.
                        // Otherwise start with the ordinary STEP toward the heading.
                        start_depth = backward_route.probe_calls && movingSourceNeedsRelocation(task)
                            ? placed_takeoff_probe_depth + 1 : 1;
                    }

                    const bool install_reached = fixed_placement ? static_cast<bool>(finish_fixed_occupied)
                        : occupied_phase || blocked || (finish_candidate && reconnect_driver_inputs);
                    std::vector<std::pair<Tile *, std::array<NodeMask, 4>>> released_for_trace;
                    if (install_reached)
                        for (const auto &[tile, view] : route_first_states)
                            released_for_trace.push_back({tile, {
                                tile->cb.src_busy.nodes & ~view.src_busy.nodes,
                                tile->cb.dst_busy.nodes & ~view.dst_busy.nodes,
                                tile->cb.local_busy.nodes & ~view.local_busy.nodes,
                                tile->cb.joint_busy.nodes & ~view.joint_busy.nodes}});
                    // Use current occupancy for later ingresses after a candidate leaves nested routes committed.
                    // Called by TraceRouteBackward for each complete physical path.
                    // Each projected Crossbar has its own release masks.
                    const auto try_reached_driver = [&](const BackwardTakeoffRoute &trunk)
                    {
                        const bool occupied = candidate_landing || trunk.takeoff_needs_preemption;
                        if (fixed_placement && !occupied)
                            return true;
                        if (!fixed_placement && !occupied && !reconnect_driver_inputs)
                            return true;
                        const bool finished = fixed_placement ? finish_fixed_occupied(trunk, candidate_landing)
                            : finish_reached_position(trunk, candidate_landing, false, wider_held_route);
                        if (finished)
                            return true;
                        for (const auto &[tile, released] : released_for_trace)
                        {
                            auto &view = route_first_states.at(tile);
                            view = tile->cb;
                            view.src_busy.nodes &= ~released[0];
                            view.dst_busy.nodes &= ~released[1];
                            view.local_busy.nodes &= ~released[2];
                            view.joint_busy.nodes &= ~released[3];
                        }
                        return false;
                    };
                    const TraceRouteBackward::ReachedDriver reached_driver = try_reached_driver;
                    // Require direct paths after retrace exhaustion and skip refused Landings.
                    // Called by visitBackwardTraceToTakeoff() before a physical Takeoff is accepted.
                    const TakeoffPathAccept accept_candidate_path = [&](std::span<const Wire> route)
                    {
                        if (direct_only && (route.size() < 3 || route.front().type != Wire::WIRE_CROSSBAR ||
                                            route.front().to != route.back().from))
                            return false;
                        return (candidate_landing_cuts.empty() || rejected_landing_cuts.empty() ||
                                !landing_cut_was_rejected(candidate_landing_cuts)) &&
                               accept_new_route(route);
                    };
                    // Search the same Landing and heading with the remaining scan work.
                    // Called by run_backward() before and after allowing additional endpoint cuts.
                    const auto trace_placements = [&]
                    {
                        return visitBackwardTraceToTakeoff(
                            *target_tile, pin_nodes, original_heading ? trace_origin : source_hint, backward_index,
                            [&](Tile &tile, int src, BackwardTakeoffChoice &choice)
                            {
                                return !placed_only && (current_placement_probe(tile, src, choice) ||
                                                        placement_probe(tile, src, choice));
                            },
                            stop_scan,
                            &route_first_states, debug_source() ? &std::cout : nullptr,
                            expansion_limit, [&](Tile &tile)
                            { return !placed_only && !candidate_positions(tile).empty(); },
                            RouteSearchEngine::moving_trunk, blocked, takeoffs,
                            fixed_preemption, landing, reserved,
                            held_placement && !wider_held_route ? &held_takeoff_work_left : nullptr,
                            accept_candidate_path,
                            &work_left, fixed_driver_position, overshoot, nearby_takeoff_limit,
                            hop_limit,
                            prefer_shallow_placement, start_depth,
                            install_reached ? &reached_driver : nullptr, fixed_placement);
                    };
                    skipped_extra_cuts = skipped_remote_site = false;
                    allow_extra_cuts = false;
                    auto route = trace_placements();
                    // After a refusal, try skipped slots at this depth before a longer
                    // route starts another recursive move at a different site.
                    const bool prefer_single_cut = landing && !fixed_placement && !retry_extra_cuts &&
                                                   expansion_limit < moving_trace_budget;
                    if (!route.success && !prefer_single_cut && (skipped_extra_cuts || skipped_remote_site) && !stop_scan())
                    {
                        allow_extra_cuts = true;
                        auto retry = trace_placements();
                        retry.expanded += route.expanded;
                        retry.expansions_used += route.expansions_used;
                        retry.incoming_edges += route.incoming_edges;
                        retry.source_neighborhood_edges += route.source_neighborhood_edges;
                        retry.probe_calls += route.probe_calls;
                        retry.tile_visit_reject_count += route.tile_visit_reject_count;
                        route = std::move(retry);
                    }
                    free_ingress_disconnected |= !occupied_phase && route.free_terminal_ingress_disconnected;
                    scan_work -= work_limit - work_left;
                    trunk_scan_limit_reached |= scan_work == 0;
                    reverse_expanded += route.expanded;
                    reverse_incoming_edges += route.incoming_edges;
                    reverse_near_source_edges += route.source_neighborhood_edges;
                    reverse_probe_calls += route.probe_calls;
                    reverse_tile_visit_rejects += route.tile_visit_reject_count;
                    if (profile_source)
                        std::cout << std::format(
                            "MOVING_TRUNK_TRACE net=\"{}\" target=({},{}) driver=({},{}) heading=({},{})"
                            " fixed={} original_heading={}"
                            " scan={} overshoot={} root_limit={} occupied_dst={} expanded={} states_used={}"
                            " scan_work_left={} probes={} limit={} success={} occupied_takeoff={} hop_limit={} initial_depth={} elapsed_us={}\n",
                            task.net_name, target_tile->coord.x, target_tile->coord.y, old_coord.x, old_coord.y,
                            (original_heading ? trace_origin : source_hint).x,
                            (original_heading ? trace_origin : source_hint).y, takeoffs.size(),
                            original_heading, occupied_phase ? "occupied" : "free", overshoot.tiles, expansion_limit,
                            landing ? landing->dst : -1, route.expanded,
                            route.expansions_used, scan_work, route.probe_calls, route.expansion_limit_reached,
                            route.success, route.takeoff_needs_preemption,
                            hop_limit == std::numeric_limits<size_t>::max()
                                ? std::string{"full"} : std::to_string(hop_limit),
                            start_depth,
                            std::chrono::duration_cast<std::chrono::microseconds>(
                                scalepnr::ElapsedClock::now() - scan_started).count());
                    if (landing && debug_source())
                        PNR_LOG1("ROUT", "occupied Landing trace: tile=({},{}) dst={} "
                                 "expanded={} incoming={} probes={} limit={} success={}",
                                 target_tile->coord.x, target_tile->coord.y, landing->dst,
                                 route.expanded, route.incoming_edges, route.probe_calls,
                                 route.expansion_limit_reached, route.success);
                    return route;
                };

                const BackwardBlockedTakeoffProbe blocked_takeoff =
                    [&](Tile &tile, int src, Tile &anchor, int dst, BackwardTakeoffChoice &choice)
                    { return placement_probe(tile, src, choice, &anchor, dst); };
                BackwardBlockedTakeoffProbe blocked_current;
                if (route_preemption_enabled && (!fixed_driver || fixed_placement))
                    blocked_current = [&](Tile &tile, int src, Tile &anchor, int dst,
                                          BackwardTakeoffChoice &choice)
                    { return placement_probe(tile, src, choice, &anchor, dst, !fixed_placement); };
                // Keep part of the held proof's allowance for the occupied Takeoff pass.
                const size_t occupied_takeoff_reserve = held_placement && route_preemption_enabled &&
                    (!blocked_current || retracing_free_placement)
                    ? held_takeoff_work_left / 2 : 0;
                held_takeoff_work_left -= occupied_takeoff_reserve;
                const bool can_probe_mapped_driver = !fixed_placement &&
                    !placed_takeoffs.empty() && can_trace_free();
                // Collect the mapped driver LOCALs for reverse traces to exact first arrivals.
                // Called by the fixed-driver proof in search_trunk().
                // Each mapped Crossbar can contribute a different set of outputs.
                const auto mapped_output_starts = [&]
                {
                    RouteStartNodes starts;
                    for (const auto &driver : placed_takeoffs)
                        driver.output_locals.for_each_set_bit([&](int local)
                        {
                            starts.emplace_back(driver.tile, local, CB_NODE_LOCAL);
                            return false;
                        });
                    return starts;
                };
                constexpr size_t remote_held_suffix_hops = 20;
                // A held input can reach its existing driver through an exact first
                // arrival even when other nearby joins obscure this short path.
                // Finish a proved placed Takeoff through the same continuation as a reached relocation.
                // Called by visitPlacedTakeoffArrivals() for an active retained suffix.
                const auto finish_placed_driver = [&](const BackwardTakeoffRoute &trunk)
                {
                    return finish_reached_position(trunk, nullptr, false, false);
                };
                const TraceRouteBackward::ReachedDriver reached_placed_driver = finish_placed_driver;
                // Reuse an exact mapped Takeoff and optionally finish it under the active search.
                // Called by the short and wider placed Takeoff passes.
                const auto trace_placed_arrivals = [&](const RouteStartNodes &starts, size_t &remaining,
                    PlacedTakeoffArrivalPass pass, size_t hops = placed_takeoff_probe_depth - 1,
                    size_t states = full_search_states_per_hop / 2, size_t ingress = 0,
                    bool *wider_anchor = nullptr)
                {
                    const bool finish_placed = !fixed_placement && finish_candidate && reconnect_driver_inputs;
                    return visitPlacedTakeoffArrivals(starts, *target_tile, pin_nodes, reserved, backward_index,
                        remaining, stop_backward, pass, hops, states, ingress, wider_anchor,
                        finish_placed ? &reached_placed_driver : nullptr);
                };

                if (can_probe_mapped_driver && !can_move_sink && placed_takeoffs.size() == 1 &&
                    moving_input_cells.contains(movingPlacementTarget(task.to)) &&
                    !withinSearchWindow(placed_takeoffs.front().tile->coord, target_tile->coord,
                                        ROUTE_DIRECTION_SWITCH_DISTANCE))
                {
                    const auto starts = mapped_output_starts();
                    const size_t before = free_scan_work;
                    bool wider_held_anchor_seen = false;
                    backward_route = trace_placed_arrivals(starts, free_scan_work, PlacedTakeoffArrivalPass::short_in_corridor,
                        placed_takeoff_probe_depth - 1, full_search_states_per_hop / 2, 0, &wider_held_anchor_seen);
                    proved_placed_takeoff = backward_route.success;
                    trunk_scan_limit_reached |= free_scan_work == 0;
                    if (routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
                        std::cout << std::format(
                            "MOVING_TRUNK_PLACED_ARRIVALS net=\"{}\" states_used={} success={} wider_anchor={}\n",
                            task.net_name, before - free_scan_work, backward_route.success, wider_held_anchor_seen);
                    const bool nearby_held_driver = withinSearchWindow(placed_takeoffs.front().tile->coord,
                        target_tile->coord, 2 * ROUTE_DIRECTION_SWITCH_DISTANCE);
                    const std::array target_crossbars{target_tile};
                    // With equal bounds no JUMP can signal a wider corridor. The shallow probe
                    // still misses longer typed paths from the placed driver to this held sink.
                    const bool remote_input = !nearby_held_driver &&
                        (wider_held_anchor_seen || route_overshoot_tiles == held_route_overshoot_tiles) &&
                        shortTakeoffCanReachLanding(*this, starts, target_crossbars, remote_held_suffix_hops + 1);
                    // Check the existing driver before attempting a relocation that would discard its inputs.
                    if (remote_input && (held_fanout_input || held_trunk_input) &&
                        !fixed_driver && !probe_existing_site && !backward_route.success && can_trace_free())
                    {
                        const auto before_remote = free_scan_work;
                        backward_route = trace_placed_arrivals(starts, free_scan_work,
                            PlacedTakeoffArrivalPass::wider_corridor, remote_held_suffix_hops);
                        proved_placed_takeoff = backward_route.success;
                        trunk_scan_limit_reached |= free_scan_work == 0;
                        rememberFailureDecision(std::format(
                            "CONNECTION_END phase=held_driver_arrivals net=\"{}\" states_used={} success={}",
                            task.net_name, before_remote - free_scan_work, proved_placed_takeoff));
                    }
                    if (!backward_route.success && can_trace_free() && nearby_held_driver)
                    {
                        const size_t later_work_before = free_scan_work;
                        backward_route = trace_placed_arrivals(starts, free_scan_work, PlacedTakeoffArrivalPass::in_corridor,
                            placed_takeoff_probe_depth);
                        proved_placed_takeoff = backward_route.success;
                        trunk_scan_limit_reached |= free_scan_work == 0;
                        rememberFailureDecision(std::format(
                            "CONNECTION_END phase=source_ordinary_held_arrivals net=\"{}\" states_used={} success={}",
                            task.net_name, later_work_before - free_scan_work, backward_route.success));
                    }
                }
                if (fixed_placement && !retracing_free_placement && !can_move_sink &&
                    (driver_resource != old_tile || selected_pos != old_pos) &&
                    !backward_route.success && placed_takeoffs.size() == 1 && placement_depth != 0 &&
                    fixed_retry_depth == 0 && can_trace_free() &&
                    moving_input_cells.contains(movingPlacementTarget(task.to)))
                {
                    const auto &driver = placed_takeoffs.front();
                    RouteStartNodes starts;
                    // Enumerate the actual mapped output LOCALs of the relocated driver.
                    // Called by the held fixed retrace before following any occupied route.
                    driver.output_locals.for_each_set_bit([&](int local)
                    {
                        starts.emplace_back(driver.tile, local, CB_NODE_LOCAL);
                        return false;
                    });
                    const size_t before = free_scan_work;
                    // A free fixed retrace can use two more JUMPs than the placement proof.
                    const size_t suffix_hops = placement_depth + 1;
                    backward_route = trace_placed_arrivals(starts, free_scan_work, PlacedTakeoffArrivalPass::wider_corridor,
                        suffix_hops);
                    trunk_scan_limit_reached |= free_scan_work == 0;
                    rememberFailureDecision(std::format(
                        "CONNECTION_END phase=held_fixed_wider_takeoff net=\"{}\" states_used={} "
                        "placement_depth={} success={}",
                        task.net_name, before - free_scan_work, placement_depth, backward_route.success));
                }
                const bool direct_wider_takeoff = can_probe_mapped_driver &&
                    !backward_route.success &&
                    std::ranges::any_of(placed_takeoffs, [&](const FixedDriverTakeoff &driver)
                    { return placedTakeoffNeedsExtraOvershoot(driver, target_tile->coord); });
                // A later JUMP can also be the first one to exceed the ordinary limit.
                if (can_probe_mapped_driver && !backward_route.success &&
                    (fixed_driver || task.to->outline.fixed || direct_wider_takeoff))
                {
                    constexpr size_t narrow_limit = initial_moving_placement_states / 2;
                    const size_t wider_limit = initial_moving_placement_states - narrow_limit;
                    // Keep resolved LOCAL links inside the same corridor as JUMPs on the first placed proofs.
                    backward_route = run_backward({}, nullptr, false, false,
                                                  narrow_limit, false, narrow_limit, true);
                    if (!backward_route.success && (wider_anchor_seen || direct_wider_takeoff) &&
                        can_trace_free())
                    {
                        const size_t unused_narrow_work = wider_anchor_seen &&
                            !backward_route.expansion_limit_reached
                                ? narrow_limit - std::min(narrow_limit, backward_route.expansions_used)
                                : 0;
                        size_t wider_work_left = fixed_driver
                            ? 2 * initial_moving_placement_states : wider_limit + unused_narrow_work;
                        constexpr size_t short_reverse_hops = 6;
                        if (direct_wider_takeoff && placed_takeoffs.size() == 1)
                        {
                            // Check the known wider Takeoff before other first arrivals spend its work.
                            const bool remote = !withinSearchWindow(placed_takeoffs.front().tile->coord,
                                target_tile->coord, 2 * ROUTE_DIRECTION_SWITCH_DISTANCE);
                            const auto starts = mapped_output_starts();
                            const size_t arrival_allowance = std::min(wider_work_left / 2, free_scan_work);
                            size_t arrival_work = arrival_allowance;
                            const size_t suffix_hops = remote ? 3 * placed_takeoff_probe_depth / 2 : short_reverse_hops - 1;
                            auto from_arrival = trace_placed_arrivals(starts, arrival_work,
                                PlacedTakeoffArrivalPass::wider_first_jump, suffix_hops, arrival_allowance,
                                remote ? 0 : arrival_allowance);
                            if (remote && !from_arrival.success && arrival_work && !stop_backward())
                            {
                                // Check every arrival of the fixed output before deepening its suffix.
                                from_arrival = trace_placed_arrivals(starts, arrival_work,
                                    PlacedTakeoffArrivalPass::wider_corridor, placed_takeoff_probe_depth / 2,
                                    full_search_states_per_hop / 2);
                                if (!from_arrival.success && arrival_work && !stop_backward())
                                    from_arrival = trace_placed_arrivals(starts, arrival_work,
                                        PlacedTakeoffArrivalPass::wider_corridor,
                                        placed_takeoff_probe_depth, arrival_work);
                            }
                            const size_t used = arrival_allowance - arrival_work;
                            free_scan_work -= used;
                            wider_work_left -= used;
                            trunk_scan_limit_reached |= free_scan_work == 0;
                            auto arrival_summary = std::format(
                                "CONNECTION_END phase={} net=\"{}\" states_used={} success={}",
                                remote ? "source_remote_wider_first_arrivals" : "source_nearby_wider_first_arrivals",
                                task.net_name, used, from_arrival.success);
                            if (profile_source)
                                std::cout << arrival_summary << '\n';
                            rememberFailureDecision(std::move(arrival_summary));
                            if (from_arrival.success)
                                backward_route = std::move(from_arrival);
                        }
                        // Keep the short wider attempt and use unspent narrow work for the full-depth check.
                        const size_t ingress_limit = fixed_driver ? wider_work_left
                            : wider_limit / 4 + unused_narrow_work;
                        if (!fixed_driver && !backward_route.success && can_trace_free())
                        {
                            backward_route = run_backward({}, nullptr, false, false, wider_limit / 4,
                                                          true, wider_limit / 2, true, short_reverse_hops);
                            wider_work_left -= backward_route.expansions_used;
                        }
                        if (!backward_route.success && wider_work_left && can_trace_free())
                        {
                            const bool free_ingress = backward_route.free_terminal_ingress;
                            backward_route = run_backward({}, nullptr, false, false,
                                                          ingress_limit, true, wider_work_left, true);
                            backward_route.free_terminal_ingress |= free_ingress;
                            wider_work_left -= backward_route.expansions_used;
                        }
                        if (backward_route.success && direct_wider_takeoff && wider_work_left &&
                            can_trace_free() &&
                            route_detail::routeSearchDepth(backward_route.fragments) > driver_step)
                        {
                            const auto starts = mapped_output_starts();
                            const size_t allowance = std::min(wider_work_left, free_scan_work);
                            size_t remaining = allowance;
                            auto direct = trace_placed_arrivals(starts, remaining, PlacedTakeoffArrivalPass::wider_first_jump);
                            free_scan_work -= allowance - remaining;
                            if (direct.success)
                                backward_route = std::move(direct);
                        }
                        // Check a one-JUMP relocation before deepening a known free placed Takeoff.
                        if (!fixed_driver && direct_wider_takeoff && !backward_route.success &&
                            backward_route.expansion_limit_reached && can_trace_free())
                        {
                            bool free_ingress = backward_route.free_terminal_ingress;
                            backward_route = run_backward({}, nullptr, false, false,
                                full_search_states_per_hop, false, 0, true, 1, full_search_states_per_hop);
                            free_ingress |= backward_route.free_terminal_ingress;
                            if (!backward_route.success && can_trace_free())
                            {
                                constexpr size_t wider_placed_work = 2 * initial_moving_placement_states;
                                backward_route = run_backward({}, nullptr, false, false,
                                    wider_placed_work, true, wider_placed_work, true, placed_takeoff_probe_depth);
                            }
                            backward_route.free_terminal_ingress |= free_ingress;
                        }
                    }
                    proved_placed_takeoff = backward_route.success && backward_route.used_fixed_takeoff;
                }
                const bool retrace_placement_landing = placement_landing &&
                    placement_landing->tile == target_tile && route_preemption_enabled &&
                    occupied_scan_work;
                // Try free placements and the wider proof for a held input.
                // Called by search_trunk() around the placed Landing and occupied scans.
                const auto trace_free_placement = [&]
                {
                    constexpr size_t wider_placement_work = 2 * full_search_states_per_hop;
                    if (retracing_free_placement && placement_used_wider_corridor &&
                        placement_depth && can_trace_free())
                        backward_route = run_backward({}, nullptr, false, false,
                            full_search_states_per_hop, true, 0, true, placement_depth, wider_placement_work);
                    if (!backward_route.success && can_trace_free() &&
                        (!fixed_driver || fixed_placement))
                        backward_route = run_backward(blocked_current, nullptr, false, false,
                            full_search_states_per_hop);
                    // Reconnect a held sink from a nearby legal driver placement when a
                    // short route needs the wider corridor.
                    if (held_fanout_input && !fixed_placement && !fixed_driver &&
                        !backward_route.success && can_trace_free())
                    {
                        const bool found_ingress = backward_route.free_terminal_ingress;
                        backward_route = run_backward({}, nullptr, false, false,
                            full_search_states_per_hop, true, 0, true,
                            std::numeric_limits<size_t>::max(), wider_placement_work);
                        placement_used_wider_corridor = backward_route.success;
                        backward_route.free_terminal_ingress |= found_ingress;
                    }
                    // Let the original heading reach this same driver before the deeper
                    // direction-switch scan can spend the free Landing allowance.
                    if (fixed_placement && !backward_route.success && can_trace_free())
                    {
                        auto alternate = run_backward({}, nullptr, true, false,
                            full_search_states_per_hop, false, 0, false, placement_depth);
                        if (alternate.success)
                        {
                            backward_route = std::move(alternate);
                            PNR_LOG1("ROUT", "Moving driver fixed route found with original search direction: net='{}'",
                                     task.net_name);
                        }
                        else
                            backward_route.free_terminal_ingress |= alternate.free_terminal_ingress;
                    }

                    if (!retrace_placement_landing && !backward_route.success && can_trace_free())
                    {
                        const bool short_free_ingress = backward_route.free_terminal_ingress;
                        backward_route = run_backward(blocked_current);
                        backward_route.free_terminal_ingress |= short_free_ingress;
                    }
                    return false;
                };
                const bool check_placed_landing = !fixed_placement && !held_placement &&
                    direct_wider_takeoff && route_preemption_enabled && occupied_scan_work &&
                    wider_placed_landing_work && rejected_landing_cuts.empty() &&
                    !backward_route.success && !stop_backward();
                if (!check_placed_landing && trace_free_placement())
                    return false;
                held_takeoff_work_left += occupied_takeoff_reserve;
                const bool check_short_replacements_first = fixed_placement && !rejected_landing_cuts.empty() &&
                    !backward_route.success && route_preemption_enabled && occupied_scan_work;
                // Keep the original heading available after trying short alternatives to a refused Landing.
                // Called by search_trunk() and search_landing() before deeper occupied searches.
                const auto try_original_heading = [&]
                {
                    if (!fixed_placement || retrace_placement_landing || !can_trace_free() ||
                        (backward_route.success && route_detail::routeSearchDepth(backward_route.fragments) <= placement_depth))
                        return;
                    const bool refining = backward_route.success;
                    auto alternate = refining
                        ? run_backward(std::move(blocked_current), nullptr, true, false,
                            full_search_states_per_hop, false, 0, false, placement_depth, full_search_states_per_hop)
                        : run_backward(std::move(blocked_current), nullptr, true);
                    if (alternate.success)
                    {
                        backward_route = std::move(alternate);
                        PNR_LOG1("ROUT", "Moving driver fixed route found with original search direction: net='{}'",
                                 task.net_name);
                    }
                };
                if (!check_short_replacements_first)
                    try_original_heading();
                if (!fixed_placement && !backward_route.success && try_local_driver(false))
                    return true;

                // Try a free wider corridor before proving replacements for occupied resources.
                if (held_placement && !fixed_placement && !backward_route.success &&
                    wider_anchor_seen && !fixed_takeoffs.empty() && !free_ingress_disconnected && free_scan_work &&
                    !routeStageSearchCancelled())
                {
                    auto wider_route = run_backward({}, nullptr, false, false,
                                                    moving_trace_budget, true);
                    if (wider_route.success)
                        backward_route = std::move(wider_route);
                }

                if (!backward_route.success && route_preemption_enabled)
                {
                    if (occupied_scan_work && !stop_backward())
                    {
                        // Check an occupied Landing and request the final pass for untried driver placements.
                        // Called by visitTrunkLanding() for each eligible occupied entry.
                        // The released resources belong to distinct Tiles and node masks.
                        const auto trace_occupied_landing = [&](TrunkLanding &landing,
                                                                   size_t expansion_limit,
                                                                   size_t hop_limit,
                                                                   bool &needs_deeper_scan,
                                                                   const BackwardBlockedTakeoffProbe &takeoff_probe,
                                                                   size_t wider_placed_work = 0)
                        {
                            struct LandingLeaseView
                            {
                                Tile *tile;
                                fpga::CBNodeNameType type;
                                int node;
                                bool added_view;
                            };
                            // Read the cut before the backward projection hides its occupied nodes.
                            const auto live_landing_cuts = trunkLandingCuts(landing);
                            std::vector<LandingLeaseView> changed;
                            changed.reserve(live_landing_cuts.size());
                            // Present one validated lease release to the existing RouteEndpoints view.
                            // Called for each verified cut on the selected Landing and its optional incoming SRC.
                            const auto release = [&](Tile *tile, fpga::CBNodeNameType type, int node)
                            {
                                if (node < 0)
                                    return;
                                auto [view, added] = route_first_states.try_emplace(tile, tile->cb);
                                auto &mask = RouteEndpoints::terminalMask(view->second, type);
                                if (added || mask.testBit(node))
                                {
                                    mask.clearBit(node);
                                    changed.push_back({tile, type, node, added});
                                }
                            };
                            for (const auto &cut : live_landing_cuts)
                                release(fpga->getTile(cut.tile.x, cut.tile.y), cut.type, cut.node);
                            projected_landing = &landing.ingress;
                            candidate_landing = &landing;
                            candidate_landing_cuts = live_landing_cuts;
                            wider_anchor_seen = false;
                            BackwardTakeoffRoute endpoint;
                            // The short pass checks the placed Takeoff backward before starting any forward join.
                            const bool short_fixed = fixed_placement &&
                                hop_limit != std::numeric_limits<size_t>::max();
                            if (wider_placed_work)
                                endpoint = run_backward({}, projected_landing, false, true,
                                    expansion_limit, true, wider_placed_work, true, hop_limit);
                            if (fixed_placement && !short_fixed && !fixed_takeoffs.empty())
                            {
                                const auto &ingress = *projected_landing;
                                const auto at = ingress.tile->coord;
                                const auto incoming = resolveBackwardSources(backward_index,
                                    {at.x, at.y, ingress.dst}, true);
                                const bool direct_takeoff = incoming && std::ranges::any_of(*incoming,
                                    [&](const auto &edge)
                                    {
                                        return std::ranges::any_of(fixed_takeoffs,
                                            [&](const auto &driver) { return driver.tile == edge.tile; });
                                    });
                                // Validate an exact direct Takeoff before a forward join tries detours.
                                if (direct_takeoff)
                                    endpoint = run_backward(takeoff_probe, projected_landing,
                                        true, true, expansion_limit, false, 0, false, /*hop_limit=*/1);
                            }
                            if (!wider_placed_work && !endpoint.success && occupied_scan_work && !stop_backward())
                                endpoint = run_backward(takeoff_probe, projected_landing, short_fixed, true,
                                    expansion_limit, false, 0, false, hop_limit);
                            needs_deeper_scan |= endpoint.expansion_limit_reached ||
                                (!fixed_placement && (skipped_extra_cuts || skipped_remote_site));
                            if (fixed_placement && !short_fixed && !endpoint.success &&
                                occupied_scan_work && !stop_backward())
                            {
                                endpoint = run_backward(takeoff_probe, projected_landing, true, true,
                                                        expansion_limit);
                                needs_deeper_scan |= endpoint.expansion_limit_reached;
                                if (endpoint.success)
                                    PNR_LOG1("ROUT", "Moving driver fixed route found with original search direction through occupied Landing: net='{}'",
                                             task.net_name);
                            }
                            if (!endpoint.success && !short_fixed && held_placement && !fixed_takeoffs.empty() &&
                                wider_anchor_seen && occupied_scan_work && !stop_backward())
                            {
                                endpoint = run_backward(takeoff_probe, projected_landing, false, true,
                                                        expansion_limit, /*wider_held_route=*/true);
                                needs_deeper_scan |= endpoint.expansion_limit_reached;
                            }
                            // Check the mapped Takeoff in the wider corridor before deep relocation.
                            if (!endpoint.success && probe_wider_fanout_landing &&
                                expansion_limit == full_search_states_per_hop &&
                                (wider_anchor_seen || endpoint.expansion_limit_reached) &&
                                wider_placed_landing_work && occupied_scan_work && !stop_backward())
                            {
                                const size_t allowance = std::min(wider_placed_landing_work, expansion_limit);
                                const size_t before = occupied_scan_work;
                                endpoint = run_backward({}, projected_landing, false, true,
                                    allowance, true, allowance, true, placed_takeoff_probe_depth);
                                wider_placed_landing_work -= before - occupied_scan_work;
                                proved_placed_takeoff = endpoint.success && endpoint.used_fixed_takeoff;
                            }
                            projected_landing = nullptr;
                            candidate_landing = nullptr;
                            candidate_landing_cuts = {};
                            for (const auto &lease : changed | std::views::reverse)
                            {
                                if (lease.added_view)
                                    route_first_states.erase(lease.tile);
                                else
                                    RouteEndpoints::terminalMask(route_first_states.at(lease.tile), lease.type)
                                        .setBit(lease.node);
                            }
                            if (!endpoint.success)
                            {
                                // A rejected placement can leave its proved replacement installed.
                                // Recheck the released input with the remaining free scan work.
                                if (!fixed_placement && free_scan_work && !stop_backward() &&
                                    !target_tile->isPinNodeLeased(landing.ingress.pin) &&
                                    landingTerminalCuts(*target_tile, landing.path()).empty())
                                {
                                    free_ingress_disconnected = false;
                                    backward_route = run_backward({});
                                    if (backward_route.success)
                                    {
                                        occupied_landing.reset();
                                        return true;
                                    }
                                }
                                return occupied_scan_work == 0 || stop_backward();
                            }
                            backward_route = std::move(endpoint);
                            occupied_landing.emplace(std::move(landing));
                            return true;
                        };
                        // Recheck the placement arrival and pin with the allowed Takeoff choices.
                        // Called by search_trunk() before a deep free search or after single-endpoint proofs.
                        const auto verify_placement_landing = [&](const BackwardBlockedTakeoffProbe &takeoff_probe)
                        {
                            // Revalidate the short placement Landing against current leases before a deep Takeoff trace.
                            // Select the DST that connected the short placement trace to the input.
                            // Called by visitTrunkLanding() before checking incumbent owners.
                            const auto selected_arrival = [&](int dst)
                            {
                                return dst == placement_landing->dst;
                            };
                            bool needs_deeper_scan = false;
                            // Find a fixed route within the placement depth to the same input pin.
                            // Called by visitTrunkLanding() for exact Landing paths and paired incoming cuts.
                            const auto verify_landing = [&](TrunkLanding &landing)
                            {
                                if (landing.ingress.pin != placement_landing->pin)
                                    return false;
                                return trace_occupied_landing(landing, fixed_trace_budget,
                                    placement_depth, needs_deeper_scan, takeoff_probe);
                            };
                            visitTrunkLanding(*this, task, *target_tile, pin_nodes, placement_depth, occupied_scan_work, stop_backward,
                                               verify_landing, nullptr, selected_arrival);
                            if (!backward_route.success && occupied_scan_work && !stop_backward())
                                visitTrunkLanding(*this, task, *target_tile, pin_nodes, placement_depth, occupied_scan_work, stop_backward,
                                                   verify_landing, &backward_index, selected_arrival);
                        };
                        if (retrace_placement_landing && (!retracing_occupied_endpoints || shared_endpoint_jump))
                        {
                            // For one shared JUMP the departure and arrival need the same replacement.
                            // Check that SRC directly before trying any other Landing predecessor.
                            verify_placement_landing(shared_endpoint_jump ? blocked_takeoff : BackwardBlockedTakeoffProbe{});
                        }

                        if (check_placed_landing)
                        {
                            // Try the short paths first and spend the same allowance on deeper proofs if needed.
                            // Called by search_trunk() before it tries a different driver placement.
                            const auto scan_placed_landings = [&](size_t per_entry_work)
                            {
                                bool needs_deeper_scan = false;
                                // Check one free arrival with occupied Landing JOINTs in the wider corridor.
                                // Called by visitTrunkLanding() for each eligible entry at the placed driver.
                                const auto try_placed_landing = [&](TrunkLanding &landing)
                                {
                                    if (target_tile->cb.dst_busy.nodes.testBit(landing.ingress.dst))
                                        return false;
                                    const size_t allowance = std::min(per_entry_work, wider_placed_landing_work);
                                    const size_t before = occupied_scan_work;
                                    const bool done = trace_occupied_landing(landing, allowance,
                                        driver_step, needs_deeper_scan, {}, allowance);
                                    wider_placed_landing_work -= before - occupied_scan_work;
                                    return done || !wider_placed_landing_work;
                                };
                                visitTrunkLanding(*this, task, *target_tile, pin_nodes, driver_step, occupied_scan_work, stop_backward, try_placed_landing);
                                return needs_deeper_scan;
                            };
                            if (scan_placed_landings(fixed_trace_budget) && !backward_route.success &&
                                wider_placed_landing_work && occupied_scan_work && !stop_backward())
                                scan_placed_landings(wider_placed_landing_work);
                            proved_placed_takeoff = backward_route.success && backward_route.used_fixed_takeoff;
                            if (!backward_route.success && trace_free_placement())
                                return false;
                        }

                        // Check a replaceable Takeoff toward a free sink arrival after the free trace.
                        // Called by search_trunk() once the short placement checks have finished.
                        const auto try_occupied_takeoff = [&]
                        {
                            if (backward_route.success ||
                                !occupied_scan_work || stop_backward() || !backward_route.free_terminal_ingress)
                                return;
                            // When relocating a held input's driver, leave half the remaining
                            // work for occupied Landings, even if Takeoff keeps finding paths.
                            const bool share_work = (held_fanout_input || held_trunk_input) &&
                                !fixed_driver && !fixed_placement && !occupied_landing_probe_work;
                            const auto takeoff_work = share_work ? occupied_scan_work / 2 : occupied_scan_work;
                            auto endpoint = run_backward(blocked_takeoff, nullptr, false, true,
                                preserve_fanouts ? 2 * initial_moving_placement_states : moving_trace_budget,
                                false, 0, false, std::numeric_limits<size_t>::max(), takeoff_work);
                            if (endpoint.success)
                                backward_route = std::move(endpoint);
                        };
                        // A held driver with a large tree already has working exits.
                        // Check alternate Landings first to avoid replacing its Takeoff.
                        const bool prefer_landing = probe_movable_input && !short_input_probe &&
                            !retrace_placement_landing && !fixed_placement;
                        if (!retrace_placement_landing && !prefer_landing)
                            try_occupied_takeoff();

                        std::optional<absl::flat_hash_set<const Tile *>> short_takeoff_tiles;
                        // Check whether the fixed driver can reach a Landing predecessor in one JUMP.
                        // Called by the two-JUMP occupied Landing scan before checking incumbent owners.
                        // The resolved SRC mappings can reach different Tiles for each driver Crossbar.
                        const auto short_takeoff_can_feed = [&](int dst)
                        {
                            if (fixed_takeoffs.empty() || !backward_index.completeTopology() ||
                                !backward_index.jumpsStayOnRoutingTiles())
                                return true;
                            if (!short_takeoff_tiles)
                            {
                                short_takeoff_tiles.emplace();
                                for (const auto &driver : fixed_takeoffs)
                                {
                                    short_takeoff_tiles->insert(driver.tile);
                                    driver.tile->cb_type->ensureDerivedMasks();
                                    // Record all physical Tiles reachable in one JUMP for the Takeoff bound.
                                    // Called by visitAllFastForward() before probing candidate drivers.
                                    TraceRouteForward{}.visitAllFastForward(TraceRouteForward::DirectJumps{
                                        *driver.tile, target_tile->coord - driver.tile->coord, driver.tile->cb_type->valid_src_nodes,
                                        [&](int, const TileJumpTarget &jump)
                                    {
                                        short_takeoff_tiles->insert(jump.tile);
                                        return false;
                                    }});
                                }
                            }
                            const auto incoming = resolveBackwardSources(backward_index,
                                {target_tile->coord.x, target_tile->coord.y, dst}, true);
                            return incoming && std::ranges::any_of(*incoming, [&](const auto &edge)
                            {
                                return short_takeoff_tiles->contains(edge.tile);
                            });
                        };
                        // Prefer one owner within the placement depth before considering combined replacements.
                        // Called by search_trunk() during the in-place occupied Landing scan.
                        // The deeper passes follow the results of earlier traces through individual lease masks.
                        const auto search_landing = [&](const BackwardBlockedTakeoffProbe &takeoff_probe,
                                                          bool single_replacement_after_refusal = false)
                        {
                            // Every new driver site found through an occupied Landing must
                            // retrace it after packing. Keep free arrivals and in-place proofs
                            // available when only the fixed occupied scan has run out of work.
                            if (occupied_retrace_exhausted())
                            {
                                trunk_scan_limit_reached = true;
                                return;
                            }
                            constexpr size_t short_placement_work = 32;
                            const size_t first_full_allowance = held_trunk_input && !fixed_placement &&
                                    fixed_takeoffs.empty() ? fixed_trace_budget : full_search_states_per_hop;
                            for (const size_t limit : {short_placement_work, first_full_allowance,
                                                       moving_trace_budget})
                            {
                                const bool short_placement = limit == short_placement_work;
                                if (short_placement && !fixed_placement && !fixed_takeoffs.empty())
                                    continue;
                                // Two JUMPs through an occupied Landing JOINT require depth three.
                                const size_t hop_limit = short_placement ? 3 : std::numeric_limits<size_t>::max();
                                bool needs_deeper_scan = false;
                                // Check one eligible Landing using the current pass allowance.
                                // Called by visitTrunkLanding() for exact Landing paths and paired incoming cuts.
                                const auto try_landing = [&](TrunkLanding &landing)
                                {
                                    if (!rejected_landing_cuts.empty())
                                    {
                                        const auto cuts = trunkLandingCuts(landing);
                                        if (landing_cut_was_rejected(cuts) ||
                                            (single_replacement_after_refusal &&
                                             fpga::findNetRouteCutVictims(cuts).size() != 1))
                                            return false;
                                    }
                                    // A busy incoming JUMP needs its SRC and DST considered together.
                                    // Give that proof room before an unrelated entry takes the deeper pass.
                                    const bool paired_jump = preserve_fanouts && landing.incoming_cut &&
                                        limit == full_search_states_per_hop;
                                    const size_t entry_limit = paired_jump ? moving_trace_budget / 2 : limit;
                                    return trace_occupied_landing(landing, entry_limit, hop_limit,
                                                                    needs_deeper_scan, takeoff_probe);
                                };
                                // Filter the fixed two-JUMP scan by physical predecessors before owner lookups.
                                // Called by visitTrunkLanding() for exact Landing paths and paired incoming cuts.
                                const auto eligible_arrival = [&](int dst)
                                {
                                    return !short_placement || !fixed_placement || short_takeoff_can_feed(dst);
                                };
                                visitTrunkLanding(*this, task, *target_tile, pin_nodes, hop_limit, occupied_scan_work, stop_backward, try_landing,
                                                    nullptr, eligible_arrival);
                                if (!backward_route.success && occupied_scan_work && !stop_backward())
                                    visitTrunkLanding(*this, task, *target_tile, pin_nodes, hop_limit, occupied_scan_work, stop_backward,
                                        try_landing, &backward_index, eligible_arrival);
                                if (check_short_replacements_first && short_placement &&
                                    !single_replacement_after_refusal &&
                                    !backward_route.success)
                                    try_original_heading();
                                // A held sink may also need a feedback route. Try short
                                // combined replacements before deepening its single-owner search.
                                if (backward_route.success ||
                                    (short_placement && single_replacement_after_refusal && retracing_held_sink &&
                                     placement_depth && placement_depth <= hop_limit) ||
                                    (!short_placement && !needs_deeper_scan) ||
                                    !occupied_scan_work || stop_backward())
                                    break;
                            }
                        };
                        // Verifying the selected Landing can add the first refusal.
                        // Prefer one owner at the current depth before combining two cuts.
                        if (!backward_route.success && occupied_scan_work && !stop_backward() &&
                            (prefer_free_takeoff_to_occupied_landing || (fixed_placement && !rejected_landing_cuts.empty())) &&
                            single_endpoint_work_left)
                        {
                            const size_t single_endpoint_work =
                                std::min(occupied_scan_work / 2, single_endpoint_work_left);
                            const size_t combined_work = occupied_scan_work - single_endpoint_work;
                            const size_t combined_takeoff_work = held_placement ? held_takeoff_work_left / 2 : 0;
                            occupied_scan_work -= combined_work;
                            held_takeoff_work_left -= combined_takeoff_work;
                            search_landing({}, /*single_replacement_after_refusal=*/fixed_placement);
                            single_endpoint_work_left -= single_endpoint_work - occupied_scan_work;
                            held_takeoff_work_left += combined_takeoff_work;
                            occupied_scan_work += combined_work;
                        }
                        // Prefer one replacement before retracing a placement that needed both ends.
                        if (retrace_placement_landing && retracing_occupied_endpoints && !shared_endpoint_jump &&
                            !backward_route.success && occupied_scan_work && !stop_backward())
                        {
                            // The placement trace already reached both endpoints. Check that exact
                            // short route against the packed driver's pins and the current owners.
                            if (reached && finish_fixed_occupied && !reached->trunk.fragments.empty() &&
                                reached->trunk.fragments.front().type == Wire::WIRE_CROSSBAR)
                                finish_fixed_occupied(reached->trunk, reached->occupied_landing);
                            if (!stop_backward())
                                verify_placement_landing(blocked_takeoff);
                        }
                        if (retrace_placement_landing && !backward_route.success && can_trace_free())
                        {
                            const bool short_free_ingress = backward_route.free_terminal_ingress;
                            backward_route = run_backward(blocked_current);
                            backward_route.free_terminal_ingress |= short_free_ingress;
                            if (!backward_route.success && can_trace_free())
                                backward_route = run_backward(blocked_current, nullptr, true);
                        }
                        if (retrace_placement_landing)
                            try_occupied_takeoff();

                        if (!backward_route.success && occupied_scan_work && !stop_backward())
                            search_landing(blocked_takeoff);
                        if (prefer_landing)
                            try_occupied_takeoff();
                    }

                }

                // Give a free same-placement route a bounded alternative before using a remote LOCAL detour.
                const bool at_placed_driver = fixed_placement || backward_route.used_fixed_takeoff ||
                    (selected_resource == old_tile && selected_pos == old_pos);
                if (!finished_reached_driver && !leased_retraced_path && backward_route.success && at_placed_driver && placed_takeoffs.size() == 1 &&
                    !occupied_landing && !backward_route.takeoff_needs_preemption &&
                    free_scan_work && !routeStageSearchCancelled())
                {
                    const Coord driver_coord = placed_takeoffs.front().tile->coord;
                    const RouteOvershoot bounds{.tiles = held_route_overshoot_tiles};
                    // Detect resolved LOCAL hops outside the placed route's JUMP corridor.
                    // Called once per selected free route by search_trunk().
                    const bool remote_landing = std::ranges::any_of(backward_route.fragments, [&](const Wire &edge)
                    {
                        return edge.type == Wire::WIRE_ROUTE_EDGE && edge.from != edge.to &&
                            edge.from_node_type == CB_NODE_LOCAL &&
                            bounds.rejects(target_tile->coord, edge.to, edge.from, driver_coord);
                    });
                    if (remote_landing)
                    {
                        const size_t limit = 2 * initial_moving_placement_states;
                        const size_t previous_depth = route_detail::routeSearchDepth(backward_route.fragments);
                        auto shorter = run_backward({}, nullptr, false, false, limit, true, limit, true,
                                                    previous_depth ? previous_depth - 1 : 0);
                        if (shorter.success)
                        {
                            backward_route = std::move(shorter);
                            proved_placed_takeoff = true;
                        }
                    }
                }

                if (backward_route.success && backward_route.used_fixed_takeoff && !fixed_placement)
                {
                    selected_resource = old_tile;
                    selected_pos = old_pos;
                    selected_placements.clear();
                    for (rtl::Inst *member : cluster)
                        selected_placements.push_back({member, member->pos});
                }

                if (debug_source())
                {
                    dumpRouteFragmentDiagnostics(
                        task, 0,
                        backward_route.success
                            ? backward_route.fragments
                            : backward_route.diagnostic_fragments);
                }

                if (!backward_route.success && backward_route.failure_tile)
                {
                    recordRouteTaskFailure(
                        task, backward_route.failure_tile->coord,
                        fpga::CB_NODE_DST, backward_route.failure_dst);
                }

                // Preserve an unleased reverse-search path for a terminal
                // failure image.
                if (!backward_route.success &&
                    !backward_route.diagnostic_fragments.empty())
                {
                    rememberFailureVisualizationPath(
                        task,
                        std::move(backward_route.diagnostic_fragments));
                }

                // The compact terminal table is not exhaustive for typed
                // LOCAL/JOINT chains. Preserve the trace's evidence across
                // all endpoint mappings.
                free_terminal_ingress |=
                    backward_route.free_terminal_ingress;
                if (backward_route.success || stop_backward() ||
                    (!free_scan_work && (!route_preemption_enabled || !occupied_scan_work)))
                {
                    break;
                }

            }

            if (reused_preview_count)
            {
                auto summary = std::format("MOVING_TRUNK_TAKEOFF_PREVIEWS net=\"{}\" refused={} reused={}",
                    task.net_name, refused_takeoffs.size(), reused_preview_count);
                if (debug_source() || routeDebugMatches("SCALEPNR_PROFILE_TASK_NET", task.net_name))
                    PNR_LOG1("ROUT", "{}", summary);
                rememberFailureDecision(std::move(summary));
            }
            return backward_route.success;
        };
        if (reached)
        {
            backward_route = reached->trunk;
            backward_route.success = true;
            selected_resource = reached->resource;
            selected_pos = reached->pos;
            selected_placements.assign(reached->placements.begin(), reached->placements.end());
            selected_local_path = reached->local;
            placement_used_wider_corridor = reached->wider_corridor;
            if (reached->occupied_landing)
                occupied_landing = *reached->occupied_landing;
        }
        else
            search_trunk(false);
        if (finished_reached_driver)
            return true;
        if (placement_depth_exhausted)
            return fail("driver move reached the placement depth limit");
        placement_fragments = backward_route.fragments.size();
        placement_depth = route_detail::routeSearchDepth(backward_route.fragments);
        if (!backward_route.success || !selected_resource || selected_pos < 0 ||
            selected_placements.empty())
        {
            // An interrupted search has not exhausted its component. In
            // particular, do not preempt another net after the stage watchdog
            // has stopped us.
            if (routeStageSearchCancelled())
            {
                if (candidate_retryable)
                {
                    *candidate_retryable = true;
                }

                return fail(
                    "source routing cancelled before selecting Takeoff");
            }
            if (held_placement && held_takeoff_work_left == 0)
                return fail("held trunk exhausted its shared Takeoff allowance");
            if (trunk_scan_limit_reached)
                return fail("backward trunk exhausted its placement scan allowance");

            return fail(
                "backward trunk found no route-guided placement; expanded=" +
                std::to_string(reverse_expanded) +
                " free_sink_ingress=" + std::to_string(free_terminal_ingress) +
                " incoming=" + std::to_string(reverse_incoming_edges) +
                " near_source=" + std::to_string(reverse_near_source_edges) +
                " probes=" + std::to_string(reverse_probe_calls) +
                " tile_visit_rejects=" +
                std::to_string(reverse_tile_visit_rejects) + " limit=" +
                std::to_string(backward_route.expansion_limit_reached) +
                " frontier=" +
                std::to_string(backward_route.remaining_frontier) +
                " diagnostic_incoming=" +
                std::to_string(backward_route.diagnostic_incoming_sources) +
                " diagnostic_all_sources=" +
                std::to_string(backward_route.diagnostic_all_sources) +
                " diagnostic_window=" +
                std::to_string(backward_route.diagnostic_window_sources) +
                " diagnostic_loaded_topology=" +
                std::to_string(backward_route.diagnostic_uses_loaded_topology) +
                " diagnostic_depth=" +
                std::to_string(backward_route.diagnostic_depth) +
                " diagnostic_depth_limit=" +
                std::to_string(backward_route.diagnostic_depth_limit_reached) +
                " diagnostic_predecessors=" +
                std::to_string(backward_route.diagnostic_previous_dsts) +
                " diagnostic_free=" +
                std::to_string(backward_route.diagnostic_free_previous_dsts) +
                " diagnostic_children=" +
                std::to_string(backward_route.diagnostic_children) +
                " blocked_reverse=" +
                std::to_string(backward_route.blocked_reverse_edges) +
                " candidate_tiles=" + std::to_string(candidate_tiles_probed) +
                " placeable=" + std::to_string(candidate_positions_found) +
                " takeoff_candidates=" +
                std::to_string(backward_route.takeoff_candidates) +
                " probe_offset=" +
                std::to_string(backward_route.probe_offset_used) +
                " probe_scanned=" +
                std::to_string(backward_route.probe_candidates_scanned) +
                (last_probe_failure.empty()
                     ? std::string{}
                     : " last_probe='" + last_probe_failure + "'"));
        }

        recordRouteTaskFailure(task, selected_resource->coord,
                               fpga::CB_NODE_LOCAL, -1);
        last_placement_trace = backward_route.fragments;

        bool placement_unchanged =
            std::all_of(selected_placements.begin(), selected_placements.end(),
                        [&](const fpga::ElementPackingChoice &choice)
                        {
                            return choice.inst && choice.inst->tile.peer &&
                                   &*choice.inst->tile == selected_resource &&
                                   choice.inst->pos == choice.pos;
                        });

        // Identify the refused nodes even when the whole replacement proof failed.
        // Called by lease_trunk() before the placement and its candidate route are restored.
        // A cut records its own Tile and node role, which a single CB mask cannot encode.
        const auto log_trunk_lease_rejection = [&](std::string_view phase, size_t failed_fragment,
                                                   std::span<const fpga::RouteCutNode> cuts = {})
        {
            std::string detail;
            if (!cuts.empty())
            {
                constexpr std::array kinds{"LOCAL", "JOINT", "JUMP", "SRC", "DST"};
                detail = std::format(" fragments={} cuts=", backward_route.fragments.size());
                for (const auto &cut : cuts)
                    std::format_to(std::back_inserter(detail), "{}({},{})/{}_{}",
                                   &cut == cuts.data() ? "" : ",", cut.tile.x, cut.tile.y,
                                   kinds.at(cut.type), cut.node);
            }
            if (failed_fragment < backward_route.fragments.size())
            {
                const Wire &wire = backward_route.fragments[failed_fragment];
                detail += std::format(
                    " fragment={} type={} from=({},{}) to=({},{}) local={} src={} dst={}"
                    " joint={} joint2={} typed_from={}:{} typed_to={}:{}",
                    failed_fragment, static_cast<int>(wire.type), wire.from.x, wire.from.y,
                    wire.to.x, wire.to.y, wire.local, wire.jump, wire.dst, wire.joint,
                    wire.joint2, wire.from_node_type, wire.from_node,
                    wire.to_node_type, wire.to_node);
            }
            const auto message = std::format(
                "TRUNK_LEASE_REJECT phase={} net=\"{}\" resource=({},{})/{}"
                " occupied_landing={} occupied_takeoff={}{}",
                phase, task.net_name, selected_resource->coord.x, selected_resource->coord.y,
                selected_pos, occupied_landing.has_value(),
                backward_route.takeoff_needs_preemption, detail);
            PNR_LOG1("ROUT", "{}", message);
            rememberFailureDecision(message);
            if (debug_source())
                dumpRouteFragmentDiagnostics(task, 0, backward_route.fragments);
            return false;
        };

        bool replacement_rejected = false;
        // Prefer a different Landing when retrying a refused replacement at the same physical endpoints.
        // Called by the in-place and relocated-driver retries after replacement proof fails.
        const auto reject_current_route = [&]
        {
            if (occupied_landing)
            {
                auto cuts = trunkLandingCuts(*occupied_landing);
                if (!landing_cut_was_rejected(cuts))
                    rejected_landing_cuts.push_back(std::move(cuts));
            }
            auto &rejected = backward_route.fragments;
            fixed_retry_depth = route_detail::routeSearchDepth(rejected) + 1;
            if (rejected.front().type == Wire::WIRE_TILE_PIN)
                rejected.erase(rejected.begin());
            last_placement_trace = rejected;
            rejected_routes.push_back({selected_resource, selected_pos, std::move(rejected)});
        };
        // Lease a trunk only after checking the driver inputs against the combined endpoint cuts.
        // Called by driverMoving() for the original site and for each reached driver placement.
        const auto lease_trunk = [&](std::span<rtl::Inst *const> detached_source_cluster = {})
        {
            const auto started = profile_source ? scalepnr::ElapsedClock::now()
                                                : scalepnr::ElapsedClock::time_point{};
            // Measure lease validation and replacement work separately from tracing.
            // Called on return from lease_trunk().
            const on_return report_time([&]
            {
                if (profile_source && !route_stage_failed)
                    PNR_LOG1("ROUT", "MOVING_TRUNK_LEASE net='{}' elapsed_us={} replacement_rejected={}",
                        task.net_name, std::chrono::duration_cast<std::chrono::microseconds>(
                            scalepnr::ElapsedClock::now() - started).count(), replacement_rejected);
            });
            replacement_rejected = false;
            const Wire &first = backward_route.fragments.front();
            if ((first.type == Wire::WIRE_ROUTE_EDGE && first.from_node_type == fpga::CB_NODE_LOCAL) ||
                (selected_local_path && first.type == Wire::WIRE_TILE_PIN))
                prependSourceEndpoint(backward_route.fragments, *task.from, task.from_port);
            size_t failed_fragment = backward_route.fragments.size();
            std::vector<fpga::RouteCutNode> planned_cuts;
            // Check the packed driver's inputs with the exact trunk's nodes excluded.
            // Called by lease_trunk() for free and preempting routes before taking ownership.
            const auto preserves_input_landings = [&](std::span<const fpga::RouteCutNode> releases)
            {
                if (detached_source_cluster.empty())
                    return true;
                auto *crossbar = fpga->routeTile(*selected_resource);
                if (!crossbar)
                    return true;
                const auto used = trunkRouteNodesOnTile(backward_route.fragments, crossbar->coord);
                // A single displaced route may own both ends of a JUMP. Only
                // require cut-free inputs when several routes must be replaced.
                const bool multiple_victims = route_progress_stage == MOVING_TRUNKS_STAGE_INDEX &&
                    planned_cuts.size() > 1 && fpga::findNetRouteCutVictims(planned_cuts).size() > 1;
                bool skipped_transit = false;
                return placementInputsCanGround(*this, *selected_resource, selected_placements,
                                                *crossbar, &used, nullptr, releases, {}, {}, false,
                                                multiple_victims ? &skipped_transit : nullptr);
            };
            if (!occupied_landing && !backward_route.takeoff_needs_preemption)
            {
                if (!preserves_input_landings({}))
                    return log_trunk_lease_rejection("driver_input_landing", failed_fragment);
                return commitPreparedRoute(backward_route.fragments, &failed_fragment) ||
                       log_trunk_lease_rejection("lease", failed_fragment);
            }

            const auto &takeoff = backward_route.fragments.front();
            // Validate the chosen Takeoff against the published placement and live leases.
            // Called before leasing the trunk and again after the Landing cut.
            const auto cut_takeoff = [&](std::vector<fpga::RouteCutNode> *releases)
            {
                if (!backward_route.takeoff_needs_preemption)
                    return true;
                const bool landing_cuts_anchor = occupied_landing &&
                    occupied_landing->ingress.tile->coord == takeoff.to &&
                    occupied_landing->ingress.dst == takeoff.dst;
                auto *departure = fpga->getTile(takeoff.from.x, takeoff.from.y);
                const auto *anchor = fpga->getTile(takeoff.to.x, takeoff.to.y);
                // Retiring the driver's old work or cutting Landing can
                // already release the exact Takeoff that the trace proved.
                if (takeoff.type == Wire::WIRE_CROSSBAR && takeoff.pos == ROUTE_POS_SOURCE &&
                    takeoff.jump >= 0 && takeoff.dst >= 0 && departure && anchor &&
                    !departure->cb.src_busy.nodes.testBit(takeoff.jump) &&
                    !departure->cb.joint_busy.nodes.testBit(takeoff.joint) &&
                    !departure->cb.joint_busy.nodes.testBit(takeoff.joint2) &&
                    ((releases && landing_cuts_anchor) ||
                     !anchor->cb.dst_busy.nodes.testBit(takeoff.dst)))
                {
                    return routeTileEndpointNodes(*departure, *task.from, task.from_port, true)
                               .testBit(takeoff.local) &&
                           !sourceLocalOwnedByDifferentEndpoint(*departure, takeoff.local,
                                                               *task.from, task.from_port, task.net);
                }
                return preemptTakeoff(this, takeoff, task, true, releases, false,
                                      landing_cuts_anchor, backward_route.fragments,
                                      detached_source_cluster, &planned_cuts);
            };
            const auto cut_landing = [&](std::vector<fpga::RouteCutNode> *releases)
            {
                if (!occupied_landing)
                    return true;
                auto &landing = *occupied_landing;
                auto &tile = *landing.ingress.tile;
                return preemptLandingTerminal(
                    tile, landing.ingress.pin, incomingDstMaskForRouteTile(tile),
                    fpga::packedInputJointReservations(tile, task.to, task.to_port),
                    task, landing.path(), releases, true, backward_route.fragments,
                    landing.incoming_cut ? &*landing.incoming_cut : nullptr, &planned_cuts).dst >= 0;
            };
            std::vector<fpga::RouteCutNode> released, ground_releases;
            if (!cut_takeoff(&released))
                return log_trunk_lease_rejection("takeoff_preview", 0);
            if (!cut_landing(&ground_releases))
                return log_trunk_lease_rejection("landing_preview", failed_fragment);
            released.insert(released.end(), ground_releases.begin(), ground_releases.end());
            if (!preserves_input_landings(released))
                return log_trunk_lease_rejection("driver_input_landing", failed_fragment);
            std::string_view phase = "lease_with_cuts";
            return commitPreparedRouteWithPreemption(backward_route.fragments, released, [&]
            {
                failed_fragment = backward_route.fragments.size();
                phase = "replacement_proof";
                // A speculative probe at the old site can try several cuts.
                // A shared victim must not turn each probe into a full relocation search.
                std::optional<RouteReplacementBudget> current_site_work;
                if (probe_existing_site)
                    current_site_work.emplace(initial_moving_placement_states, RouteReplacementBudget::Limit::cap);
                replacement_rejected = !replacePreemptedRoutes(task, planned_cuts, backward_route.fragments);
                return !replacement_rejected;
            }, &failed_fragment) || log_trunk_lease_rejection(phase, failed_fragment, planned_cuts);
        };

        // Publish the Takeoff at the live placement and retain incident input work.
        if (placement_unchanged)
        {
            if (!reached && finish_candidate && reconnect_driver_inputs)
                return fail("driver incident routing requires a reached Takeoff");
            if ((!reached || reached->retrace_current_site) && !fixed_driver && !proved_placed_takeoff &&
                !search_trunk(true))
                return fail("fixed driver routing failed at the selected placement");

            // Preserve an occupied Takeoff before changing the previous branch or its leases.
            if (after_sibling && backward_route.takeoff_needs_preemption)
                return fail("the displaced Fanout probe kept the occupied Takeoff");

            if (existing_route && !existing_route->empty())
            {
                const auto binding = task.net->findRouteBinding(
                    task.from, task.to, task.from_port, task.to_port, task.net_name);
                if (!fpga::discardNetBranch(*task.net, binding.index))
                    return fail("could not release the driver's replaced route");
            }

            if (!backward_route.fragments.empty() &&
                backward_route.fragments.back().type == Wire::WIRE_TILE_PIN)
            {
                fillTilePinEndpoint(backward_route.fragments.back(),
                                       *task.to, task.to_port,
                                       fpga::TILE_PIN_INPUT);
            }

            if (!lease_trunk())
            {
                if (reached)
                {
                    reached->replacement_refused = replacement_rejected;
                }
                return fail("proven backward trunk could not be committed in place");
            }

            prependSourceEndpoint(backward_route.fragments, *task.from,
                                  task.from_port);
            // A live empty binding already owns its storage slot and logical
            // identity. Retired or unbound storage needs a new slot, but
            // repeated completion does not.
            rtl::Inst *owner = task.to;
            size_t route_index = std::numeric_limits<size_t>::max();
            const auto found =
                task.net->findRouteBinding(task.from, task.to, task.from_port,
                                           task.to_port, task.net_name);
            if (found.index < task.net->routes.size())
            {
                const auto &binding = task.net->routes[found.index];
                if (binding.owner &&
                    binding.route_index < binding.owner->wires.size() &&
                    binding.owner->wires[binding.route_index].empty())
                {
                    owner = binding.owner;
                    route_index = binding.route_index;
                }

            }

            if (route_index == std::numeric_limits<size_t>::max())
            {
                route_index = owner->wires.size();
                owner->wires.emplace_back();
            }

            owner->wires[route_index] = std::move(backward_route.fragments);
            size_t binding_index = fpga::attachNetRoute(
                *task.net, *owner, route_index, task.from, task.to,
                task.from_port, task.to_port, task.net_name);
            fpga::registerNetRouteTiles(*task.net, owner->wires[route_index],
                                        binding_index);
            route_changed = route_progress = true;
            // Recognize an untouched input with its own Fanout request before or during the Fanout stage.
            // Called when collecting inputs of the driver whose placement stayed the same.
            // Each scheduled task has a distinct endpoint, attempt count and completion state.
            const auto has_unstarted_fanout = [&](const RouteTask &input)
            {
                if (routeTaskIsComplete(input) || routeWasCut(input))
                    return false;
                const auto matches = [&](const RouteTask &scheduled)
                {
                    return scheduled.attempt == 0 && !scheduled.remove_after_pass &&
                           sameRouteTask(scheduled, input);
                };
                return std::ranges::any_of(fanout_route_todo, matches) ||
                       (inFanoutRoutingStage() && std::ranges::any_of(route_todo, matches));
            };
            if (reconnect_driver_inputs)
            {
                for (auto *member : cluster)
                    for (auto &input : movingInputTasks(*member))
                        if (MovingInputLandings::enclosingMoveReconnects(*this, input))
                            logRouteTaskDecision("source.input.enclosing_output", input);
                        else if (!has_unstarted_fanout(input))
                            appendMovingConnection(connections.inputs, input);
                        else
                            logRouteTaskDecision("source.input.original_fanout", input);
            }

            connections.cell = reconnect_driver_inputs ? source : nullptr;
            connections.trigger_net = task.net;
            connections.trigger_route_id = task.net->routes[binding_index].route_id;
            PNR_LOG1("ROUT",
                     "routeDesign source route completed in place: net='{}', "
                     "source='{}' ({},{})/{}, reverse_expanded={}, trunk_fragments={}",
                     task.net_name, source->makeName(FULL_NAME_LIMIT),
                     old_coord.x, old_coord.y, old_pos, backward_route.expanded,
                     owner->wires[route_index].size());
            return true;
        }

        if (!reached)
            return fail("driver relocation requires a reached placement");

        std::vector<uint64_t> &tried =
            move_tried_placements[source_cluster_key];
        tried.push_back(placementKey(selected_resource->coord, selected_pos));

        std::unordered_set<rtl::Inst *> endpoints =
            movingFocusEndpointClosure(source);
        std::vector<rtl::Net *> incident =
            incidentRouteNets(endpoints, task.net);
        std::vector<fpga::NetRouteRef> input_routes;
        std::vector<RouteTask> input_tasks;
        std::vector<std::pair<rtl::Net *, std::pair<rtl::Inst *, std::string>>>
            source_ports;
        for (rtl::Net *net : incident)
        {
            // Source relocation can also move a sequential element's clock
            // sink. Its protected tree stays leased and is rebuilt by Clock
            // routing later.
            if (net && pnr::movementDefersProtectedTree(
                           net->route_protected, net->distributed_source))
            {
                clock_routes_dirty =
                    std::any_of(net->routes.begin(), net->routes.end(),
                                [&](const rtl::NetRouteBinding &binding)
                                {
                                    return endpoints.contains(binding.from) ||
                                           endpoints.contains(binding.to);
                                }) ||
                    clock_routes_dirty;
                continue;
            }

            if (!net ||
                (!net->routeCanBePreempted() && !net->distributed_source))
            {
                continue;
            }

            for (size_t index = 0; index < net->routes.size(); ++index)
            {
                const rtl::NetRouteBinding &binding = net->routes[index];
                if (endpoints.contains(binding.to) && binding.from &&
                    binding.to)
                {
                    input_routes.push_back({net, index});
                    input_tasks.push_back(
                        RouteTask{.from = binding.from,
                                  .to = binding.to,
                                  .net = net,
                                  .from_port = binding.from_port,
                                  .to_port = binding.to_port,
                                  .net_name = binding.route_name,
                                  .fanout = !net->distributed_source &&
                                            hasOtherCompleteSourceBinding(
                                                *binding.from,
                                                binding.from_port, &binding)});
                }

                if (endpoints.contains(binding.from) && binding.from &&
                    !binding.from_port.empty())
                {
                    auto key = std::pair<rtl::Inst *, std::string>{
                        binding.from, binding.from_port};
                    bool duplicate = std::any_of(
                        source_ports.begin(), source_ports.end(),
                        [&](const auto &old)
                        { return old.first == net && old.second == key; });
                    if (!duplicate)
                    {
                        source_ports.push_back({net, std::move(key)});
                    }

                }

            }

        }

        // Bindings do not exist for every unfinished input yet. Reconstruct
        // admitted inputs for every packed member so the complete moved source
        // cluster is proven at the selected placement before the scheduler can
        // expose it to other work.
        for (rtl::Inst *member : cluster)
        {
            for (rtl::Conn &sink_conn : member->conns)
            {
                if (!sink_conn.port_ref.peer ||
                    sink_conn.port_ref->type != rtl::Port::PORT_IN ||
                    tech->check_clocked(member->cell_ref->type,
                                        sink_conn.port_ref->name))
                {
                    continue;
                }

                rtl::Conn *driver_conn = sink_conn.follow();
                if (!driver_conn || !driver_conn->inst_ref.peer ||
                    driver_conn->inst_ref->pnr_pending ||
                    !driver_conn->port_ref.peer ||
                    driver_conn->port_ref->is_global ||
                    !driver_conn->inst_ref->cell_ref.peer ||
                    !driver_conn->inst_ref->cell_ref->module_ref.peer ||
                    !driver_conn->inst_ref->cell_ref->module_ref->is_blackbox)
                {
                    continue;
                }

                rtl::Net *input_net = findNetByDesignator(
                    *member, sink_conn.port_ref->designator);
                if (!input_net ||
                    input_net->designatorIsVoid(sink_conn.port_ref->designator))
                {
                    continue;
                }

                std::string driver_port = driver_conn->port_ref->makeName();
                RouteTask input_task{
                    .from = driver_conn->inst_ref.peer,
                    .to = member,
                    .net = input_net,
                    .from_port = driver_port,
                    .to_port = sink_conn.port_ref->makeName(),
                    .net_name = sink_conn.makeNetName(nullptr, FULL_NAME_LIMIT),
                    .fanout = !input_net->distributed_source &&
                              sourceTreeHasCompleteExit(
                                  *driver_conn->inst_ref.peer, driver_port)};
                appendMovingConnection(input_tasks, input_task);
            }

        }

        // The enclosing pass owns the original bindings. A retry at another
        // Takeoff reuses them instead of copying every branch again.
        for (auto *net : incident)
        {
            if (!net || movementDefersProtectedTree(net->route_protected, net->distributed_source))
                continue;
            if (!net->distributed_source)
                MovingRollback::changing(net);
            else
            {
                const auto [count, sites] = MovingRollback::changingLocalRoots(*net, old_coord, selected_resource->coord);
                if (profile_source && count)
                    std::cout << std::format("SOURCE_MOVE_SNAPSHOT net=\"{}\" bindings={} tiles={}\n",
                                             task.net_name, count, sites);
            }
        }
        MovedSourceTrunks output_trunks;
        RouteSearchBudget::expired(nullptr);
        for (rtl::Inst *member : cluster)
        {
            unplaceInst(*member, "route-guided-source-cluster-move");
        }

        for (const fpga::ElementPackingChoice &choice : selected_placements)
        {
            if (!choice.inst || choice.pos < 0 ||
                selected_resource->tryAddAt(choice.inst, choice.pos, false) < 0)
            {
                return fail("selected route-guided cluster placement became "
                            "unavailable");
            }

            choice.inst->coord = selected_resource->coord;
        }

        // Record only failures before child moves can change the incident routes.
        auto *owner = reached->owner;
        if (!output_trunks.planReconnections(*this, incident, endpoints, true))
        {
            if (owner && !owner->child_pass && !InputRepairBudget::stopped() && !routeStageSearchCancelled())
                owner->rejected_outputs.push_back({selected_resource, selected_placements});
            return fail("existing output branch could not reach the selected driver");
        }
        output_trunks.install();
        std::vector<RouteTask> displaced_outputs;
        for (auto &[net, endpoint] : source_ports)
        {
            unrouteSourceTree(*net, endpoint.first, endpoint.second,
                              displaced_outputs, false, true, false, &output_trunks);
            RouteSearchBudget::expired(nullptr);
        }

        fpga::invalidateMovedSinkRoutes(input_routes);
        RouteSearchBudget::expired(nullptr);
        route_first_states.clear();

        // Reuse any leading JUMPs that a restored sibling now owns and lease only the new branch.
        // Called by lease_direct_placement_route() and lease_reached_route() after packing the moved driver.
        // A busy SRC cannot identify the owner or the exact length of the shared path.
        const auto lease_placement_path = [&]
        {
            auto &path = backward_route.fragments;
            const auto &first = path.front();
            auto *tile = fpga->getTile(first.from.x, first.from.y);
            if (output_trunks.trunks.empty() || !tile->cb.src_busy.nodes.testBit(first.jump))
                return lease_trunk(cluster);

            for (const auto &owner : fpga::findNetOwnersByNode(*tile, CB_NODE_SRC, first.jump))
            {
                auto &binding = owner.net->routes[owner.binding_index];
                if (!samePhysicalSource(binding.from, binding.from_port, task.from, task.from_port))
                    continue;
                const auto *live = fpga::routeBindingStorage(binding);
                if (!live || !fpga::isRouteComplete(*live) || live->front().type != Wire::WIRE_TILE_PIN)
                    continue;
                const size_t connected = movingConnectedPrefixSize(binding);
                size_t common = 0;
                while (common + 1 < connected && common + 1 < path.size() &&
                       path[common].type == Wire::WIRE_CROSSBAR && path[common].jump >= 0 &&
                       samePhysicalFragment(path[common], (*live)[common + 1]))
                    ++common;
                if (!common)
                    continue;
                const auto fork = fpga::forkAfter((*live)[common]);
                path.erase(path.begin(), path.begin() + common);
                if (path.front().type == Wire::WIRE_CROSSBAR)
                {
                    path.front().pos = ROUTE_POS_FORK;
                    path.front().owns_dst = false;
                }
                else
                    path.front().owns_from = false;
                if (!lease_trunk(cluster))
                    return false;
                path.insert(path.begin(), fork);
                return true;
            }
            return false;
        };

        // Lease a direct JUMP and its compact or typed Landing at the selected placement.
        // Called by driverMoving() before retracing from the selected placement.
        const auto lease_direct_placement_route = [&]
        {
            const auto &route = backward_route.fragments;
            if (route.size() < 3 || occupied_landing || backward_route.takeoff_needs_preemption ||
                routeStageSearchCancelled())
                return false;
            const auto takeoff = route.front();
            const auto &pin = route.back();
            if (takeoff.type != Wire::WIRE_CROSSBAR || takeoff.pos != ROUTE_POS_SOURCE ||
                takeoff.jump < 0 || takeoff.from == takeoff.to || pin.type != Wire::WIRE_TILE_PIN ||
                takeoff.to != pin.from)
                return false;

            auto *driver_crossbar = fpga->getTile(takeoff.from.x, takeoff.from.y);
            auto *sink_crossbar = fpga->getTile(pin.from.x, pin.from.y);
            if (!driver_crossbar || !sink_crossbar ||
                !routeTileEndpointNodes(*driver_crossbar, *task.from, task.from_port, true).testBit(takeoff.local) ||
                !routeTileInputNodes(*sink_crossbar, *task.to, task.to_port).testBit(pin.local) ||
                sourceLocalOwnedByDifferentEndpoint(*driver_crossbar, takeoff.local, *task.from,
                                                   task.from_port, task.net) ||
                !terminalEntryAvoidsReservedJoints(takeoff.joint, takeoff.joint2,
                    fpga::packedInputJointReservations(*driver_crossbar)))
                return false;

            const auto landing = std::span(route).subspan(1, route.size() - 2);
            const auto reserved = fpga::packedInputJointReservations(*sink_crossbar, task.to, task.to_port);
            const auto &entry = landing.front();
            if (entry.type == Wire::WIRE_CROSSBAR)
            {
                if (landing.size() != 1 || entry.jump >= 0 || entry.from != pin.from ||
                    entry.to != pin.from || entry.local != takeoff.dst ||
                    !terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2, reserved))
                    return false;
            }
            else
            {
                int node = takeoff.dst;
                int type = fpga::CB_NODE_DST;
                for (const auto &edge : landing)
                {
                    if (edge.type != Wire::WIRE_ROUTE_EDGE || edge.from != pin.from || edge.to != pin.from ||
                        edge.from_node_type != type || edge.from_node != node)
                        return false;
                    node = edge.to_node;
                    type = edge.to_node_type;
                    if (type == fpga::CB_NODE_JOINT)
                    {
                        if (reserved.testBit(node))
                            return false;
                    }
                    else if (type != fpga::CB_NODE_LOCAL ||
                        (node != pin.local && (sink_crossbar->isPinNodeLeased(node) ||
                                               inputLocalReserved(*sink_crossbar, node))))
                        return false;
                }
                if (type != fpga::CB_NODE_LOCAL || node != pin.local)
                    return false;
            }

            fillTilePinEndpoint(backward_route.fragments.back(), *task.to,
                                task.to_port, fpga::TILE_PIN_INPUT);
            if (!lease_placement_path())
                return false;
            PNR_LOG1("ROUT", "Moving driver revalidated direct placement route: net='{}', source=({},{})/{}, "
                     "takeoff={} landing={}", task.net_name, selected_resource->coord.x,
                     selected_resource->coord.y, selected_pos, takeoff.jump, takeoff.dst);
            return true;
        };
        bool leased = lease_direct_placement_route();
        BackwardTakeoffRoute committed_retrace;
        // Lease the occupied path unless its exact Landing cut or sole Takeoff already failed.
        // Called by search_trunk() for a short reached path and run_backward() for a fixed-site arrival.
        finish_fixed_occupied = [&](const BackwardTakeoffRoute &trunk, const TrunkLanding *landing)
        {
            if (landing && !rejected_landing_cuts.empty() && landing_cut_was_rejected(trunkLandingCuts(*landing)))
                return false;
            // When the Landing is free, the occupied Takeoff is the candidate under test.
            // A different occupied Landing can require a different set of replacements.
            const auto *takeoff = !landing && trunk.takeoff_needs_preemption && !trunk.fragments.empty()
                ? &trunk.fragments.front() : nullptr;
            const bool check_src = takeoff && takeoff->type == Wire::WIRE_CROSSBAR &&
                takeoff->jump >= 0 && trunk.source_tile;
            if (check_src && !refused_departures.empty())
            {
                const auto it = refused_departures.find(trunk.source_tile);
                if (it != refused_departures.end() && it->second.testBit(takeoff->jump))
                    return false;
            }
            auto saved_route = std::move(backward_route);
            auto saved_landing = std::move(occupied_landing);
            backward_route = trunk;
            occupied_landing = landing ? std::optional{*landing} : std::nullopt;
            if (!backward_route.fragments.empty() &&
                backward_route.fragments.back().type == Wire::WIRE_TILE_PIN)
                fillTilePinEndpoint(backward_route.fragments.back(), *task.to, task.to_port,
                                    fpga::TILE_PIN_INPUT);
            leased_retraced_path = lease_trunk(cluster);
            if (leased_retraced_path)
                committed_retrace = std::move(backward_route);
            else if (replacement_rejected)
            {
                if (check_src)
                    refused_departures[trunk.source_tile].setBit(takeoff->jump);
                reached->replacement_refused = true;
                reject_current_route();
            }
            backward_route = std::move(saved_route);
            occupied_landing = std::move(saved_landing);
            return leased_retraced_path;
        };
        if (!leased)
        {
            const bool traced = search_trunk(true, cluster);
            if (leased_retraced_path)
            {
                backward_route = std::move(committed_retrace);
                leased = true;
            }
            else if (traced)
            {
                if (!backward_route.fragments.empty() &&
                    backward_route.fragments.back().type == Wire::WIRE_TILE_PIN)
                    fillTilePinEndpoint(backward_route.fragments.back(), *task.to, task.to_port,
                                        fpga::TILE_PIN_INPUT);
                leased = lease_trunk(cluster);
            }
            // A bounded fixed search need not rediscover the free path that reached this slot.
            // Check packing again before committing that path with live leases.
            // Revalidate a free multi-JUMP route after the fixed search runs out of alternatives.
            // Called by driverMoving() after packing a reached driver.
            // Each fragment crosses distinct Tile reservations and may use a different encoding.
            const auto lease_reached_route = [&]
            {
                const auto &route = reached->trunk.fragments;
                if (routeStageSearchCancelled() || reached->occupied_landing ||
                    reached->trunk.takeoff_needs_preemption || route.size() < 4)
                    return false;
                const auto &takeoff = route.front();
                const auto &pin = route.back();
                if (takeoff.type != Wire::WIRE_CROSSBAR || takeoff.pos != ROUTE_POS_SOURCE ||
                    takeoff.jump < 0 || pin.type != Wire::WIRE_TILE_PIN || takeoff.to == pin.from)
                    return false;
                auto *driver = fpga->getTile(takeoff.from.x, takeoff.from.y);
                auto *sink = fpga->getTile(pin.from.x, pin.from.y);
                if (!driver || !sink ||
                    !routeTileEndpointNodes(*driver, *task.from, task.from_port, true).testBit(takeoff.local) ||
                    !routeTileInputNodes(*sink, *task.to, task.to_port).testBit(pin.local) ||
                    sourceLocalOwnedByDifferentEndpoint(*driver, takeoff.local, *task.from, task.from_port, task.net))
                    return false;
                for (const Wire &edge : std::span(route).first(route.size() - 1))
                {
                    auto *tile = fpga->getTile(edge.to.x, edge.to.y);
                    if (edge.type == Wire::WIRE_CROSSBAR)
                    {
                        tile = fpga->getTile(edge.from.x, edge.from.y);
                        if (!tile || !terminalEntryAvoidsReservedJoints(edge.joint, edge.joint2,
                                tile == sink && edge.jump < 0
                                    ? fpga::packedInputJointReservations(*sink, task.to, task.to_port)
                                    : fpga::packedInputJointReservations(*tile)))
                            return false;
                    }
                    else if (edge.type != Wire::WIRE_ROUTE_EDGE || !tile || !edge.owns_dst ||
                        (edge.to_node_type == fpga::CB_NODE_JOINT && (tile == sink
                            ? fpga::packedInputJointReservations(*sink, task.to, task.to_port)
                            : fpga::packedInputJointReservations(*tile)).testBit(edge.to_node)) ||
                        (edge.to_node_type == fpga::CB_NODE_LOCAL && !(tile == sink && edge.to_node == pin.local) &&
                            (tile->isPinNodeLeased(edge.to_node) || inputLocalReserved(*tile, edge.to_node))))
                        return false;
                }
                backward_route = reached->trunk;
                occupied_landing.reset();
                fillTilePinEndpoint(backward_route.fragments.back(), *task.to, task.to_port, fpga::TILE_PIN_INPUT);
                return lease_placement_path();
            };
            if (!leased)
                leased = lease_reached_route();
            if (leased)
                PNR_LOG1("ROUT",
                         "Moving driver fixed route: net='{}', placement_fragments={}, routed_fragments={}",
                         task.net_name, placement_fragments, backward_route.fragments.size());
        }

        if (!leased)
        {
            reached->replacement_refused |= replacement_rejected;
            return fail("proven backward trunk could not be committed after move");
        }

        // A later trunk succeeded at this site. If reconnecting an input fails,
        // an earlier refusal must not stop the search for other driver sites.
        reached->replacement_refused = false;
        if (backward_route.fragments.front().type != Wire::WIRE_FORK)
            prependSourceEndpoint(backward_route.fragments, *task.from, task.from_port);
        task.to->wires.emplace_back(std::move(backward_route.fragments));
        size_t route_index = task.to->wires.size() - 1;
        size_t binding_index = fpga::attachNetRoute(
            *task.net, *task.to, route_index, task.from, task.to,
            task.from_port, task.to_port, task.net_name);
        fpga::registerNetRouteTiles(*task.net, task.to->wires.back(),
                                    binding_index);

        // Publish placement metadata before nested moves inspect this parent.
        // A later child failure must not leave new coordinates with old outline
        // data.
        for (rtl::Inst *member : cluster)
        {
            if (!member || !member->tile.peer)
                continue;
            reopenMovedPlacement(*this, *member);
        }

        route_changed = route_progress = true;
        if (source_moved)
            *source_moved = true;

        connections.inputs = std::move(input_tasks);
        connections.outputs = std::move(displaced_outputs);
        collectMovedConnections(cluster, task, connections);
        connections.cell = source;
        connections.trigger_net = task.net;
        connections.trigger_route_id = task.net->routes[binding_index].route_id;
        PNR_LOG1("ROUT",
                 "routeDesign source move routed-first: net='{}', source='{}' "
                 "({},{})/{} -> ({},{})/{}, reverse_expanded={}, "
                 "trunk_fragments={}, inputs={}, displaced_outputs={}",
                 task.net_name, source->makeName(FULL_NAME_LIMIT), old_coord.x,
                 old_coord.y, old_pos, selected_resource->coord.x,
                 selected_resource->coord.y, selected_pos, backward_route.expanded,
                 task.to->wires.back().size(), connections.inputs.size(), connections.outputs.size());
        return true;
    };
    return route_from_sink();
}

// Find a new sink placement or use Moving Trunks for an eligible upstream driver.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeMovingConnections() and
// RouteDesign::routeTaskOrFail(), with calls in 7.4_moving_destination_to_io.cpp, moving_fixed_cells.cpp,
// moving_test.cpp, source_candidate_inputs.cpp and source_exhausted_retry.cpp.
bool RouteDesign::moveUnfinishedDestination(RouteTask &task,
                                            std::vector<RouteTask> *moved_tasks,
                                            std::string *fail_reason,
                                            bool allow_source_relocation)
{
    return routeWithSinkMoving(task, moved_tasks, fail_reason, allow_source_relocation);
}

// Move a downstream sink, finish its cuts, and return unresolved connections to its parent.
// Called by moveUnfinishedDestination(), rerouteMovedOutputs(), routeWithDriverMoving(), routeMovingConnections() and routeTaskOrFail().
bool RouteDesign::routeWithSinkMoving(RouteTask &task, std::vector<RouteTask> *moved_tasks,
                             std::string *fail_reason, bool allow_source_relocation,
                             MovingConnectionFailure *parent_failure, bool *needs_child_moves,
                             bool *driver_attempted)
{
    ActiveRouteRequest repair(*this, task, true);
    return repair.finish(moveUnfinishedDestinationImpl(
        task, moved_tasks, fail_reason, allow_source_relocation, parent_failure, needs_child_moves, driver_attempted));
}

// Dispatch sink relocation and keep its input and output neighbors held when requested by the enclosing pass.
// Called by RouteDesign::routeWithSinkMoving().
bool RouteDesign::moveUnfinishedDestinationImpl(RouteTask &task,
                                                 std::vector<RouteTask> *moved_tasks,
                                                 std::string *fail_reason,
                                                 bool allow_source_relocation,
                                                 MovingConnectionFailure *parent_failure, bool *needs_child_moves,
                                                 bool *driver_attempted)
{
    if (routeTaskIsComplete(task))
        return true;

    rtl::Inst *target = movingPlacementTarget(task.to);
    const bool io_sink = target && isIoBuffer(*target, Tech::current().buffers_ports);
    std::string source_reason;
    if (target && target->tile.peer && (target->outline.fixed || io_sink) &&
        allow_source_relocation && !needs_child_moves && !routeStageSearchCancelled())
    {
        // A sink from an older run may require relocation of its upstream driver.
        const bool complete = routeWithDriverMoving(task, moved_tasks, &source_reason);
        PNR_LOG1("ROUT",
                 "Moving fixed destination source routing: net='{}', "
                 "complete={}, reason='{}'",
                 task.net_name, complete, source_reason);
        if (complete)
        {
            PNR_ASSERT(routeTaskIsComplete(task),
                       "fixed-sink source routing left the current connection unfinished");
            task.search.clear();
            if (fail_reason)
                fail_reason->clear();
            return true;
        }

    }

    if (io_sink)
    {
        if (fail_reason)
            *fail_reason = source_reason.empty() ? "I/O sink has no relocation candidate"
                                                 : std::move(source_reason);
        return false;
    }

    return moveSinkAndReconnect(task, moved_tasks, &task, fail_reason, false, nullptr, parent_failure,
                                needs_child_moves, driver_attempted);
}

// Find the movable placement represented by a logical routing endpoint.
// Called by RouteDesign::failRouting(), RouteDesign::moveUnfinishedDestinationImpl(),
// RouteDesign::routeMovingConnections(), RouteDesign::repairTaskGapsImpl(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::routeTaskOrFail() and visitMovingConnection().
// The physical placement owner is reached through the generated endpoint's connections.
rtl::Inst *pnr::movingPlacementTarget(rtl::Inst *inst)
{
    if (!inst || inst->tile.peer || !isGeneratedPassthroughInst(inst))
    {
        return inst;
    }

    for (rtl::Conn &conn : inst->conns)
    {
        if (!conn.port_ref.peer)
        {
            continue;
        }

        if (conn.port_ref->type == rtl::Port::PORT_OUT && !conn.peer)
        {
            for (auto *sink_ref : rtl::Conn::getSinks(conn))
            {
                rtl::Conn *sink =
                    sink_ref ? rtl::Conn::fromBase(sink_ref) : nullptr;
                if (sink && sink->inst_ref.peer && sink->inst_ref->tile.peer)
                {
                    return sink->inst_ref.peer;
                }

            }

        }

        else
        {
            rtl::Conn *driver = conn.follow();
            if (driver && driver->inst_ref.peer && driver->inst_ref->tile.peer)
            {
                return driver->inst_ref.peer;
            }

        }

    }

    return inst;
}

// Store every completed cluster member directly so later endpoint checks are cheap; route-tree invalidation explicitly clears these marks when needed.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeMovingConnections(),
// RouteDesign::preemptLandingTerminal(), RouteDesign::preemptTakeoff() and
// RouteDesign::sourceTreeTouchesFinishedInst().
bool pnr::movingInstIsFinished(const std::unordered_set<uintptr_t> &finished,
                          const rtl::Inst *inst)
{
    return inst && finished.contains(reinterpret_cast<uintptr_t>(inst));
}

namespace
{

constexpr int MOVING_NO_CANDIDATE_BLOCK_EPOCHS = 1;

} // namespace

// Check the Moving focus and its cached generated endpoint chain for this endpoint.
// Called by RouteDesign::routeMovingConnections(), RouteDesign::routeDesign() and RouteDesign::taskMatchesMovingFocus().
bool RouteDesign::movingFocusContainsEndpoint(MovingStageState<RouteTask> &moving,
                                             rtl::Inst *endpoint)
{
    if (!moving_focus_inst)
    {
        return false;
    }

    if (moving.cached_focus != moving_focus_inst)
    {
        moving.cached_focus = moving_focus_inst;
        moving.cached_endpoints =
            movingFocusEndpointClosure(moving_focus_inst);
    }

    return endpoint && moving.cached_endpoints.contains(endpoint);
}

// Decide whether the task belongs to the current source or destination Moving focus.
// Called by RouteDesign::routeMovingConnections(), routeDesign() and routeRepairRestarts().
bool RouteDesign::taskMatchesMovingFocus(MovingStageState<RouteTask> &moving,
                                        const RouteTask &task)
{
    if (moving_trunks_stage)
    {
        return movingFocusContainsEndpoint(moving, task.from);
    }

    return movingFocusContainsEndpoint(moving, task.from) ||
           movingFocusContainsEndpoint(moving, task.to);
}

// Derive the relocation cooldown from the placements already tried for the cluster.
// Called by RouteDesign::routeMovingConnections() and RouteDesign::routeDesign().
int RouteDesign::movingCooldownEpochs(rtl::Inst *inst) const
{
    if (!inst)
    {
        return MOVING_NO_CANDIDATE_BLOCK_EPOCHS;
    }

    auto tried_it = move_tried_placements.find(movingClusterKey(inst));
    size_t tried_count = tried_it == move_tried_placements.end()
                             ? 0
                             : tried_it->second.size();
    return std::max(MOVING_NO_CANDIDATE_BLOCK_EPOCHS,
                    2 + static_cast<int>(tried_count / 4));
}

// Remove finished Moving tasks and report how many were retired.
// Called by RouteDesign::routeMovingConnections(), RouteDesign::restoreMovingDeferredTasks() and RouteDesign::routeDesign().
size_t RouteDesign::dropCompletedMovingTasks(std::vector<RouteTask> &tasks, const char *queue_name)
{
    size_t dropped = retireCompletedMovingTasks(tasks);
    if (dropped != 0)
    {
        PNR_LOG1(
            "ROUT",
            "routeDesign moving: dropped {} already-complete tasks from {}",
            dropped, queue_name);
    }

    return dropped;
}


// Finish the current Moving connection and its incident work before dispatching another connection.
// Called by RouteDesign::routeDesign() and Moving scheduler regressions.
// Each connection has an independent physical binding and may be completed by a preceding recursive move.
bool RouteDesign::routeMovingConnections(
    std::span<route_detail::RouteStageReport> stage_reports)
{
    const auto stage = moving_trunks_stage ? MOVING_TRUNKS_STAGE_INDEX
                                           : MOVING_DESTINATIONS_STAGE_INDEX;
    auto &report = stage_reports[stage];
    std::string_view name = moving_trunks_stage ? "Moving Trunks" : "Moving destinations";
    for (RouteTask &task : route_todo)
    {
        if (routeStageSearchCancelled())
            break;
        const bool was_complete = routeTaskIsComplete(task);
        report.attempted += !was_complete;
        if (!routeTaskOrFail(task, name, true, true))
            break;
        task.remove_after_pass = true;
        ++report.completed;
        if (!was_complete)
            noteRouteTaskRetired();
    }
    std::erase_if(route_todo, [](const RouteTask &task) { return task.remove_after_pass; });
    report.remaining_tasks = stageRemainingTasks(stage);
    updateRouteProgressRemaining(report.remaining_tasks);
    return route_todo.empty() && !routeStageSearchCancelled();
}

// Collect the pending seed drivers by physical source port.
// Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch().
// Each live task carries a separate source key and queue disposition.
std::unordered_set<std::string> RouteDesign::collectMovingSeedSources(
    std::vector<RouteTask> &tasks, bool active)
{
    std::unordered_set<std::string> sources;
    if (!active)
        return sources;

    for (RouteTask &task : tasks)
    {
        canonicalizeRouteTaskSource(task);
        if (!task.remove_after_pass && !task.fanout && task.from &&
            !routeTaskIsComplete(task))
            sources.insert(sourceRouteKey(task.from, task.from_port));
    }

    return sources;
}

// Check whether the task's driver still has a seed waiting for routing.
// Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch().
bool RouteDesign::movingSourceSeedPending(
    const std::unordered_set<std::string> &sources, const RouteTask &task)
{
    return !sources.empty() && task.from &&
           sources.contains(sourceRouteKey(task.from, task.from_port));
}

namespace pnr
{

// Attach a moved input to the same driver's completed LOCAL or sibling Landing.
// Called by RouteDesign::reuseMovedConnection().
static bool reuseCompletedMovedInput(RouteDesign &router, RouteDesign::RouteTask &task)
{
    if (!task.net || !task.from || !task.to || !task.to->tile.peer)
        return false;
    const auto found = task.net->findRouteBinding(
        task.from, task.to, task.from_port, task.to_port, task.net_name);
    if (found.index < task.net->routes.size())
    {
        const auto *stored = fpga::routeBindingStorage(task.net->routes[found.index]);
        if (stored && fpga::isRouteComplete(*stored))
            return false;
    }

    const auto targets = route_detail::routeTileCandidates(*task.to, task.to_port, false);
    RouteDesign::FanoutBranchIndex completed_input;
    bool has_free_input = false;
    for (Tile *tile : targets)
    {
        if (!tile)
            continue;
        const NodeMask pins = route_detail::routeTileInputNodes(*tile, *task.to, task.to_port);
        const NodeMask busy = tile->pin_state.leased_nodes | tile->cb.local_busy.nodes;
        has_free_input |= (pins & ~busy) != NodeMask{};
        const NodeMask occupied = pins & busy;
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
                        !base || base->size() < 2 || !fpga::isRouteComplete(*base) ||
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

    if (attachSharedDestinationLocalFanout(task, completed_input, targets))
        return true;
    if (!has_free_input || !task.fanout)
        return false;

    completed_input.endpoints_by_tile.clear();
    // A free input LOCAL can branch through the same Landing as another LOCAL.
    for (const auto &source : completeIndexedFanoutSeedBindings(router, *task.from, task.from_port))
    {
        auto &binding = *source.binding;
        const auto *route = fpga::routeBindingStorage(binding);
        if (!samePhysicalSource(binding.from, binding.from_port, task.from, task.from_port) ||
            !route || route->size() < 2 || !fpga::isRouteComplete(*route))
            continue;
        const auto &terminal = route->back();
        if (terminal.type != Wire::WIRE_TILE_PIN || terminal.endpoint().pin_dir != fpga::TILE_PIN_INPUT)
            continue;
        const auto tile = std::ranges::find_if(targets, [&](const Tile *target)
        { return target && sameCoord(target->coord, terminal.from); });
        if (tile != targets.end())
            completed_input.endpoints_by_tile[*tile].push_back(
                {binding.owner, binding.route_index, route->size() - 1});
    }
    return attachSharedDestinationLocalFanout(task, completed_input, targets);
}

// Reconnect an incident input through Landing already reached by the same source.
// Called by RouteDesign::moveInputSources() and RouteDesign::rerouteMovedOutputs().
// Reuse the source's completed Landing at the input's current placement.
// Called by moveInputSources() and rerouteMovedOutputs().
bool RouteDesign::reuseMovedConnection(RouteTask &task)
{
    canonicalizeRouteTaskSource(task);
    if (routeTaskIsComplete(task))
        return true;
    if (!task.net || !task.from || !task.to || routeStageSearchCancelled())
        return false;

    task.fanout = sourceTreeHasCompleteExit(*task.from, task.from_port);
    if (reuseCompletedMovedInput(*this, task))
    {
        task.search.clear();
        fanout_branch_indexes.clear();
        route_changed = route_progress = true;
        ++route_stats.completed;
        ++route_stats.new_completed;
        logRouteTaskDecision("moving.reuse_terminal", task, "completed source Landing");
        return true;
    }


    return false;
}
} // namespace pnr
