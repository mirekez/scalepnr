#pragma once

#include <algorithm>


#include "RouteHelpers.h"
#include "Wire.h"

#include <functional>
#include <iosfwd>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace fpga
{

// Read-only, dynamically activated search diagnostics; no routing state is
// stored here.
class RouteSearchTrace
{
  public:
    inline static thread_local RouteSearchTrace *current = nullptr;

    // Install the new route-search trace as the current observer.
    // Constructed by derived route-search observers, including RouteCongestionTrace.
    RouteSearchTrace() : previous(current)
    {
        current = this;
    }

    // Unlink this observer from the active route-search trace chain.
    // Called when a derived route-search observer leaves scope.
    // Nested trace observers form a linked chain that must be followed to unlink this observer.
    virtual ~RouteSearchTrace()
    {
        auto **link = &current;
        while (*link && *link != this)
            link = &(*link)->previous;
        if (*link == this)
            *link = previous;
    }

    // Prevent copying the active RouteSearchTrace scope.
    // A deleted overload has no call sites.
    RouteSearchTrace(const RouteSearchTrace &) = delete;
    // Prevent assignment of the active RouteSearchTrace scope.
    // A deleted overload has no call sites.
    RouteSearchTrace &operator=(const RouteSearchTrace &) = delete;
    // Provide the destination stream for route-search events.
    // Called by RouteDesign::driverMoving(), RouteRepair::repairFromSource(), RouteRepair::run() and RouteRepair::traceRepairDecision().
    virtual std::ostream &stream() = 0;
    // Expose the observed Tile state to the active route-search trace.
    // Called by RouteRepair::traceRepairDecision().
    virtual void snapshot(Tile &tile) = 0;

  private:
    RouteSearchTrace *previous;
};

struct NetRouteRef
{
    rtl::Net *net = nullptr;
    size_t binding_index = 0;
};

// Deterministic ownership work counters, independent of wall-clock timing.
struct OwnershipQueryWork
{
    size_t queries = 0;
    size_t binding_resolutions = 0;
    size_t fragment_visits = 0;
    size_t tile_builds = 0;
};

// Read physical node use in route fragments; repair and owner queries share these identity and ownership rules.
// Called by RouteDesign::preemptLocalConstBranch(), RouteDesign::preemptTakeoff(),
// RouteOwnerQueries::allMatch(), RouteRepair::collectSharedRepairEdges(), auditTileCongestionImpl(),
// findNetRoutesByNode(), installRetainedFork(), privateLandingJoints(), proveConstCanUseOtherWay(),
// repairBoundaryIsUnshared(), traceHistoryOwnerLookup() and visitNodeRoutes().
bool routeUsesNode(std::span<const Wire> route, const Tile &tile,
                  CBNodeNameType type, int node, bool transit_only,
                  bool owned_only, OwnershipQueryWork *work = nullptr);

// Preserve a sibling's shared leases from the half-open range being removed.
// Called by RouteDesign::routeFanoutConnection(), RouteRepair::repairFromSource(), attachNetRoute(),
// eraseRouteSuffix(), groundFromSiblingAnchor(), installRetainedFork(), invalidateMovedSinkRoute(),
// invalidateMovedSinkRoutes(), unrouteNet(), unrouteNetRoute(), unrouteNetRouteTree() and
// unrouteNetRoutesFromNodes().
void preserveSurvivingSourcePrefix(
    rtl::Net &net, size_t binding_index,
    const std::unordered_set<const rtl::NetRouteBinding *> *excluded = nullptr,
    size_t first_removed_fragment = 0,
    size_t end_removed_fragment = std::numeric_limits<size_t>::max());

// Refresh registrations after replacement, visiting only affected route Tiles.
// Called by RouteRepair::repairFromSource(), RouteRepair::run(), attachNetRoute(), eraseRouteSuffix(),
// groundFromSiblingAnchor(), installRetainedFork(), retargetNetRouteBindings(), unrouteNet(),
// unrouteNetRoute(), unrouteNetRouteTree(), unrouteNetRoutesFromNodes() and unrouteSourceRouteTree().
// Surviving bindings must be reindexed on each affected Tile after the routes change.
void refreshNetRouteTiles(rtl::Net &net,
                         const std::vector<std::vector<Wire>> &affected);

// Search-local, bounded tile owner index; predicates run anew on every call.
// Route publication/unroute invalidates it via routeMutationRevision(). Raw
// fragment edits must be published before querying; predicates must be
// read-only.
class RouteOwnerQueries
{
  public:
    // Check the matching owners of a typed Tile node against the supplied condition.
    // Called by RouteRepair::visitGapHop(), RouteRepair::repairFromSource(), releaseFragmentWithOwners() and
    // releaseTypedNode(), with calls in owner_working_set.cpp and ownership_query_work.cpp.
    bool allMatch(Tile &tile, CBNodeNameType type, int node,
                  const std::function<bool(const NetRouteRef &)> &accept,
                  bool transit_only = false);

    // Return the recorded amount of work performed by route-owner lookups.
    // Called by clearRouteLeases() and releaseRouteFragmentLease(), with calls in owner_working_set.cpp and ownership_query_work.cpp.
    const OwnershipQueryWork &work() const
    {
        return counts;
    }

  private:
    struct Owner
    {
        NetRouteRef ref;
        bool transit = false;
    };

    using OwnersByNode = std::unordered_map<uint32_t, std::vector<Owner>>;
    std::unordered_map<Tile *, OwnersByNode> tiles;
    uint64_t revision = uint64_t(-1);
    OwnershipQueryWork counts;
};

// One numeric route resource at which a route suffix may be detached.
struct RouteCutNode
{
    Coord tile;
    CBNodeNameType type = CB_NODE_JUMP;
    int node = -1;
};

struct CongestionAudit
{
    size_t leased_nodes = 0;
    size_t orphan_leases = 0;
    size_t missing_leases = 0;
    size_t missing_registrations = 0;
    size_t stale_registrations = 0;
    size_t conflicting_driver_nodes = 0;
};

// Search-scoped spatial index built independently of Tile registrations.
// Rebuild after route geometry or the design registry changes; lease masks
// remain live.
class CongestionAuditIndex
{
  public:
    // Bindings are processed contiguously, so the last entry deduplicates repeated visits without a second per-tile hash table or copies of route fragments.
    // Called by RouteCongestionTrace::~RouteCongestionTrace(), RouteDesign::failRouting(),
    // RouteDesign::routeDesign() and dumpBackwardTerminalReport(), with calls in cut_preview_work.cpp,
    // fanout_gap_replay.cpp, owner_working_set.cpp, packing_perf.cpp and route_region_replay.cpp.
    // Each binding and its fragments contribute a distinct owner to the affected coordinates.
    explicit CongestionAuditIndex(const std::vector<rtl::Net *> &design_nets);

    // Return the design nets available to the congestion audit.
    // Called by auditTileCongestion().
    const std::unordered_set<rtl::Net *> &nets() const
    {
        return design_nets;
    }

    // Return an immutable empty range for coordinates untouched by any live route.
    // Called by auditTileCongestionImpl().
    const std::vector<NetRouteRef> &bindings(Coord tile) const;

  private:
    std::unordered_set<rtl::Net *> design_nets;
    std::unordered_map<uint64_t, std::vector<NetRouteRef>> by_tile;
};

// Audit a Tile's leases and owners by scanning the supplied design nets.
// Called by RouteDesign::failRouting() and RouteRepair::repairFromSource(), with calls in Mesh.cpp,
// arena_test.cpp, basic_detour.cpp, basic_free_detour.cpp, basic_landing_detour.cpp,
// basic_local_templates.cpp, basic_search_budget.cpp, basic_transit_local.cpp, fanout_complete_input.cpp,
// fanout_docking_owner.cpp, fanout_gap_replay.cpp, fanout_local_trunk.cpp, fanout_numeric_landing.cpp,
// fanout_numeric_seed.cpp, fanout_search_budget.cpp, fanout_shared_input_repair.cpp,
// fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp, fanout_transit_local.cpp,
// fanout_trunk_handoff.cpp, fixed_endpoint_preemption.cpp, fixed_endpoint_routing.cpp,
// landing_preemption.cpp, incremental_constant_packing.cpp, incremental_landing_packing.cpp,
// lease_release_owner_work.cpp, moving_test.cpp, moving_tile_reentry.cpp, packing_perf.cpp,
// partial_preemption.cpp, recursive_moving.cpp, routing_test.cpp, source_fallback_precedence.cpp,
// source_input_frontier.cpp and src/tests/pnr/pnr.cpp.
//
// Read-only, exhaustive diagnostic. Reconstruct owners from live fragments, independently of the Tile binding
// index, and print numeric state plus proof for every claim. Supply all design nets to detect missing Tile
// registrations.
CongestionAudit auditTileCongestion(Tile &tile, std::ostream &out,
                                    const std::vector<rtl::Net *> &design_nets);
// Audit a Tile's leases and owners using the prebuilt binding index.
// Called by RouteCongestionTrace::blocked(), RouteCongestionTrace::~RouteCongestionTrace(),
// RouteDesign::failRouting(), RouteDesign::sinkMoving(), RouteDesign::routeDesign() and
// dumpBackwardTerminalReport(), with calls in cut_preview_work.cpp, fanout_gap_replay.cpp,
// owner_working_set.cpp, packing_perf.cpp and route_region_replay.cpp.
CongestionAudit auditTileCongestion(Tile &tile, std::ostream &out,
                                    const CongestionAuditIndex &index);
// Invalidates diagnostics and request-local free-search snapshots after route edits.
// Called by RouteCongestionTrace::blocked(), RouteCongestionTrace::sameSnapshot(),
// RouteCongestionTrace::~RouteCongestionTrace(), RouteDesign::sinkMoving(),
// RouteOwnerQueries::allMatch(), RouteRepair::RepairPhaseTimer::RepairPhaseTimer() and
// RouteRepair::RepairPhaseTimer::~RepairPhaseTimer(), with calls in cut_preview_work.cpp,
// fanout_gap_replay.cpp, lease_release_owner_work.cpp, packing_perf.cpp, repair_trace_snapshots.cpp and
// route_region_replay.cpp.
uint64_t routeMutationRevision();

// Read-only footprint of a suffix cut: excludes retained-prefix anchors and resources still owned by another live binding.
// Used in moving_test.cpp.
//
// LOCAL includes its pin lease.
std::vector<RouteCutNode>
previewNetRouteCut(rtl::Net &net, size_t binding_index,
                   const std::vector<RouteCutNode> &cuts);

// Physical dependencies, including shared replicas and fork arrivals whose owns_dst flag is false.
// Called by RouteDesign::preemptLandingTerminal(), RouteDesign::preemptLocalConstBranch(),
// RouteDesign::preemptTakeoff(), RouteRepair::repairFromSource() and unrouteNetRoutesFromNodes(), with calls in
// basic_landing_detour.cpp, cut_preview_work.cpp, destination_direct_move.cpp, fanout_docking_owner.cpp,
// fanout_gap_replay.cpp, fanout_shared_terminal_gap.cpp, landing_preemption.cpp,
// lease_release_owner_work.cpp, moving_foreign_victim.cpp, moving_partial_routing.cpp,
// moving_preemption_cycle.cpp, moving_source_exit_preemption.cpp, moving_test.cpp, partial_preemption.cpp,
// route_region_replay.cpp, source_fallback_precedence.cpp, source_local_output.cpp and
// truncated_shared_prefix.cpp.
//
// Only bindings passing through a cut are selected.
std::vector<NetRouteRef>
findNetRouteCutVictims(const std::vector<RouteCutNode> &cuts,
                       OwnershipQueryWork *work = nullptr);
// Predict the affected suffixes and surviving owners before applying the cuts.
// Called by RouteDesign::preemptLandingTerminal(), RouteDesign::preemptTakeoff() and previewNetRouteCut(),
// with calls in basic_landing_detour.cpp, cut_preview_work.cpp, fanout_gap_replay.cpp,
// landing_preemption.cpp, moving_test.cpp, partial_preemption.cpp and source_fallback_precedence.cpp.
std::vector<RouteCutNode>
previewNetRouteCuts(const std::vector<NetRouteRef> &victims,
                    const std::vector<RouteCutNode> &cuts,
                    bool preserve_downstream = false,
                    OwnershipQueryWork *work = nullptr);


// Opt-in history for an exact RTL net (SCALEPNR_ROUTE_HISTORY_NET). Records
// complete before/after route trees, including the task causing preemption.

class RouteHistoryScope
{
  public:
    // Record the acting net and initial watched lease for a route-history scope.
    // Called by RouteRepair::repairFromSource(), RouteRepair::run(),
    // TaskCongestionDiagnostic::TaskCongestionDiagnostic(), attachNetRoute(), detachNetRouteDestinationImpl(),
    // discardNetBranch(), preserveSurvivingSourcePrefix(), registerNetRouteTilesFrom(),
    // trimNetRouteToTakeoff(), truncateNetRoute(), unrouteLastRouteStep(), unrouteNetBranch(),
    // unrouteNetRoute(), unrouteNetRouteFromNodes() and unrouteNetRouteTree(), with calls in routing_test.cpp.
    RouteHistoryScope(rtl::Net *net, const char *operation,
                      std::string_view actor = {});
    // Report the watched lease change and restore the enclosing route-history actor.
    // Called on scope exit in RouteRepair::repairFromSource(), RouteRepair::run(),
    // TaskCongestionDiagnostic::TaskCongestionDiagnostic(), attachNetRoute(), detachNetRouteDestinationImpl(),
    // discardNetBranch(), preserveSurvivingSourcePrefix(), registerNetRouteTilesFrom(),
    // trimNetRouteToTakeoff(), truncateNetRoute(), unrouteLastRouteStep(), unrouteNetBranch(),
    // unrouteNetRoute(), unrouteNetRouteFromNodes() and unrouteNetRouteTree(), with calls in routing_test.cpp.
    ~RouteHistoryScope();
    // Prevent copying the active RouteHistoryScope scope.
    // A deleted overload has no call sites.
    RouteHistoryScope(const RouteHistoryScope &) = delete;
    // Prevent assignment of the active RouteHistoryScope scope.
    // A deleted overload has no call sites.
    RouteHistoryScope &operator=(const RouteHistoryScope &) = delete;

  private:
    rtl::Net *selected = nullptr;
    rtl::Net *watched_net = nullptr;
    bool watched_lease = false;
    bool watch_valid = false;
    const char *operation;
    std::string_view previous_actor;
    bool active = false;
    size_t id = 0;
};

// Attach committed storage.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::routeDistributedLocalTask(), RouteDesign::routeFanoutConnection(),
// RouteDesign::routeNetTaskImpl(), RouteRepair::repairFromSource(),
// Tech::basic_string::char_traits::allocator::readDesignState(), attachSharedDestinationLocalFanout(),
// routeTaskTree(), routeTaskTreeBatch() and traceMovingConnection(), with calls in Mesh.cpp, arena_test.cpp,
// basic_landing_detour.cpp, cut_preview_work.cpp, destination_direct_move.cpp, destination_input_order.cpp,
// destination_input_preemption.cpp, destination_output_island.cpp, destination_prefix_output.cpp,
// destination_retained_shared_ce.cpp, destination_triangle.cpp, fanout_complete_input.cpp,
// fanout_diagnostic_work.cpp, fanout_docking_owner.cpp, fanout_gap_replay.cpp, fanout_local_trunk.cpp,
// fanout_numeric_landing.cpp, fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp,
// fanout_transit_local.cpp, landing_preemption.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp, lease_release_owner_work.cpp, moving_completed_retirement.cpp,
// moving_foreign_victim.cpp, moving_input_peer_scope.cpp, moving_local_gap_routing.cpp,
// moving_numeric_input_anchor.cpp, moving_partial_routing.cpp, moving_preemption_cycle.cpp,
// moving_source_exit_preemption.cpp, moving_terminal_ownership.cpp, moving_test.cpp, owner_working_set.cpp,
// ownership_query_work.cpp, partial_preemption.cpp, recursive_moving.cpp, route_region_replay.cpp,
// routing_puzzle.cpp, routing_test.cpp, source_boundary_restarts.cpp, source_candidate_inputs.cpp,
// source_exhausted_retry.cpp, source_fallback_precedence.cpp, source_input_branch_preemption.cpp,
// source_input_frontier.cpp, source_input_preemption.cpp, source_local_input.cpp, source_local_output.cpp,
// source_shared_terminal.cpp and truncated_shared_prefix.cpp.
//
// Replacing an incomplete binding releases its old private leases and preserves resources owned by the
// replacement or siblings.
size_t attachNetRoute(rtl::Net &net, rtl::Inst &owner, size_t route_index,
                      rtl::Inst *from, rtl::Inst *to,
                      const std::string &from_port, const std::string &to_port,
                      const std::string &route_name);
// Move route ownership to replacement physical endpoints while preserving its logical name.
// Called by RouteDesign::prepareRouteTaskEndpoints(), with calls in routing_puzzle.cpp and routing_test.cpp.
size_t retargetNetRouteBindings(rtl::Net &old_net, rtl::Net &new_net,
                                rtl::Inst *old_from, rtl::Inst *old_to,
                                const std::string &old_from_port,
                                const std::string &old_to_port,
                                rtl::Inst *new_from, rtl::Inst *new_to,
                                const std::string &new_from_port,
                                const std::string &new_to_port,
                                const std::string &route_name);
// Retarget every sibling binding that shares one physical source endpoint.
// Called by RouteDesign::prepareRouteTaskEndpoints(), with calls in routing_test.cpp.
// Each binding referencing the old physical source must be updated separately.
size_t retargetNetRouteSourceBindings(rtl::Net &net, rtl::Inst *old_from,
                                      const std::string &old_from_port,
                                      rtl::Inst *new_from,
                                      const std::string &new_from_port);
// Register the route's Tile ownership starting with its first fragment.
// Called by RouteDesign::ActiveRouteRequest::constRepair(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::routeDistributedLocalTask(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::tryCompleteMovingSourcePrefix(), RouteRepair::repairFromSource(),
// Tech::basic_string::char_traits::allocator::readDesignState(), attachNetRoute(),
// attachSharedDestinationLocalFanout(), groundFromSiblingAnchor(), installRetainedFork(),
// refreshNetRouteTiles(), retargetNetRouteBindings(), routeTaskTree(), routeTaskTreeBatch() and
// traceMovingConnection(), with calls in Mesh.cpp, arena_test.cpp, basic_landing_detour.cpp,
// cut_preview_work.cpp, destination_direct_move.cpp, destination_input_order.cpp,
// destination_input_preemption.cpp, destination_output_island.cpp, destination_prefix_output.cpp,
// destination_retained_shared_ce.cpp, destination_triangle.cpp, fanout_complete_input.cpp,
// fanout_diagnostic_work.cpp, fanout_docking_owner.cpp, fanout_gap_replay.cpp, fanout_local_trunk.cpp,
// fanout_numeric_landing.cpp, fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp,
// fanout_transit_local.cpp, landing_preemption.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp, lease_release_owner_work.cpp, moving_completed_retirement.cpp,
// moving_foreign_victim.cpp, moving_input_peer_scope.cpp, moving_local_gap_routing.cpp,
// moving_numeric_input_anchor.cpp, moving_partial_routing.cpp, moving_preemption_cycle.cpp,
// moving_source_exit_preemption.cpp, moving_terminal_ownership.cpp, moving_test.cpp, owner_working_set.cpp,
// ownership_query_work.cpp, partial_preemption.cpp, recursive_moving.cpp, repair_prefixes.cpp,
// route_region_replay.cpp, routing_puzzle.cpp, routing_test.cpp, source_boundary_restarts.cpp,
// source_candidate_inputs.cpp, source_exhausted_retry.cpp, source_fallback_precedence.cpp,
// source_input_branch_preemption.cpp, source_input_frontier.cpp, source_input_preemption.cpp,
// source_local_input.cpp, source_local_output.cpp, source_shared_terminal.cpp and truncated_shared_prefix.cpp.
void registerNetRouteTiles(
    rtl::Net &net, const std::vector<Wire> &route,
    size_t binding_index = std::numeric_limits<size_t>::max());
// Register published fragments and warn when their path grows unusually long.
// Called by RouteDesign::routeNetTaskImpl() and registerNetRouteTiles(), with calls in
// ownership_query_work.cpp, packing_perf.cpp and repair_trace_snapshots.cpp.
// Each fragment names its own endpoint Tiles, so registration walks the path.
void registerNetRouteTilesFrom(
    rtl::Net &net, const std::vector<Wire> &route, size_t first_fragment,
    size_t binding_index = std::numeric_limits<size_t>::max());
// Prefix surviving endpoint relocation; callers establish route completeness.
// Called by detachNetRouteDestinationImpl() and invalidateMovedSinkRoutes(), with calls in docking_test.cpp and moving_test.cpp.
size_t retainedRoutePrefixSize(const std::vector<Wire> &route,
                               bool source_moves, bool destination_moves);
// Give a completed replacement ownership of a anchor released by a cut.
// Called by RouteDesign::sinkMoving(), RouteDesign::tryCompleteMovingSourcePrefix(),
// extendPartialRoute() and traceMovingConnection(), with calls in moving_test.cpp.
void leaseRebuiltArrival(Wire &departure, Wire &entry);
// Standalone fragment release gets a fresh index of the current live routes.
// Called by RouteRepair::repairFromSource(), with calls in routing_test.cpp.
void releaseRouteFragmentLease(const std::vector<Wire> &route,
                               size_t fragment_index,
                               OwnershipQueryWork *work = nullptr);
// Release a route fragment set using one owner scan per affected tile.
// Called by RouteDesign::sinkMoving(), RouteDesign::tryCompleteMovingSourcePrefix(),
// groundFromSiblingAnchor(), installRetainedFork() and releaseRouteFragments(), with calls in
// 3.1_start_landing_within_five.cpp, 3.3_endpoint_preemption_proof.cpp and fanout_gap_replay.cpp.
void releaseRouteLeases(const std::vector<Wire> &route);
// Repair can replace several aliases together before releasing their old fragments through one live-owner scan.
// Called by RouteRepair::repairFromSource().
void releaseRouteLeases(const std::vector<const std::vector<Wire> *> &routes);
// Return the first matching net that uses a specified typed Tile node.
// Called by brutalLocalExitFailure(), logTargetTileEntryTable(), nodeOwnerForDump() and
// printMovingTerminalAlternatives(), with calls in landing_preemption.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp, moving_test.cpp and routing_test.cpp.
rtl::Net *findNetByNode(Tile &tile, CBNodeNameType node_type, int node,
                        bool transit_only = false);
// Return every route binding using a physical node so shared/stale ownership is handled atomically.
// Called by RouteDesign::preemptTakeoff(), findNetByNode(), fixedInputHasUsablePredecessor() and
// proveConstCanUseOtherWay(), with calls in basic_landing_detour.cpp, fanout_shared_input_repair.cpp,
// landing_preemption.cpp, moving_test.cpp, partial_preemption.cpp, routing_test.cpp and
// source_fallback_precedence.cpp.
std::vector<NetRouteRef> findNetRoutesByNode(Tile &tile,
                                             CBNodeNameType node_type, int node,
                                             bool transit_only = false);
// Return only bindings that own the node lease; shared route-tree replicas are excluded.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::preemptTakeoff(), RouteDesign::repairTaskGapsImpl(),
// RouteRepair::run(), allNetOwnersMatch(), attachSharedDestinationLocalFanout(), auditRouteReachability(),
// extendPartialRoute(), groundFromSiblingAnchor(), localRouteNodeOwnedByNet(), movingConnectedPrefixSize() and
// reuseCompletedMovedInput(), with calls in 6.1_close_nearby_gap.cpp, fanout_gap_replay.cpp,
// fanout_numeric_landing.cpp, fanout_shared_input_repair.cpp, fixed_endpoint_preemption.cpp,
// lease_release_owner_work.cpp, moving_local_gap_routing.cpp, moving_partial_routing.cpp,
// moving_terminal_ownership.cpp, moving_test.cpp, ownership_query_work.cpp, partial_preemption.cpp,
// repair_prefixes.cpp, routing_test.cpp, source_boundary_restarts.cpp, source_candidate_inputs.cpp,
// source_fallback_precedence.cpp and truncated_shared_prefix.cpp.
std::vector<NetRouteRef>
findNetOwnersByNode(Tile &tile, CBNodeNameType node_type, int node,
                    bool transit_only = false,
                    OwnershipQueryWork *work = nullptr);
// Read-only query: require at least one real owner and every owner to match.
// Called by RouteDesign::sinkMoving(), RouteDesign::preemptLandingTerminal(),
// RouteOwnerQueries::allMatch(), Tile.cpp:constantInputPathAvailable() and repairFromRetainedFork(),
// with calls in partial_preemption.cpp.
//
// Stop at the first rejection; the predicate must not mutate route bindings.
bool allNetOwnersMatch(Tile &tile, CBNodeNameType node_type, int node,
                       const std::function<bool(const NetRouteRef &)> &accept,
                       bool transit_only = false);
// Require a lease owner and check every route that uses the node, including shared paths.
// Called by Tile.cpp:inputMandatoryJointsAvailable() for occupied input JOINTs.
bool allNetRouteUsersMatch(Tile &tile, CBNodeNameType node_type, int node,
                           const std::function<bool(const NetRouteRef &)> &accept);
// Remove the net's routes and release their physical leases.
// Used in fanout_gap_replay.cpp, landing_preemption.cpp, incremental_landing_packing.cpp,
// moving_input_crossbar_replay.cpp, moving_test.cpp, partial_preemption.cpp, routing_test.cpp and
// source_boundary_restarts.cpp.
// Each binding must be detached before removing leases from the collected routes.
bool unrouteNet(rtl::Net &net);
// Clear only bindings for one exact physical endpoint connection.
// Called by Tile.cpp:markVoidNetsBetween(), with calls in repair_prefixes.cpp and routing_test.cpp.
// The matching endpoint connection can occur in any of the net's binding records.
//
// Other designators and fanout trees stored in the same RTL net remain routed.
size_t unrouteNetConnection(rtl::Net &net, rtl::Inst *from, rtl::Inst *to,
                            const std::string &from_port,
                            const std::string &to_port);
// Release the selected branch while preserving the reusable source route.
// Called by RouteDesign::routeNetTaskImpl() and unrouteBrunch(), with calls in routing_test.cpp.
bool unrouteNetBranch(rtl::Net &net, size_t route_binding_index);
// Forward the legacy branch-unroute entry point to unrouteNetBranch().
// No in-tree callers.
bool unrouteBrunch(rtl::Net &net, size_t route_binding_index);
// Retain the routed fabric prefix and release only the old sink terminal path.
// Used in routing_test.cpp.
bool detachNetRouteDestination(rtl::Net &net, size_t route_binding_index);
// A moved sink always needs routing again; preserve only the reusable prefix when its binding currently owns physical route fragments.
// Used in moving_test.cpp, repair_prefixes.cpp and routing_test.cpp.
bool invalidateMovedSinkRoute(rtl::Net &net, size_t route_binding_index);

// Invalidate co-moved sinks atomically so they cannot preserve each other's
// obsolete shared prefixes.
// A successful relocation proof requires this exact owned prefix to survive.
struct ProvenRoutePrefix
{
    NetRouteRef route;
    size_t fragments = 0;
};

// Invalidate affected sink routes after an endpoint moves, respecting the supplied exclusions.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// with calls in moving_incident_retry.cpp and moving_test.cpp.
bool invalidateMovedSinkRoutes(
    const std::vector<NetRouteRef> &routes,
    const std::vector<ProvenRoutePrefix> &proven_prefixes = {});
// Discard the branch while preserving fragments still owned by its siblings.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl() and rotateFanoutBranch(), with calls in
// 6.1_close_nearby_gap.cpp, 6.2_finish_source_restart_preemption.cpp, arena_test.cpp, moving_test.cpp and
// routing_test.cpp.
bool discardNetBranch(rtl::Net &net, size_t route_binding_index);
// Unroute the specified binding and update its resource ownership.
// Called by RouteDesign::driverMoving(), RouteDesign::preemptLocalConstBranch(),
// RouteDesign::routeDesign(), RouteDesign::routeDistributedLocalTask(), discardNetBranch(),
// unrouteLastRouteStep() and unrouteNetConnection(), with calls in 3.3_endpoint_preemption_proof.cpp,
// arena_test.cpp, basic_detour.cpp, basic_landing_detour.cpp, basic_local_templates.cpp,
// basic_search_budget.cpp, basic_transit_local.cpp, fanout_complete_input.cpp, fanout_docking_owner.cpp,
// fanout_gap_replay.cpp, fanout_numeric_landing.cpp, fanout_numeric_seed.cpp, fanout_source_priority.cpp,
// fanout_transit_local.cpp, moving_numeric_input_anchor.cpp, moving_test.cpp, owner_working_set.cpp,
// ownership_query_work.cpp, packing_perf.cpp, recursive_moving.cpp, repair_prefixes.cpp, routing_test.cpp,
// source_candidate_inputs.cpp, source_fallback_precedence.cpp, source_input_branch_preemption.cpp,
// source_input_frontier.cpp, source_shared_terminal.cpp, src/tests/pnr/pnr.cpp and truncated_shared_prefix.cpp.
bool unrouteNetRoute(rtl::Net &net, size_t route_binding_index);
// Retain an exact fragment prefix and release only its suffix leases.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::tryCompleteMovingSourcePrefix(), traceMovingConnection(), trimNetRouteToTakeoff() and
// unrouteLastRouteStep(), with calls in moving_test.cpp and truncated_shared_prefix.cpp.
bool truncateNetRoute(rtl::Net &net, size_t route_binding_index,
                      size_t keep_fragments);
// Remove the suffix beginning at one physical node while retaining the committed prefix immediately before that node.
// Used in routing_test.cpp.
bool unrouteNetRouteFromNode(rtl::Net &net, size_t route_binding_index,
                             Coord tile, CBNodeNameType node_type, int node);
// Remove a suffix at the earliest exact resource in a cut set, preserving the committed prefix and releasing only nodes no surviving binding still owns.
// Called by unrouteNetRouteFromNode(), with calls in moving_test.cpp, routing_test.cpp and source_local_output.cpp.
bool unrouteNetRouteFromNodes(rtl::Net &net, size_t route_binding_index,
                              const std::vector<RouteCutNode> &nodes);
// Check an exact preemption cut without changing leases or the protected takeoff.
// Called by RouteDesign::preemptLandingTerminal(), RouteDesign::preemptTakeoff() and
// unrouteNetRoutesFromNodes(), with calls in basic_landing_detour.cpp, fanout_gap_replay.cpp,
// fixed_endpoint_preemption.cpp, moving_preemption_cycle.cpp, moving_source_exit_preemption.cpp,
// moving_test.cpp, route_region_replay.cpp, source_fallback_precedence.cpp and source_local_output.cpp.
// Cut eligibility depends on the fragments preceding the chosen boundary in route order.
bool canPreemptNetRouteFromNodes(rtl::Net &net, size_t route_binding_index,
                                 const std::vector<RouteCutNode> &nodes);
// Retain the source endpoint and first physical takeoff while releasing the rest of one incomplete route.
// Used in routing_test.cpp and truncated_shared_prefix.cpp.
bool unrouteNetRouteToTakeoff(rtl::Net &net, size_t route_binding_index);
// Retain the branching point or the connected prefix of a cut trunk.
// Called by RouteDesign::trimFailedFanout().
bool unrouteFailedFanoutSuffix(rtl::Net &net, size_t binding_index);
// Release one unique route tail step while retaining the preceding committed prefix.
// Called by RouteDesign::routeFanoutConnection() and RouteDesign::routeNetTaskImpl(), with calls in routing_test.cpp.
bool unrouteLastRouteStep(rtl::Net &net, size_t route_binding_index);
// Clear an atomic route tree, including shared fanout fragments owned by the tree.
// Used in landing_preemption.cpp and routing_test.cpp.
// The selected bindings have separate wire storage and potentially overlapping lease owners.
bool unrouteNetRouteTree(rtl::Net &net,
                         const std::vector<size_t> &route_binding_indices);
// Release every binding in one complete physical source tree atomically.
// Called by RouteDesign::routeDesign() and RouteDesign::unrouteSourceTree(), with calls in fanout_gap_replay.cpp and landing_preemption.cpp.
bool unrouteSourceRouteTree(const std::vector<NetRouteRef> &routes);

} // namespace fpga

namespace pnr
{

using RoutingNode = std::tuple<int, int, int, int>;

// Validate one bounded Landing completion and preview every required cut.
// Exact nodes may not repeat, while Tile visits count only the RouteEndpoints tail.
struct LandingReplacement
{
    std::span<const RoutingNode> prefix;
    std::span<const RoutingNode> tail;
    int prefix_hops = 0;
    int max_hops = 0;
    std::function<bool(const RoutingNode &, const RoutingNode &,
                       const std::vector<fpga::RouteCutNode> &)>
        allowed;
    std::function<bool(const std::vector<fpga::RouteCutNode> &,
                       std::vector<fpga::RouteCutNode> &)>
        preview;
};

struct LandingReplacementResult
{
    bool success = false;
    int hops = 0;
    std::vector<RoutingNode> path;
    std::vector<fpga::RouteCutNode> cuts;
    std::vector<fpga::RouteCutNode> released;
};

// Check the requested prefix and tail and try a legal replacement Landing.
// Called by RouteRepair::repairFromSource().
LandingReplacementResult
tryLandingReplacement(const LandingReplacement &request);


} // namespace pnr

namespace pnr
{

struct RouteDesign;

// Identify occupants protected by the current routing transaction or any enclosing request.
// Called by Moving's input Landing allocation and by endpoint preemption checks.
bool preemptionOwnerIsProtected(const RouteDesign *router, const rtl::Net &net,
                                const rtl::NetRouteBinding &binding);

// Validate and lease physical resources without applying directional search marks.
// Called by commitPreparedRoute().
bool leasePreparedJump(fpga::CBState &cb, int dst, int src, int joint,
                       int joint2, bool source, bool fork);
// Commit an already-proven numeric route atomically, restoring leases on failure.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::tryCompleteMovingSourcePrefix(), commitPreparedRouteWithPreemption(), traceFixedConnection() and
// traceMovingConnection(), with calls in Mesh.cpp, arena_test.cpp, backwards_resolve.cpp,
// destination_direct_move.cpp, destination_input_order.cpp, destination_input_preemption.cpp,
// destination_output_island.cpp, destination_triangle.cpp, fanout_diagnostic_work.cpp,
// fanout_docking_owner.cpp, fanout_shared_terminal_gap.cpp, moving_completed_retirement.cpp,
// moving_foreign_victim.cpp, moving_input_peer_scope.cpp, moving_numeric_input_anchor.cpp,
// moving_preemption_cycle.cpp, moving_source_exit_preemption.cpp, moving_terminal_ownership.cpp,
// moving_test.cpp, partial_preemption.cpp, recursive_moving.cpp, source_boundary_restarts.cpp,
// source_candidate_inputs.cpp, source_exhausted_retry.cpp, source_input_branch_preemption.cpp,
// source_input_frontier.cpp, source_input_preemption.cpp, source_local_input.cpp, source_local_output.cpp,
// source_shared_terminal.cpp and truncated_shared_prefix.cpp.
bool commitPreparedRoute(std::vector<fpga::Wire> &route,
                         size_t *failed_fragment = nullptr);

// Prove every lease with only the specified cut nodes made available.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// installRetainedFork(), traceFixedConnection() and traceMovingConnection(), with calls in
// fanout_gap_replay.cpp and moving_test.cpp.
//
// Restore the live state before calling preempt. If it accepts, publish the prepared lease additions without
// another fallible operation. A rejecting callback must leave its victims unchanged. Empty callback means
// read-only preflight.
bool commitPreparedRouteWithPreemption(
    std::vector<fpga::Wire> &route, const std::vector<fpga::RouteCutNode> &cuts,
    const std::function<bool()> &preempt = {},
    size_t *failed_fragment = nullptr);

} // namespace pnr

namespace pnr
{

struct LocalEndpointNode;

// Inspect the leases and foreign transit owners of a mandatory local path.
// Called by RouteDesign::ActiveRouteRequest::constRepair(), RouteDesign::routeDistributedLocalTask(),
// distributedLocalNodeAvailable() and proveConstCanUseOtherWay().
NodeMask &leasedLocalRouteNodes(fpga::Tile &tile, fpga::CBNodeNameType type);
// Check whether the specified net exclusively owns this local routing node.
// Called by RouteDesign::routeDistributedLocalTask() and distributedLocalNodeAvailable().
bool localRouteNodeOwnedByNet(fpga::Tile &tile, const LocalEndpointNode &node,
                              const rtl::Net &net);
// Check a distributed local path uses a free or same-net node.
// Called by findDistributedLocalPath().
bool distributedLocalNodeAvailable(fpga::Tile &tile, const LocalEndpointNode &node,
                                   const rtl::Net &net);

} // namespace pnr

// Scheduler-facing Takeoff and Landing preemption.
namespace pnr
{

struct RouteDesign;

// Decide whether to keep tracing an incomplete Takeoff without moving its owner.
// Called by the continuation check in RouteDesign::sinkMoving().
bool canExtendPreemptingTakeoff(RouteDesign &router,
    const std::vector<fpga::RouteCutNode> &cuts, std::span<const fpga::Wire> prefix);

// Check whether every owner can be reconnected while the requester uses the contested nodes.
// Called by RouteDesign::sinkMoving() during the uncommitted placement search.
bool provePreemptionReplacements(RouteDesign &router,
    const std::vector<fpga::RouteCutNode> &cuts, std::span<const fpga::Wire> requester,
    bool diagnose);

// Diagnostic history, not an eligibility policy. Landing/takeoff can displace
// transit, but cannot displace another endpoint. Route names are not resources.
using PreemptionBlockers =
    std::unordered_map<std::string, std::vector<std::string>>;

// Record the blocking net as a parent of the victim in the preemption dependency map.
// Called by RouteDesign::preemptLandingTerminal() and RouteDesign::preemptTakeoff(), with calls in arena_test.cpp and routing_test.cpp.
inline void rememberPreemptionBlocker(PreemptionBlockers &blockers,
                                      const std::string &victim,
                                      const std::string &blocker)
{
    if (!victim.empty() && !blocker.empty())
    {
        auto &parents = blockers[victim];
        if (std::find(parents.begin(), parents.end(), blocker) == parents.end())
        {
            parents.push_back(blocker);
        }

    }

}

// Logical aliases of one physical source tree must never preempt each other.
// Called by RouteDesign::preemptLandingTerminal() and RouteDesign::preemptTakeoff(), with calls in routing_test.cpp.
//
// Net identity is sufficient, while a canonical source key joins split nets.
inline bool preemptionOwnerIsCurrentTree(bool same_net,
                                         const std::string &current_source_key,
                                         const std::string &owner_source_key)
{
    return same_net || (!current_source_key.empty() &&
                        current_source_key == owner_source_key);
}

// Routes participating in one atomic relocation transaction cannot preempt each other while their endpoint connectivity is rebuilt.
// Called by preemptionOwnerIsProtected(), with calls in moving_test.cpp.
inline bool preemptionOwnerIsTransactionProtected(
    const std::unordered_set<std::string> &protected_source_keys,
    const std::string &owner_source_key)
{
    return !owner_source_key.empty() &&
           protected_source_keys.contains(owner_source_key);
}

// Takeoff may preempt a remembered transit victim only after every free exit failed.
// Used in routing_test.cpp.
inline bool shouldPreemptTakeoff(bool accepted_free_path, bool takeoff)
{
    return !accepted_free_path && takeoff;
}

// A complete docking bridge wins immediately.
// Used in routing_test.cpp.
//
// An incomplete reverse boundary may be cut only after the bounded search found no free suffix to commit.
inline bool dockingBoundaryMayPreempt(bool joins_frontiers,
                                      bool has_free_partial)
{
    return joins_frontiers || !has_free_partial;
}

// Decide whether transit preemption is permitted at the current committed step.
// Used in routing_test.cpp.
inline bool transitPreemptionStepAllowed(bool preemption_enabled,
                                         bool protected_route,
                                         bool first_committed_step)
{
    return preemption_enabled && (first_committed_step || protected_route);
}

// Landing may evict a transit destination only when every physically incoming destination node that can reach the requested local is already leased.
// Called by landingPreemptionDst(), with calls in landing_preemption.cpp.
template <typename IsTransitOwned>
int landingPreemptionDst(fpga::CBType &type, const fpga::CBState &state,
                           int local, NodeMask incoming_dsts,
                           IsTransitOwned &&is_transit_owned)
{
    if (local < 0 || local >= CB_MAX_NODES)
    {
        return -1;
    }

    type.ensureDerivedMasks();
    NodeMask candidates =
        type.dsts_reaching_local.get(local).nodes & incoming_dsts;
    if (candidates == NodeMask{} ||
        (candidates & ~state.dst_busy.nodes) != NodeMask{})
    {
        return -1;
    }

    int victim_dst = -1;
    candidates.for_each_set_bit(
        [&](int dst)
        {
            if (!is_transit_owned(dst))
            {
                return false;
            }

            victim_dst = dst;
            return true;
        });
    return victim_dst;
}

// Select a preemptible DST from the available entries to the mapped LOCAL.
// Used in landing_preemption.cpp.
template <typename IsTransitOwned>
int landingPreemptionDst(fpga::CBType &type, const fpga::CBState &state,
                           int local, IsTransitOwned &&is_transit_owned)
{
    if (local < 0 || local >= CB_MAX_NODES)
    {
        return -1;
    }

    type.ensureDerivedMasks();
    return landingPreemptionDst(
        type, state, local, type.dsts_reaching_local.get(local).nodes,
        std::forward<IsTransitOwned>(is_transit_owned));
}

struct LandingTerminalPath
{
    int dst = -1;
    int joint = -1;
    int joint2 = -1;
    // Exact DST-to-pin edges of a longer path. Borrowed from the active ingress.
    std::span<const fpga::Wire> edges{};
};

// Return the occupied DST and JOINTs of one exact Landing path.
// Called by RouteDesign::preemptLandingTerminal(), with calls in basic_landing_detour.cpp, fanout_gap_replay.cpp and source_fallback_precedence.cpp.
std::vector<fpga::RouteCutNode>
landingTerminalCuts(fpga::Tile &tile, const LandingTerminalPath &entry);

// A logical sink assignment protects its terminal resources only after the route actually reaches that sink; an unfinished prefix remains preemptible.
// Called by bindingGroundsInTile(), with calls in landing_preemption.cpp.
inline bool landingOwnerProtectsEndpoint(bool binding_targets_tile,
                                           bool route_complete)
{
    return binding_targets_tile && route_complete;
}

// Landing may preempt only the exact terminal path proven reachable by docking; sharing its destination node is not sufficient.
// Called by RouteDesign::preemptLandingTerminal() and traceMovingConnection(), with calls in landing_preemption.cpp.
inline bool sameLandingTerminalPath(const LandingTerminalPath &lhs,
                                      const LandingTerminalPath &rhs)
{
    return lhs.dst == rhs.dst && lhs.joint == rhs.joint &&
           lhs.joint2 == rhs.joint2 && std::ranges::equal(lhs.edges, rhs.edges,
               [](const fpga::Wire &a, const fpga::Wire &b)
               {
                   return a.from == b.from && a.to == b.to &&
                          a.from_node_type == b.from_node_type && a.from_node == b.from_node &&
                          a.to_node_type == b.to_node_type && a.to_node == b.to_node;
               });
}
// Compare the full ordered path, including intermediate LOCALs and JOINTs.
// Called by RouteDesign::preemptLandingTerminal() and landing_preemption.cpp.
// Each directed edge must match its counterpart at the same position.

// A successful landing preemption must claim the freed terminal path before the displaced victim can be routed again by the outer pass scheduler.
// Used in landing_preemption.cpp.
template <typename RetryLanding>
bool retryLandingAfterPreemption(bool preempted,
                                   RetryLanding &&retry_landing)
{
    return preempted && retry_landing();
}

// Candidate iteration already encodes angle and wire-length priority.
// Used in routing_test.cpp.
//
// Keep the first candidate in each completion class, preferring a partial victim so one takeoff does not
// destroy completed work unnecessarily.
inline bool selectPreemptionCandidate(bool already_selected,
                                      bool selected_complete,
                                      bool candidate_complete)
{
    return !already_selected || (selected_complete && !candidate_complete);
}

// Diagnostic accounting uses the committed outcome, not a proposed bridge or a pre-commit completion flag.
// Used in routing_test.cpp.
//
// Positive means unfinished work grew.
inline int bridgePreemptionTaskDelta(size_t complete_victims, bool committed,
                                     bool requester_complete)
{
    return static_cast<int>(complete_victims) -
           static_cast<int>(committed && requester_complete);
}

// Inspect partial victims first, then allow completed foreign transit victim in every stage.
// Used in routing_test.cpp.
//
// The caller separately protects the current source tree, endpoint owners, and reciprocal preemption cycles.
// Every dependent binding of a shared segment must pass those checks and be cut together.
inline bool bridgePreemptionPhaseAccepts(bool fanout_stage, bool moving_stage,
                                         bool allow_complete_victim,
                                         size_t complete_victims)
{
    (void)fanout_stage;
    (void)moving_stage;
    return complete_victims == 0 || allow_complete_victim;
}

// Fanout transit preemption follows its stage policy without changing Generic preemption.
// Used in routing_test.cpp.
inline bool transitPreemptionEnabled(bool requested, bool fanout_stage,
                                     bool fanout_preemption_enabled)
{
    return requested && (!fanout_stage || fanout_preemption_enabled);
}

} // namespace pnr
