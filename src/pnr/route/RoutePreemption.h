#pragma once

#include <algorithm>


#include "RouteHelpers.h"
#include "Wire.h"

#include <functional>
#include <iosfwd>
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

    RouteSearchTrace() : previous(current)
    {
        current = this;
    }

    virtual ~RouteSearchTrace()
    {
        auto **link = &current;
        while (*link && *link != this)
            link = &(*link)->previous;
        if (*link == this)
            *link = previous;
    }

    RouteSearchTrace(const RouteSearchTrace &) = delete;
    RouteSearchTrace &operator=(const RouteSearchTrace &) = delete;
    virtual std::ostream &stream() = 0;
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

// Read physical node use in route fragments; repair and owner queries share
// these identity and ownership rules.
bool routeUsesNode(std::span<const Wire> route, const Tile &tile,
                  CBNodeNameType type, int node, bool transit_only,
                  bool owned_only, OwnershipQueryWork *work = nullptr);

// Preserve a surviving sibling's source prefix before replacing a binding.
void preserveSurvivingSourcePrefix(
    rtl::Net &net, size_t binding_index,
    const std::unordered_set<const rtl::NetRouteBinding *> *excluded = nullptr,
    size_t first_removed_fragment = 0);

// Refresh registrations after replacement, visiting only affected route Tiles.
void refreshNetRouteTiles(rtl::Net &net,
                         const std::vector<std::vector<Wire>> &affected);

// Search-local, bounded tile owner index; predicates run anew on every call.
// Route publication/unroute invalidates it via routeMutationRevision(). Raw
// fragment edits must be published before querying; predicates must be
// read-only.
class RouteOwnerQueries
{
  public:
    bool allMatch(Tile &tile, CBNodeNameType type, int node,
                  const std::function<bool(const NetRouteRef &)> &accept,
                  bool transit_only = false);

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
    explicit CongestionAuditIndex(const std::vector<rtl::Net *> &design_nets);

    const std::unordered_set<rtl::Net *> &nets() const
    {
        return design_nets;
    }

    const std::vector<NetRouteRef> &bindings(Coord tile) const;

  private:
    std::unordered_set<rtl::Net *> design_nets;
    std::unordered_map<uint64_t, std::vector<NetRouteRef>> by_tile;
};

// Read-only, exhaustive diagnostic. Reconstruct owners from live fragments,
// independently of the Tile binding index, and print numeric state plus proof
// for every claim. Supply all design nets to detect missing Tile registrations.
CongestionAudit auditTileCongestion(Tile &tile, std::ostream &out,
                                    const std::vector<rtl::Net *> &design_nets);
CongestionAudit auditTileCongestion(Tile &tile, std::ostream &out,
                                    const CongestionAuditIndex &index);
// Invalidates diagnostics and request-local free-search snapshots after route
// edits.
uint64_t routeMutationRevision();

// Read-only footprint of a suffix cut: excludes retained-prefix landings and
// resources still owned by another live binding. LOCAL includes its pin lease.
std::vector<RouteCutNode>
previewNetRouteCut(rtl::Net &net, size_t binding_index,
                   const std::vector<RouteCutNode> &cuts);

// Physical dependencies, including shared replicas and fork arrivals whose
// owns_dst flag is false. Only bindings passing through a cut are selected.
std::vector<NetRouteRef>
findNetRouteCutVictims(const std::vector<RouteCutNode> &cuts,
                       OwnershipQueryWork *work = nullptr);
std::vector<RouteCutNode>
previewNetRouteCuts(const std::vector<NetRouteRef> &victims,
                    const std::vector<RouteCutNode> &cuts,
                    bool preserve_downstream = false,
                    OwnershipQueryWork *work = nullptr);
// Preflight every dependent binding, trim them all, then release orphaned
// resources. Unaffected branches and surviving prefix leases remain intact.
bool unrouteNetRoutesFromNodes(const std::vector<NetRouteRef> &victims,
                               const std::vector<RouteCutNode> &cuts,
                               bool preserve_downstream = false,
                               OwnershipQueryWork *release_work = nullptr);

// Opt-in history for an exact RTL net (SCALEPNR_ROUTE_HISTORY_NET). Records
// complete before/after route trees, including the task causing preemption.

class RouteHistoryScope
{
  public:
    RouteHistoryScope(rtl::Net *net, const char *operation,
                      std::string_view actor = {});
    ~RouteHistoryScope();
    RouteHistoryScope(const RouteHistoryScope &) = delete;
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

// Attach committed storage. Replacing an incomplete binding releases its old
// private leases and preserves resources owned by the replacement or siblings.
size_t attachNetRoute(rtl::Net &net, rtl::Inst &owner, size_t route_index,
                      rtl::Inst *from, rtl::Inst *to,
                      const std::string &from_port, const std::string &to_port,
                      const std::string &route_name);
// Move route ownership to replacement physical endpoints while preserving its
// logical name.
size_t retargetNetRouteBindings(rtl::Net &old_net, rtl::Net &new_net,
                                rtl::Inst *old_from, rtl::Inst *old_to,
                                const std::string &old_from_port,
                                const std::string &old_to_port,
                                rtl::Inst *new_from, rtl::Inst *new_to,
                                const std::string &new_from_port,
                                const std::string &new_to_port,
                                const std::string &route_name);
// Retarget every sibling binding that shares one physical source endpoint.
size_t retargetNetRouteSourceBindings(rtl::Net &net, rtl::Inst *old_from,
                                      const std::string &old_from_port,
                                      rtl::Inst *new_from,
                                      const std::string &new_from_port);
void registerNetRouteTiles(
    rtl::Net &net, const std::vector<Wire> &route,
    size_t binding_index = std::numeric_limits<size_t>::max());
void registerNetRouteTilesFrom(
    rtl::Net &net, const std::vector<Wire> &route, size_t first_fragment,
    size_t binding_index = std::numeric_limits<size_t>::max());
// Prefix surviving endpoint relocation; callers establish route completeness.
size_t retainedRoutePrefixSize(const std::vector<Wire> &route,
                               bool source_moves, bool destination_moves);
// Give a completed replacement ownership of a landing released by a cut.
void leaseRebuiltArrival(Wire &departure, Wire &entry);
void releaseRouteFragmentLease(const std::vector<Wire> &route,
                               size_t fragment_index,
                               OwnershipQueryWork *work = nullptr);
// Release a route fragment set using one owner scan per affected tile.
void releaseRouteLeases(const std::vector<Wire> &route);
void releaseRouteLeases(const std::vector<const std::vector<Wire> *> &routes);
rtl::Net *findNetByNode(Tile &tile, CBNodeNameType node_type, int node,
                        bool transit_only = false);
// Return every route binding using a physical node so shared/stale ownership is
// handled atomically.
std::vector<NetRouteRef> findNetRoutesByNode(Tile &tile,
                                             CBNodeNameType node_type, int node,
                                             bool transit_only = false);
// Return only bindings that own the node lease; shared route-tree replicas are
// excluded.
std::vector<NetRouteRef>
findNetOwnersByNode(Tile &tile, CBNodeNameType node_type, int node,
                    bool transit_only = false,
                    OwnershipQueryWork *work = nullptr);
// Read-only query: require at least one real owner and every owner to match.
// Stop at the first rejection; the predicate must not mutate route bindings.
bool allNetOwnersMatch(Tile &tile, CBNodeNameType node_type, int node,
                       const std::function<bool(const NetRouteRef &)> &accept,
                       bool transit_only = false);
bool unrouteNet(rtl::Net &net);
// Clear only bindings for one exact physical endpoint connection.
// Other designators and fanout trees stored in the same RTL net remain routed.
size_t unrouteNetConnection(rtl::Net &net, rtl::Inst *from, rtl::Inst *to,
                            const std::string &from_port,
                            const std::string &to_port);
bool unrouteNetBranch(rtl::Net &net, size_t route_binding_index);
bool unrouteBrunch(rtl::Net &net, size_t route_binding_index);
// Retain the routed fabric prefix and release only the old sink terminal path.
bool detachNetRouteDestination(rtl::Net &net, size_t route_binding_index);
bool invalidateMovedSinkRoute(rtl::Net &net, size_t route_binding_index);

// Invalidate co-moved sinks atomically so they cannot preserve each other's
// obsolete shared prefixes.
// A successful relocation proof requires this exact owned prefix to survive.
struct ProvenRoutePrefix
{
    NetRouteRef route;
    size_t fragments = 0;
};

bool invalidateMovedSinkRoutes(
    const std::vector<NetRouteRef> &routes,
    const std::vector<ProvenRoutePrefix> &proven_prefixes = {});
bool discardNetBranch(rtl::Net &net, size_t route_binding_index);
bool unrouteNetRoute(rtl::Net &net, size_t route_binding_index);
// Retain an exact fragment prefix and release only its suffix leases.
bool truncateNetRoute(rtl::Net &net, size_t route_binding_index,
                      size_t keep_fragments);
// Remove the suffix beginning at one physical node while retaining the
// committed prefix immediately before that node.
bool unrouteNetRouteFromNode(rtl::Net &net, size_t route_binding_index,
                             Coord tile, CBNodeNameType node_type, int node);
// Remove a suffix at the earliest exact resource in a cut set, preserving the
// committed prefix and releasing only nodes no surviving binding still owns.
bool unrouteNetRouteFromNodes(rtl::Net &net, size_t route_binding_index,
                              const std::vector<RouteCutNode> &nodes);
// Check an exact preemption cut without changing leases or the protected
// takeoff.
bool canPreemptNetRouteFromNodes(rtl::Net &net, size_t route_binding_index,
                                 const std::vector<RouteCutNode> &nodes);
// Retain the source endpoint and first physical takeoff while releasing the
// rest of one incomplete route.
bool unrouteNetRouteToTakeoff(rtl::Net &net, size_t route_binding_index);
// Release one unique route tail step while retaining the preceding committed
// prefix.
bool unrouteLastRouteStep(rtl::Net &net, size_t route_binding_index);
bool unrouteNetRouteTree(rtl::Net &net,
                         const std::vector<size_t> &route_binding_indices);
// Release every binding in one complete physical source tree atomically.
bool unrouteSourceRouteTree(const std::vector<NetRouteRef> &routes);

} // namespace fpga

namespace pnr
{

using RoutingNode = std::tuple<int, int, int, int>;

// Validate one bounded Grounding completion and preview every required cut.
// Exact nodes may not repeat, while Tile visits count only the Docking tail.
struct GroundingReplacement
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

struct GroundingReplacementResult
{
    bool success = false;
    int hops = 0;
    std::vector<RoutingNode> path;
    std::vector<fpga::RouteCutNode> cuts;
    std::vector<fpga::RouteCutNode> released;
};

GroundingReplacementResult
tryGroundingReplacement(const GroundingReplacement &request);


} // namespace pnr

namespace pnr
{

enum class TerminalEntryKind
{
    none,
    dst,
    local,
};

struct TerminalEntryCandidate
{
    TerminalEntryKind kind = TerminalEntryKind::none;
    int joint = -1;
    int joint2 = -1;
};

bool leaseConcreteTerminal(fpga::CBState &cb, int node, int pin,
                           const TerminalEntryCandidate &entry,
                           bool allow_existing_dst = false);

// Validate and lease physical resources without applying directional search
// marks.
bool leasePreparedJump(fpga::CBState &cb, int dst, int src, int joint,
                       int joint2, bool source, bool fork);
bool leaseConcreteIn(fpga::CBState &cb, int dst, int local, int joint = -1,
                     int joint2 = -1);

// Commit an already-proven numeric route atomically, restoring leases on
// failure.
bool commitPreparedRoute(std::vector<fpga::Wire> &route,
                         size_t *failed_fragment = nullptr);

// Prove every lease with only the specified cut nodes made available. Restore
// the live state before calling preempt. If it accepts, publish the prepared
// lease additions without another fallible operation. A rejecting callback
// must leave its victims unchanged. Empty callback means read-only preflight.
bool commitPreparedRouteWithPreemption(
    std::vector<fpga::Wire> &route, const std::vector<fpga::RouteCutNode> &cuts,
    const std::function<bool()> &preempt = {},
    size_t *failed_fragment = nullptr);

} // namespace pnr

namespace pnr
{

struct DockingLocalNode;

// Inspect the leases and foreign transit owners of a mandatory local path.
NodeMask &leasedLocalRouteNodes(fpga::Tile &tile, fpga::CBNodeNameType type);
bool localRouteNodeOwnedByNet(fpga::Tile &tile, const DockingLocalNode &node,
                              const rtl::Net &net);
bool distributedLocalNodeAvailable(fpga::Tile &tile, const DockingLocalNode &node,
                                   const rtl::Net &net);

} // namespace pnr

// Scheduler-facing Takeoff and Grounding preemption.
namespace pnr
{

struct RouteDesign;

// Diagnostic history, not an eligibility policy. Grounding/takeoff can displace
// transit, but cannot displace another endpoint. Route names are not resources.
using PreemptionBlockers =
    std::unordered_map<std::string, std::vector<std::string>>;

// Used by routing_test.cpp, arena_test.cpp, RoutePreemption.cpp.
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
// Net identity is sufficient, while a canonical source key joins split nets.
// Used by routing_test.cpp, RoutePreemption.cpp.
inline bool preemptionOwnerIsCurrentTree(bool same_net,
                                         const std::string &current_source_key,
                                         const std::string &owner_source_key)
{
    return same_net || (!current_source_key.empty() &&
                        current_source_key == owner_source_key);
}

// Routes participating in one atomic relocation transaction cannot preempt
// each other while their endpoint connectivity is rebuilt.
// Used by moving_test.cpp, RoutePreemption.cpp.
inline bool preemptionOwnerIsTransactionProtected(
    const std::unordered_set<std::string> &protected_source_keys,
    const std::string &owner_source_key)
{
    return !owner_source_key.empty() &&
           protected_source_keys.contains(owner_source_key);
}

// Takeoff may preempt a remembered transit victim only after every free exit
// failed.
// Used by routing_test.cpp.
inline bool shouldPreemptTakeoff(bool accepted_free_path, bool takeoff)
{
    return !accepted_free_path && takeoff;
}

// A complete docking bridge wins immediately. An incomplete reverse boundary
// may be cut only after the bounded search found no free suffix to commit.
// Used by routing_test.cpp.
inline bool dockingBoundaryMayPreempt(bool joins_frontiers,
                                      bool has_free_partial)
{
    return joins_frontiers || !has_free_partial;
}

// Used by routing_test.cpp.
inline bool transitPreemptionStepAllowed(bool preemption_enabled,
                                         bool protected_route,
                                         bool first_committed_step)
{
    return preemption_enabled && (first_committed_step || protected_route);
}

// Grounding may evict a transit destination only when every physically incoming
// destination node that can reach the requested local is already leased.
// Used by grounding_preemption.cpp, grounding_preemption.cpp.
template <typename IsTransitOwned>
int groundingPreemptionDst(fpga::CBType &type, const fpga::CBState &state,
                           int local, NodeMask incoming_dsts,
                           IsTransitOwned &&is_transit_owned)
{
    if (local < 0 || local >= CB_MAX_NODES)
    {
        return -1;
    }

    type.ensureDerivedMasks();
    NodeMask candidates =
        type.dsts_reaching_local.get(local).jump & incoming_dsts;
    if (candidates == NodeMask{} ||
        (candidates & ~state.dst_busy.jump) != NodeMask{})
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

// Used by grounding_preemption.cpp, grounding_preemption.cpp.
template <typename IsTransitOwned>
int groundingPreemptionDst(fpga::CBType &type, const fpga::CBState &state,
                           int local, IsTransitOwned &&is_transit_owned)
{
    if (local < 0 || local >= CB_MAX_NODES)
    {
        return -1;
    }

    type.ensureDerivedMasks();
    return groundingPreemptionDst(
        type, state, local, type.dsts_reaching_local.get(local).jump,
        std::forward<IsTransitOwned>(is_transit_owned));
}

struct GroundingTerminalPath
{
    int dst = -1;
    int joint = -1;
    int joint2 = -1;
};

std::vector<fpga::RouteCutNode>
groundingTerminalCuts(fpga::Tile &tile, const GroundingTerminalPath &entry);

// A logical sink assignment protects its terminal resources only after the
// route actually reaches that sink; an unfinished prefix remains preemptible.
// Used by grounding_preemption.cpp, RouteHelpers.cpp.
inline bool groundingOwnerProtectsEndpoint(bool binding_targets_tile,
                                           bool route_complete)
{
    return binding_targets_tile && route_complete;
}

// Grounding may preempt only the exact terminal path proven reachable by
// docking; sharing its destination node is not sufficient.
// Used by grounding_preemption.cpp, RoutePreemption.cpp, RouteMoving.cpp.
inline bool sameGroundingTerminalPath(const GroundingTerminalPath &lhs,
                                      const GroundingTerminalPath &rhs)
{
    return lhs.dst == rhs.dst && lhs.joint == rhs.joint &&
           lhs.joint2 == rhs.joint2;
}

// A successful grounding preemption must claim the freed terminal path before
// the displaced victim can be routed again by the outer pass scheduler.
// Used by grounding_preemption.cpp.
template <typename RetryGrounding>
bool retryGroundingAfterPreemption(bool preempted,
                                   RetryGrounding &&retry_grounding)
{
    return preempted && retry_grounding();
}

// Candidate iteration already encodes angle and wire-length priority. Keep
// the first candidate in each completion class, preferring a partial victim
// so one takeoff does not destroy completed work unnecessarily.
// Used by routing_test.cpp.
inline bool selectPreemptionCandidate(bool already_selected,
                                      bool selected_complete,
                                      bool candidate_complete)
{
    return !already_selected || (selected_complete && !candidate_complete);
}

// Diagnostic accounting uses the committed outcome, not a proposed bridge
// or a pre-commit completion flag. Positive means unfinished work grew.
// Used by routing_test.cpp.
inline int bridgePreemptionTaskDelta(size_t complete_victims, bool committed,
                                     bool requester_complete)
{
    return static_cast<int>(complete_victims) -
           static_cast<int>(committed && requester_complete);
}

// Inspect partial victims first, then allow completed foreign transit
// victim in every stage. The caller separately protects the current source
// tree, endpoint owners, and reciprocal preemption cycles. Every dependent
// binding of a shared segment must pass those checks and be cut together.
// Used by routing_test.cpp, RoutePreemption.cpp.
inline bool bridgePreemptionPhaseAccepts(bool fanout_stage, bool moving_stage,
                                         bool allow_complete_victim,
                                         size_t complete_victims)
{
    (void)fanout_stage;
    (void)moving_stage;
    return complete_victims == 0 || allow_complete_victim;
}

// Fanout transit preemption follows its stage policy without changing Generic
// preemption.
// Used by routing_test.cpp.
inline bool transitPreemptionEnabled(bool requested, bool fanout_stage,
                                     bool fanout_preemption_enabled)
{
    return requested && (!fanout_stage || fanout_preemption_enabled);
}

} // namespace pnr

namespace pnr::route_detail
{

bool leaseConcreteOut(fpga::CBState &cb, int local, int src, int joint = -1,
                      int joint2 = -1);

} // namespace pnr::route_detail
