#pragma once

#include "RouteEndpoints.h"

namespace pnr
{
// Hold intermediate typed leases until the terminal continuation returns.
// Called by visitTypedLandingEntries() and TraceRouteForward::visitAllFastForward().
bool withEndpointPathLeases(const LocalNodePath &path, absl::FunctionRef<bool()> visit);
bool visitLandingEntriesByAngle(fpga::Tile &tile, int pin, fpga::Coord aim, const DirectionMasks *directions,
                                       absl::FunctionRef<bool(int)> allow,
                                       absl::FunctionRef<bool(const fpga::CBType::TerminalEntry &)> visit,
                                       absl::FunctionRef<bool()> stopped);
namespace landing_detail
{
// An arrival mask orders a pass; it never substitutes for a physical connection.
struct LandingEntryPass
{
    const LandingTarget &target;
    fpga::Coord aim;
    BackwardResolveIndex &index;
    const NodeMask *arrivals = nullptr;
    bool compact_only = false;
    bool defer_relays = false;
    int held_dst = -1;
};

using LandingPinVisitor = absl::FunctionRef<bool(int)>;
using LandingPinWalk = absl::FunctionRef<bool(LandingPinVisitor)>;

// Endpoint-specific admission and leasing. The pass supplies the reverse
// continuation; neither a compact nor a typed admission starts a search.
using LeasedLanding = absl::FunctionRef<bool(const BackwardTerminalIngress &, size_t)>;
struct LandingEntryLeases
{
    LandingPinVisitor allow_pin;
    absl::FunctionRef<bool(int, const fpga::CBType::TerminalEntry &, LeasedLanding)> compact;
    absl::FunctionRef<bool(LandingPinWalk, LeasedLanding)> typed;
    absl::FunctionRef<bool()> stopped;
};

// State borrowed by the terminal walk. The continuation runs while the ingress
// is leased; stopping enumeration does not by itself establish a route.
struct LandingIngressWalk
{
    const RouteEndpoints &endpoints;
    BackwardTakeoffRoute &result;
    bool &stopped;
    size_t &remaining_expansions;
    std::ostream *decisions = nullptr;
    const RouteOvershoot *overshoot = nullptr;
    std::optional<fpga::Coord> fixed_driver_position{};
    BackwardRouteDepth *depth = nullptr;
    // A supplied suffix is mandatory, even when its continuation rejects it.
    const BackwardTerminalIngress *suffix = nullptr;
    // A retained suffix can already own nodes in the projected routing state.
    bool retained_suffix = false;
    BackwardTakeoffStateView *path_states = nullptr;
};

void visitAllLeasedIngresses(const LandingEntryPass &pass, const LandingEntryLeases &leases,
                             LeasedLanding visit);

void visitAllLeasedIngresses(const LandingEntryPass &pass, const LandingIngressWalk &walk,
                             LeasedLanding visit);

// Fanout may reorder its branches only after a complete negative ingress probe.
bool canRuleOutFreeIngress(const LandingTarget &target, fpga::Coord aim,
                           BackwardResolveIndex &index, size_t work,
                           const std::function<bool()> &cancel);
} // namespace landing_detail

std::array<fpga::Wire, 2> terminalWires(
    const fpga::Tile &tile, int pin, const fpga::CBType::TerminalEntry &entry);
fpga::Wire typedEndpointEdge(const LocalSearchNode &from,
                            const LocalSearchNode &to);

} // namespace pnr
