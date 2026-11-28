#pragma once

#include "Crossbar.h"

#include <absl/functional/function_ref.h>
#include <optional>
#include <vector>

namespace fpga
{
struct Tile;
}

namespace pnr
{

enum class LocalSearchDirection
{
    output,
    input,
};

enum class LocalPathOrder
{
    shortest_first,
    by_first_joint,
};

struct LocalPath
{
    int joint = -1;
    int joint2 = -1; // First JOINT on a two-JOINT path.
};

// Visit short LOCAL-to-SRC or DST-to-LOCAL paths until one is accepted.
// Used by Local Search, fixed and Moving terminal probes, Fanouts and Repair.
bool localSearch(fpga::CBType &type, LocalSearchDirection direction,
                 int local, int jump, const NodeMask &blocked_joints,
                 absl::FunctionRef<bool(LocalPath)> visit,
                 LocalPathOrder order = LocalPathOrder::shortest_first);

// Return the first eligible path between a LOCAL and an exact SRC or DST.
// Used by Takeoff, Repair, diagnostics and the Crossbar compatibility methods.
std::optional<LocalPath> localSearch(
    fpga::CBType &type, LocalSearchDirection direction, int local, int jump,
    const NodeMask &blocked_joints = {});

// Find whether an output LOCAL can reach any free SRC with a resolved jump.
// Used by the placement Takeoff check and CBState::hasFreeOut().
bool localSearch(const fpga::CBState &state, int local);

// Read the loaded SRC candidates reachable from the output LOCAL.
// Used by Moving and topology checks during endpoint mapping.
const std::vector<uint16_t> *localSearchOutputs(const fpga::CBType &type,
                                               int local);

// Check whether a LOCAL has an output path in the loaded route Tile.
// Used by endpoint mapping, placement and Moving.
bool isRoutableOutputLocal(const fpga::Tile &tile, int local);

// Return the derived input paths grouped by LOCAL and then ordered by DST.
// Used by reverse ingress, Docking, packing, preemption and diagnostics.
const std::vector<fpga::CBType::TerminalEntry> &
localSearchEntries(fpga::CBType &type, int local);

// Materialize short paths to one input for diagnostic enumeration.
// Used by the RouteDesign and RouteDump detailed entry tables.
std::vector<LocalPath> localInputPaths(fpga::CBType &type, int local, int dst);

// Check both JOINTs against the mask of unavailable resources.
// Used by local leases, Moving placement, fixed terminal checks and packing tests.
inline bool terminalEntryAvoidsReservedJoints(int joint, int joint2,
                                              const NodeMask &reserved)
{
    return !reserved.testBit(joint) && !reserved.testBit(joint2);
}

// Check the occupancy of the exact input path selected by local search.
// Used by Docking, endpoint validation, diagnostics and leaseLocalInput().
bool canUseLocalInput(const fpga::CBState &state, int dst, int local,
                      LocalPath path, bool reuse_dst = false);

// Lease all resources of a selected DST-to-LOCAL path.
// Used by route commit and CBState::leaseIn().
bool leaseLocalInput(fpga::CBState &state, int dst, int local,
                     LocalPath path, bool reuse_dst = false);

// Check and lease the SRC and JOINTs of a selected output path.
// Used by Moving's output packing check.
bool leaseLocalOutput(fpga::CBState &state, int src, LocalPath path);

// Check whether a reached DST can enter any mapped, available pin.
// Used by RouteDump's tests of physical landing resources.
bool targetDstCanEnterPin(const fpga::Tile &tile, int dst, NodeMask pins,
                          bool reuse_dst = false);

// Check whether a compact entry or an unreserved longer JOINT chain may reach a mapped input.
// Used by traceFixedConnection() before starting a fixed-endpoint trace.
bool targetPinsMayHaveUnreservedEntry(const fpga::Tile &tile, NodeMask pins,
                                       const NodeMask &reserved_joints);

} // namespace pnr
