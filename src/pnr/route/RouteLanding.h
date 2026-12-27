#pragma once

#include "RouteEndpoints.h"

namespace pnr
{
// Hold intermediate typed leases until the terminal continuation returns.
// Called by visitTypedLandingEntries() and TraceRouteForward::fastForwardSearch().
bool withEndpointPathLeases(const LocalNodePath &path, absl::FunctionRef<bool()> visit);
bool visitLandingEntriesByAngle(fpga::Tile &tile, int pin, fpga::Coord aim, const DirectionMasks *directions,
                                       absl::FunctionRef<bool(int)> allow,
                                       absl::FunctionRef<bool(const fpga::CBType::TerminalEntry &)> visit,
                                       absl::FunctionRef<bool()> stopped);
std::array<fpga::Wire, 2> terminalWires(
    const fpga::Tile &tile, int pin, const fpga::CBType::TerminalEntry &entry);
fpga::Wire typedEndpointEdge(const LocalSearchNode &from,
                            const LocalSearchNode &to);

} // namespace pnr
