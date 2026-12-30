#include "OccupiedInputPlacement.h"

namespace routing_engines
{
// Check occupied driver placement with five completed sibling routes.
// Called by runRoutingEngineRegression() for 8.94_moving_skips_exhausted_occupied_placements.
void case894()
{
    checkOccupiedPlacement(InputPlacementCase::protect_landing);
}
} // namespace routing_engines
