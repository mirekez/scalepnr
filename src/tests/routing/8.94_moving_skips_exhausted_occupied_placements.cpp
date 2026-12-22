#include "OccupiedInputPlacement.h"

namespace routing_engines
{
void case894()
{
    checkOccupiedPlacement(InputPlacementCase::protect_landing);
}
// Check occupied driver placement with five completed sibling routes.
// Called by runRoutingEngineRegression() for 8.94_moving_skips_exhausted_occupied_placements.
} // namespace routing_engines
