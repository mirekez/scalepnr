#include "OccupiedInputPlacement.h"

namespace routing_engines
{
void case8200()
{
    checkOccupiedPlacement(InputPlacementCase::keep_siblings);
}
// Take the occupied Landing at the first sink site without moving the shared driver.
// Called by runRoutingEngineRegression() for 8.200_moving_replaces_landing_with_eight_siblings.
} // namespace routing_engines
