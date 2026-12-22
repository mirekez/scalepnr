#include "OccupiedInputPlacement.h"

namespace routing_engines
{
void case8186()
{
    checkOccupiedPlacement(InputPlacementCase::replace_landing);
}
// Preserve the I2 driver and verify all three routes displaced by the occupied JUMP.
// Called by runRoutingEngineRegression() for 8.186_moving_keeps_driver_after_replacing_three_branches.
} // namespace routing_engines
