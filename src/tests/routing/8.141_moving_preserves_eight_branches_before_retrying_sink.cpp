#include "OccupiedInputPlacement.h"

namespace routing_engines
{
void case8141()
{
    checkOccupiedPlacement(InputPlacementCase::keep_siblings);
}
// Keep all eight sibling routes and reconnect the sink at another position.
// Called by runRoutingEngineRegression() for 8.141_moving_preserves_eight_branches_before_retrying_sink.
} // namespace routing_engines
