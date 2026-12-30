#include "OccupiedInputPlacement.h"

namespace routing_engines
{
// Protect the occupied Landing and preserve all eight sibling routes during the sink retry.
// Called by runRoutingEngineRegression() for 8.141_moving_preserves_eight_branches_before_retrying_sink.
void case8141()
{
    checkOccupiedPlacement(InputPlacementCase::retry_with_siblings);
}
} // namespace routing_engines
