#pragma once

namespace pnr
{

// Maximum intermediate LOCALs and JOINTs in a fast Grounding or Takeoff.
// Set before routing starts.
inline unsigned ROUTING_EFFORT = 2;

// Check the depth of a compact endpoint path before using it in a fast probe.
// Called by traceFixedConnection(), dockGroundingFromSink() and DriverDockingSearch::blockedStart().
inline bool withinRoutingEffort(int joint, int joint2, unsigned effort = ROUTING_EFFORT)
{
    return static_cast<unsigned>((joint >= 0) + (joint2 >= 0)) <= effort;
}

}
