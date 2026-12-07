namespace routing_engines
{

void checkOccupiedTakeoffGrounding(bool overshooting_shortcut);

void case825()
{
    checkOccupiedTakeoffGrounding(true);
}
// Reject a short Grounding path that leaves the occupied Takeoff's original bounds.
// Called by runRoutingEngineRegression() for 8.25_moving_keeps_takeoff_bounds_through_grounding.

} // namespace routing_engines
