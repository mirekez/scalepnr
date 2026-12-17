namespace routing_engines
{

void checkOccupiedTakeoffLanding(bool overshooting_shortcut);

void case825()
{
    checkOccupiedTakeoffLanding(true);
}
// Reject a short Landing path that leaves the occupied Takeoff's original bounds.
// Called by runRoutingEngineRegression() for 8.25_moving_keeps_takeoff_bounds_through_landing.

} // namespace routing_engines
