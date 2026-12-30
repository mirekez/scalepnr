namespace routing_engines
{

void checkOccupiedTakeoffLanding(bool overshooting_shortcut);

// Reject a short Landing path that leaves the occupied Takeoff's original bounds.
// Called by runRoutingEngineRegression() for 8.25_moving_keeps_takeoff_bounds_through_landing.
void case825()
{
    checkOccupiedTakeoffLanding(true);
}

} // namespace routing_engines
