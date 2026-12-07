namespace routing_engines
{

void checkOccupiedPlacementBounds();

void case756()
{
    checkOccupiedPlacementBounds();
}
// Check that Moving includes an occupied Takeoff in the whole placement corridor.
// Called by runRoutingEngineRegression() for 7.56_moving_keeps_bounds_after_occupied_takeoff.

} // namespace routing_engines
