namespace routing_engines
{

void checkPlacedReplacementBudget(bool moving_trunk);

void case848()
{
    checkPlacedReplacementBudget(true);
}
// Check that a placed Moving Trunk can stop occupied proof before backward routing.
// Called by runRoutingEngineRegression() for 8.48_moving_trunks_limit_placed_replacement_work.

} // namespace routing_engines
