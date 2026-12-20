namespace routing_engines
{

void checkPlacedReplacementBudget(bool moving_trunk, bool input_landing);

void case848()
{
    checkPlacedReplacementBudget(true, false);
    checkPlacedReplacementBudget(true, true);
}
// Check separate limits on a candidate Takeoff and a single transit route needed by a placed input.
// Called by runRoutingEngineRegression() for 8.48_moving_trunks_limit_placed_replacement_work.

} // namespace routing_engines
