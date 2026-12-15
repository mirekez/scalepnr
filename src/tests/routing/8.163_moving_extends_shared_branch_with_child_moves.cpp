namespace routing_engines
{
void checkMovedFanoutTree(bool allow_child_moves);

void case8163()
{
    checkMovedFanoutTree(true);
}
// Exercise the shared JOINT extension while allowing input drivers to move.
// Called by runRoutingEngineRegression() for 8.163_moving_extends_shared_branch_with_child_moves.
} // namespace routing_engines
