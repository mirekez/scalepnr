# destination_output_island

Check sink Moving when a relocated driver's output cannot reach its old load.
Preserve the driver cluster and the original source trunk during output routing.

## Fixture

A linked LUT and generated output endpoint share the original placement.
A completed trigger trunk can reach the driver cluster's replacement Tile.
The output has a registered route to the original load before relocation.
Its new output component cannot reach the load at that old physical input.
In the second variant, a nearby compatible site has a free output bridge.
Keep its resource Tile and Crossbar mapping explicit.

## Checks
- The trigger reaches its input after the cluster and its output are connected.
- The generated output endpoint stays with its driver after success or rollback.
- The output load stays at its old placement after all sink candidates fail.
- The closed case restores the complete output route and its Landing lease.
- Exhausted parent positions release the private trigger Landing and keep the trunk.
- Rejection leaves the original driver placement and its output connected.
- Add a reachable site and require sink Moving to complete the output there.
- In both variants the output stays out of the queue.

Returning success would leave an incident output disconnected after Moving.
The final audit checks all physical leases and registered owners.

## History
Check the exact bypass whether it is recorded as typed or compact fragments.
The closed case now checks exhaustion of the parent placements as well.
