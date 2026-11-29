# destination_output_island

Check sink Moving when a relocated driver's output cannot reach its old load.
Preserve the driver cluster and the trigger connection during output routing.

## Fixture

A linked LUT and generated output endpoint share the original placement.
A completed trigger trunk can reach the driver cluster's replacement Tile.
The output has a registered route to the original load before relocation.
Its new output component cannot reach the load at that old physical input.
A nearby compatible sink placement has a free bridge to the output.
Only that alternate placement has the reachable input for the output.
Keep its resource Tile and Crossbar mapping explicit.

## Checks

Move the driver cluster and connect its triggering input.
Keep the generated output endpoint connected to its moved driver.
Require the output to finish via sink Moving to the reachable placement.
Check that both logical connections complete in the relocation call.
Check that the old input's Grounding lease is released.
Keep the completed output out of the pending routing queue.
Verify the output endpoint still follows its driver cluster.
Audit physical leases and registrations after both moves.

## History

Originally covered handing a disconnected output to ordinary routing.
Updated to exercise sink Moving after the old output cannot be repaired.
