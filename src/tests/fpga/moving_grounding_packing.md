# moving_grounding_packing

Report the actual packing failures at a reached Grounding candidate.

## Fixture

Keep a source-connected sibling and two occupied register slots.
Place the sink at a separate position.
Give the reached DST a JOINT chain into the mapped input.
Add a physical exit into a dead-end Tile.
Use real placed instances to claim both packing slots.
Keep the reachable packing Tile on the retained forward frontier.

## Checks

Require ordinary Destination Moving to reject relocation.
Keep the destination at its original position.
Keep the source-connected sibling and its leases.
Require the emitted report to name the reached coordinate and DST.
Find the candidate Crossbar report and both blocked positions.
Check the unreachable register position records why packing was skipped.
Check the attempted position names its blocking packing owner.
Check that the ordinary failure output prints the packing artifact.
Verify the main report points to the packing report.
Run the failure reporter in a child and check its exit status.
Use the replay companions to audit a blocked exit independently.

## History

This fixture originally covered the per-position packing diagnostics.
A physical exit now keeps the occupied Crossbar on the observed frontier.
