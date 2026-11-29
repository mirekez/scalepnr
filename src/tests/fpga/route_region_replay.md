# route_region_replay

Check that bounded GAP Repair refuses a replacement across foreign transit
and queues the failed physical source for ordinary routing.

## Fixture

- Load the abstract region with 4,020 CBs and 8,959 route bindings.
- Keep the recorded endpoints, occupancies, and physical connectivity.
- Verify every physical arc of the captured replacement.
- The path crosses an occupied SRC at (37,12) and DST at (37,14).
- The receiving cell is at (38,14), so those nodes are ordinary transit.
- Find the actual binding that owns both transit nodes.

## Checks

- Audit live leases against the registered routes before attempting repair.
- An expired stage must leave the gap with zero search expansion.
- Retry with the original allowance of 131,072 search states.
- Release the failed source and queue the exact triggering sink.
- Preserve all other bindings and keep both cells in place.
- Validate the exact GAP with one initial label and no search expansions or cuts.
- Audit the entire region after the attempt.

The retained sink LOCAL is the third busy node along the recorded path.

## History

The captured path formerly depended on cutting a mid-route jump.
The retained landing's blocked approach now triggers an immediate ordinary restart.
