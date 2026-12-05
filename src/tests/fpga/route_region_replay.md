# route_region_replay

Check that bounded GAP Repair refuses a replacement across foreign transit
and queues the failed physical source for ordinary routing.

## Fixture

- Load the abstract region with 4,020 CBs and 8,959 route bindings.
- Keep the recorded endpoints, occupancies, and physical connectivity.
- Verify every physical arc of the captured replacement, ending at the busy sink LOCAL.
- The path crosses an occupied SRC at (37,12) and DST at (37,14).
- The receiving cell is at (38,14), so those nodes are ordinary transit.
- Find the actual binding that owns both transit nodes.

## Checks

- Audit live leases against the registered routes before attempting repair.
- An expired stage must leave the gap with zero search expansion.
- Retry with the original allowance of 131,072 search states.
- Release the failed source and queue the exact triggering sink.
- Preserve all other bindings and keep both cells in place.
- Search to the retained sink-side SRC within the supplied allowance.
- Perform zero cuts and defer ordinary source search to the queued restart.
- Audit the entire region after the attempt.

## History

The captured path formerly depended on cutting a mid-route jump.
Repair releases the sink-side visit before searching to its retained outgoing SRC.
The sink's mapped LOCAL remains the destination of the queued restart.
