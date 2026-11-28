# moving_local_gap_routing

Verify Destination Moving leaves a short free gap leading to the original sink.
The separate `moving_local_gap_witness` case proves that the gap is routable.

## Fixture

Install six bindings to a common driver with partial shared prefixes.
Leave one binding with a missing connection to its sink.
Keep all other binding routes complete and owned.
Provide a short free route that joins the retained prefix to the sink.
Map every output and input to its physical CB and LOCAL.
Use the ordinary destination-mover entry point.

## Checks

Require Destination Moving to report failure when no new sink can be placed.
Keep the binding incomplete with its original gap.
Preserve the stored route length and resource position of all six sinks.
Require zero cuts and an empty set of affected tasks.
Require an empty pending routing queue after failure.
Audit the live route owners and all leases.

## History

The original case checked the owner of the DST at the repaired boundary.
The separate witness retains that check for explicit wire repair.
