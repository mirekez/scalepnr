# moving_partial_routing

Verify Destination Moving fails when the only solution uses the old sink.
The separate `moving_partial_routing_witness` case proves that solution.

## Fixture

Import the registered numeric route geometry and the complete requester witness.
Keep two complete siblings of the partial victim.
Give the requester its own free SRC into the occupied DST in the sink CB.
Give the partial victim an independent arc through its existing gap.
Provide another arc from its released landing to the retained suffix.
Map resource pins to their actual CB Tiles.
Keep the old placement available to the explicit wire-routing witness.
The destination relocation has no alternative packable solution.

## Checks

Prove the request has no free completion before preemption.
Call the production Destination Moving entry point with the incomplete binding.
Require it to report failure and leave the requested binding incomplete.
Require zero cuts even though Grounding at the old sink could use preemption.
Keep the original gap in the partial owner.
Preserve the route lengths of the owner and both complete siblings.
Keep every cell in its original placement.
Require no deferred repair work.
Audit all live routes and resource owners.

## History

The original case exercised Grounding and synchronous repair of both victim gaps.
The witness still checks repair while this case checks relocation-only policy.
