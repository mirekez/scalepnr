# basic_free_detour_disconnected

Verify that a captured free detour fails after its final input arc is removed.
The source is (75,1)/LOCAL142 and the sink is (12,13)/LOCAL84.
Load the recorded numeric alternatives and physical SRC priority data.
Install registered inter-Tile obstructions on unavailable outlets.
Represent the captured internal continuations as JOINTs.

## Required checks

Clear the arc from DST738 to LOCAL84 in the target Tile.
Confirm the disconnection with an independent read-only reachability check.
Run immediate cancellation before the bounded routing attempt.
Cancellation and the independent check must leave route storage empty.
Run the disconnected attempt with a 131,072-label ceiling.
Apply the ordinary 200-hop bound to its physical transitions.
Reject each proposed cut through the fixture's callback.
Require routing to fail with zero requests to apply a cut.
The requester must have no binding or stored route fragments.
Audit leases, registrations, and owners after the attempt.
The cancelled and bounded attempts use the same fixed endpoints.

## Scope

This checks the result of removing the terminal continuation.
The fixture preserves the captured alternative routes and real owners.
Connectivity is numeric and names are abstract.

## History

Retained the disconnected control with its original search limits.
