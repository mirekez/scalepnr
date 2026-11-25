# source_boundary_restarts

Verify that source relocation can retry after releasing real transit.

## Fixture

A register can relocate to a position that can route its control input.
Its data path crosses individually owned transit boundaries.
A separate free reverse component has unusable placement candidates.
Each affected owner has an alternate route to its original sink DST.

## Required checks

Routing completes the requester's physical pins and chooses legal placement.
Its control input remains connected to the fixed control driver.
Releasing an owner frees the contested Tile's path.
The owner keeps its complete upstream Takeoff.
Its undisturbed Grounding keeps the same destination DST and LOCAL.
The owner has already repaired the hole using the supplied physical bypass.
The dedicated bypass, released node, and preemption counter prove a cut.
Unrelated routes retain their owners and resource leases.

The pin-lookup variant also checks reuse within the relocation call.
It verifies that the lookup context ends when the call finishes.
All completed and repaired bindings pass an ownership audit.

## History

Added a replay of repeated source retries through owned boundaries.
Check blocking repair through the bypass into the retained Grounding DST.
