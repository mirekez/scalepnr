# source_boundary_restarts

Verify that source relocation can retry after releasing real transit.

## Fixture

A register can relocate to a position that can route its control input.
Its data path crosses individually owned transit boundaries.
A separate free reverse component has unusable placement candidates.
Each affected owner can reach its original sink DST from a separate Takeoff.

## Required checks

Routing completes the requester's physical pins and chooses legal placement.
Its control input remains connected to the fixed control driver.
Releasing an owner frees the contested Tile's path.
The retained driver DST has no route to the bypass, so GAP Repair must queue a restart.
Its undisturbed Grounding keeps the same destination DST and LOCAL.
Drain the queued owner through ordinary Moving Trunks and verify its replacement Takeoff.
The dedicated bypass, released node, and preemption counter prove a cut.
Unrelated routes retain their owners and resource leases.

The pin-lookup variant also checks reuse within the relocation call.
It verifies that the lookup context ends when the call finishes.
All completed and repaired bindings pass an ownership audit.

## History

Added a replay of repeated source retries through owned boundaries.
Moved the bypass upstream to keep the retained boundary blocked after the orientation correction.
