# moving_takeoff_priority

Verify that Destination Moving selects the occupied Takeoff that can Ground
its input and repairs only the transit displaced by that choice.

Fixture topology

The existing trunk supplies the branch DST at Tile `(7,0)`.
The numeric-first SRC belongs to a separate complete transit route.
That exit goes east or takes a longer westward jump, depending on the mode.
The short westward SRC lands at `(5,0)/DST59`.
That landing can reach the moved input LOCAL.
`owner_908` occupies the short hop before Moving.
Its arrival `DST71` has a bypass to the retained sink at `(1,0)/DST89`.
The requesting branch cannot enter the bypass through its own branch DST.

Checks

Use the existing fixture with and without an explicit Moving focus.
Check that numeric order and angle priority differ before routing.
Require Moving to connect the released short hop to the sink LOCAL.
Require exactly one preemption and preserve the numeric-first transit.
Verify that the new branch owns the cut node and preserves its trunk.
Require `owner_908` to use its bypass and finish before Moving returns.
Check that the repaired binding does not enter the routing queue.
Audit ownership after the move and after releasing all test routes.

History

Updated the shared fixture for blocking Repair and documented both controls.
2026-11-26 — used westbound encoded offsets to keep numeric and angle orders distinct.
