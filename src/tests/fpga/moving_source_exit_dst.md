# moving_source_exit_dst

## Purpose

Check that destination Moving routes the requester before repairing a cut.
The request uses an exit with a foreign binding on the DST at (5, 0).
The fixture runs both with a repair detour and without one.

## Fixture

The registered binding uses the contested DST on its way to a different sink.
The requesting sink can move to a position reached through the released node.
The second path changes SRC at (7, 0) and rejoins the owner's sink at (1, 0).

## Checks

- The route through the released exit reaches the requester's sink first.
- A synchronous detour preserves Takeoff SRC310 and reaches the owner sink via SRC305.
- With no detour, release the owner Takeoff, transit, and Grounding leases.
- Queue one fresh attempt in Moving. If it fails, end the stage with the requester still routed.
- A protected owner prevents a cut. No case leaves a pending victim repair.
- The final audit checks physical leases against registered ownership.

## Failure signal
A victim that reclaims the contested node can prevent the requester from
finishing. Lease checks expose partial owner release, and the queue checks
expose a missing, repeated, or deferred fresh attempt.

## History
Updated the exhaustion check when Moving began restarting the whole source tree.
