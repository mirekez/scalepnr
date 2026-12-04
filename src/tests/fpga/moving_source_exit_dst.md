# moving_source_exit_dst

Exercise destination Moving when a foreign transit binding occupies the DST at (5, 0).

## Fixture

The foreign trunk starts at (3, 0) and grounds its sink at (1, 0).
The requesting sink can move to a position reached through the released node.
The open control adds an alternate departure from (7, 0) through SRC305.
The closed control omits that departure and keeps the same occupied exit.

## Checks

- The route through the released exit reaches the requester's sink first.
- Repair from DST600 through SRC305 and SRC405 to the owner's retained DST700.
- Keep DST500 with the completed requester and release the old transit SRCs.
- With no detour, release the owner Takeoff, transit, and Grounding leases.
- Queue one fresh attempt in Moving. If it fails, end the stage with the requester still routed.
- A protected owner prevents a cut. No case leaves a pending victim repair.
- The final audit checks physical leases against registered ownership.

## Failure signal

A victim that reclaims the contested node can prevent the requester from
finishing. Lease checks expose partial owner release, and the queue checks
expose a missing, repeated, or deferred fresh attempt.

## History
Updated the open control for synchronous Repair from the retained driver DST.
The closed control still checks the release and one fresh stage restart.
