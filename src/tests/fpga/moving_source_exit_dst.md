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
- The foreign binding retains its original Takeoff through SRC310.
- With a detour, repair reaches the foreign sink via SRC305 before returning.
- With no detour, Moving reports the broken binding and stops immediately.
- Both cases check that the scheduler has no pending victim repair.
- The final audit checks physical leases against registered ownership.

## Failure signal

A victim that reclaims the contested node can prevent the requester from
finishing. An incomplete victim and a successful return would defer a broken
binding to a later pass.

## History

Replaced the old pending-queue assertion with repair and failure checks.
