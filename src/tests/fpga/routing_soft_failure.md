# Routing soft failure handoff

A failed Basic trunk waits for Moving Trunks while other Basic tasks run.
Fanouts hands its unfinished queue to Moving destinations at the first
failed suffix. Moving and Const treat failed connections as hard failures.

## Fixture

Use abstract numeric Crossbars and fixed endpoints.
The arena submits a blocked input before an independently routable input.
The scheduler fixture disconnects the nearest trunk sink and gives another
driver a short, free route. The disconnected driver's suffix remains parked.

## Execution

Run the arena batch with Generic, Fanout, Moving and Const modes.
Run the real scheduler with heartbeat dispatch and with batch dispatch.
The disconnected fixed endpoint reaches a terminal failure in Moving.

## Checks

Basic completes the independent trunk and defers its failed task once.
The arena keeps the blocked pin leased and the failed route unfinished.
Fanouts preserves the later suffix when the first one fails.
The real scheduler enters the correct Moving stage without a deadline.
Check the first soft event's text report and PNG and the hard-failure latch.

## History

Example 1 exposed the Basic handoff moving trunks the Basic stage had yet to try.
