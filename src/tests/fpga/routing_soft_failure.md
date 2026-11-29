# Routing soft failure handoff

A failed Basic trunk waits for Moving Trunks while other Basic tasks run.
A failed Fanout suffix waits for Moving destinations while other suffixes
run. Moving and Const treat failed connections as hard failures.

## Fixture

Use abstract numeric Crossbars and fixed endpoints.
The arena submits a blocked input before an independently routable input.
The scheduler fixture disconnects the nearest trunk sink and gives another
driver a short, free route. The disconnected driver's suffix remains parked.

## Execution

Run the arena batch with Generic, Fanout, Moving and Const modes.
Run the real scheduler with heartbeat dispatch and with batch dispatch.
Each disconnected fixed endpoint reaches a terminal failure in its Moving stage.

## Checks

Basic completes the independent trunk and defers its failed task once.
The arena keeps the blocked pin leased and the failed route unfinished.
Fanouts completes the independent suffix and defers only the failed load.
The real scheduler enters the correct Moving stage without a deadline.
Check the first soft event's text report and PNG and the hard-failure latch.

## History

Example 1 exposed both handoffs moving connections their stages had yet to try.

The fixture also checks that an ordinary soft failure keeps ownership intact.
