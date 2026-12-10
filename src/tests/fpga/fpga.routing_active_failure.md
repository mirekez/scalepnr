# fpga.routing_active_failure

Check terminal failure from the front of a Basic or Fanout batch.

## Setup

Build a numeric routing arena with a placed driver and sink.
Lease the sink's only input LOCAL and snapshot every Crossbar mask.
Give the Fanout driver a completed sibling trunk.
Queue another connection with a verified free path.
Enable the route failure artifacts in a temporary directory.

## Execution

Dispatch the blocked connection through the normal batch entry point.
Run once in Basic and once in Fanouts.
The active connection can try the corresponding Moving fallback.
Repeat dispatch after failure and after resetting the same stage watchdog.
Use a fresh router to route the second connection as a positive control.

## Acceptance

Require hard failure for the first connection.
Require empty pending and Moving queues.
Require the second connection to remain unattempted after failure.
Compare every SRC, DST, JOINT and LOCAL mask with the snapshot.
Check that repeat dispatch preserves the failure latch.
Check the named failure record, both endpoint PNGs, and the overview PNG at
the midpoint of the placed endpoints.

## History

Replaces the soft failure handoff check after Moving became synchronous.
