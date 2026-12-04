# source_pin_lookup_reuse

Verify physical pin lookup reuse within a real Moving Trunks attempt.
The lookup scope must close when the connection finishes.

## Fixture

Install independently owned transit routes across a reverse boundary.
Give each victim an alternate path to its original sink DST.
Include a packable position whose early SRC has no mapped driver output.
Provide one usable output and connected CE input at the legal position.
Count pin lookup hits and misses while the trace is active.
Check that the lookup scope starts empty.

## Checks

Require the source connection and its CE input to complete.
Verify the physical source and sink identities.
Require a real cut through a registered transit owner.
Verify each repaired bypass from the retained driver DST to the original Grounding.
Require all victims to be complete at return.
Check that the replaced transit SRC was released.
Require pin lookup hits to exceed the configured multiple of misses.
Check that the call releases its lookup scope.
Audit the live binding and lease registries.

## History

Updated the pin lookup case to check synchronous Repair during the same call.
Require the queue to be empty when the call returns.
