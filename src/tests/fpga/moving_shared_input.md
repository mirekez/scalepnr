# moving_shared_input

Verify Destination Moving can reuse a completed physical control input.
Shared control pins inspect the existing route's source and continuity.

## Fixture

Build a source-connected data trunk and a reachable packed receiver.
Install a separate receiver's complete control route at the new position.
Use either a direct Grounding arc or a JOINT into the shared LOCAL.
Exercise typed LOCAL transit before the moved receiver is reached.
Vary whether the only apparent control route is detached or foreign.
Run the usual Destination Moving entry point.

## Checks

Require the data suffix and compatible control input to complete together.
Reuse the physical control path for the identical driver.
Reject an input from a different source or a disconnected route island.
Keep the live unfinished binding available for failure reporting.
Check that a failed recursive input does not become deferred work.
Preserve successful trigger placement when the recursive input fails.
Leave the existing control route undisturbed.
Audit every node lease and its registering binding.
Verify no lease remains after removing the stored routes.

## History

Require synchronous routing or a reported unresolved input.
