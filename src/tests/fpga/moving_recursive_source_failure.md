# moving_recursive_source_failure

Verify Moving Trunks rejects a disconnected recursive input.
The failed input belongs to the grandchild of the original source move.

## Fixture

Build a chain of three cells that require actual nested placement changes.
Give the first two moves legal occupied-input routing work.
Remove the path that would have completed the most upstream input.
Reserve unrelated transit routes with registered owners.
Keep genuine live placement and branch choices.
Call the normal Moving Trunks entry point.

## Checks

Require failure of the requesting move and preserve unrelated routes.
Require the failed grandchild input to stay incomplete.
Require the backward-trunk rejection and hard stage failure to name the grandchild.
Keep the source placements that were reached before the failure.
Require no deferred routing for the failed input.
Preserve completed unrelated routes.
Audit each live lease and route registration.
Check recursive focus and stage scope end after failure.
Require no broad input proof.

## History

Check rejection and failure propagation without an unrelated transit cut.
The hard failure identifies the disconnected grandchild and both physical ports.
