# moving_landing_support

Verify why Destination Moving stops after landing one input.
Exercise a blocked recursive reset input at a genuinely packed position.

## Fixture

Use a reachable trigger path with two occupied-by-route JOINT claims.
Keep the original source-connected trunk or sibling.
Give the new position a separate reset pin mapping.
Drive Reset from its own physical output, separate from the triggering D signal.
Use real owners for the blocked resources.
Start the production Destination Moving operation.
Verify the trigger grounds at the packed replacement position.

## Checks

Attempt the reset input before returning from the move.
Report the actual unresolved reset in the failure reason.
Restore the original placement and both empty routes. Preserve the sibling trunk.
Preserve the reset binding and keep its route unfinished.
Check that the reset never becomes deferred routing work.
Find the successful Landing SCAN in the decisions and the retry in the final snapshot.
Verify the failure reports the restored CB and cell position after recursive search.
Audit the preserved route owners after failure.
Run the replay variant separately to check its exported reports.

## History

Verify the Reset leases and diagnostic trace after the failed suffix is released.
Audit the unchanged physical owners before leaving the fixture.
Updated the rejected move to verify rollback and the failed Reset input together.
