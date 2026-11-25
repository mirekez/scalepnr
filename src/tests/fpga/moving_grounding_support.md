# moving_grounding_support

Verify why Destination Moving stops after grounding one input.
Exercise a blocked recursive reset input at a genuinely packed position.

## Fixture

Use a reachable trigger path with two occupied-by-route JOINT claims.
Keep the original source-connected trunk or sibling.
Give the new position a separate reset pin mapping.
Use real owners for the blocked resources.
Start the production Destination Moving operation.
Verify the trigger grounds at the packed replacement position.

## Checks

Attempt the reset input before returning from the move.
Report the actual unresolved reset in the failure reason.
Preserve the newly grounded trigger, placement and leases.
Preserve the reset binding and keep its route unfinished.
Check that the reset never becomes deferred routing work.
Check that failure diagnostics identify the accepted packing candidate.
Verify the diagnostics show the live CB and cell position.
Audit the preserved route owners after failure.
Run the replay variant separately to check its exported reports.

## History

Update the reset failure assertion for blocking recursive routing.
