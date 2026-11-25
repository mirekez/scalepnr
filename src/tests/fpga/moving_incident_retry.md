# moving_incident_retry

Verify that a second destination relocation repairs all incident connections.
An earlier legal move left one of the register's inputs disconnected.

## Fixture

Place the register at a packable position with a completed data output.
Keep a source-connected prefix of the blocked control input.
Provide a second position with reachable control and data routes.
Include a position with a reachable input and no output Takeoff.
Run both single-task and Moving batch entry points.
Keep wire-only and deadline controls at the intermediate position.

## Checks

Require the positive modes to select the reachable second position.
Preserve the logical control route binding ID across the move.
Require the output binding to be complete before Moving returns.
Check that the output has no deferred route task.
Verify every live incident input and output remains complete.
Keep the previously fixed placement flag in the fixed-cell mode.
Verify resource reservations match the final positions.
Preserve the two stationary neighboring endpoints.
Audit all owners and leases when the operation finishes.

## History

Require completion of the moved output inside the same routing call.
