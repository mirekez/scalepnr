# destination_retained_shared_ce_foreign

Reject an occupied input LOCAL when its route carries another signal.

## Fixture

- Reuse the mesh and placed registers of `destination_retained_shared_ce`.
- A completed sibling reaches the target LOCAL through a retained ingress.
- Its physical driver and port remain the owners of that route.
- Request the other register's input with a different physical driver.
- Keep the contested LOCAL and terminal path live throughout the attempt.

## Checks

- Call the placed-connection Repair entry used after Moving.
- Require failure to attach the occupied input to a foreign driver.
- Preserve the existing route and its registered ownership.
- Audit the SRC, DST, JOINT, and LOCAL leases after the failed attempt.
- Use the actual current placement to map the disputed input LOCAL.
- Keep both tests on the same numeric connectivity.

## Positive case

The same-source case attaches the input and releases its obsolete private prefix.
Together the two cases tie reuse to the electrical source rather than pin equality.

## History

Updated with the same Repair entry as the positive reuse check.
The shared fixture now routes its fourth jump through a neighboring Tile.
