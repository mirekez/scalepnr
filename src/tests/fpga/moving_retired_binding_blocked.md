# moving_retired_binding_blocked

Exercise recursive input routing after moving a register to a new Tile.
Inspect both its logical binding and its physical wire storage.

## Fixture

A twenty-Tile line holds an FDRE driver and an FDRE receiver.
Place the receiver in Tile 4 and install a complete route.
Release the route through the unrouting API.
Mark the wire storage retired while retaining the logical binding.
Move the receiver to Tile 19 and fix it at that position.
The old Tile remains reachable from the physical driver.
The proposed route to Tile 19 crosses Tiles 6, 11, and 15.
Omit the LOCAL-to-SRC arc at Tile 6.
Use the numeric reachability audit to verify this topology.

## Checks

Call the recursive input router for the driver's Q and the receiver's D.
Require the missing bridge to leave the input incomplete.
Check that the retained binding survives the attempt.
Keep the old physical storage empty and the receiver at Tile 19.
Check that recursive input routing avoids broad repair searches.
Audit the leases and registrations before and after the attempt.

## History

The original test covers inputs after route storage is released.
The selected sink is now fixed so the router checks the intended topology.
