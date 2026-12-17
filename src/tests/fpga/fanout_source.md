# fanout_source

## Purpose
Start another path from the driver of a completed trunk.
Preserve the existing path when the second connection fails.
Check ownership when either connection is removed first.

## Fixture

Build a numeric 7 by 7 arena with a driver at (2,2).
The original Takeoff goes east to a sink at (3,2).
The second sink is at (2,3).
Record the busy masks and pin leases before routing.
Exercise the free and blocked versions of the same request.

## Checks

The new route starts at the driver output LOCAL_16.
Require one southbound JUMP from the source and input LOCAL_17.
Keep the original eastbound JUMP and the first load connected.
When blocked, leave the occupied resources and route storage unchanged.
Remove the new branch and compare all masks to the original state.
In another run remove the original binding first.
Check the remaining path and the lease of its input pin.
Release the final path and check the driver resources.

## History

The fixture originally expected every sink to store the driver pin.
It now verifies the exact departure and the private JUMP count.
