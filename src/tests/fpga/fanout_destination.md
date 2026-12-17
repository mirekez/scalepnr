# fanout_destination

## Purpose
Connect another sink at the arrival of a completed trunk.
Preserve the existing path when the second connection fails.
Check ownership when either connection is removed first.

## Fixture

Build a numeric 7 by 7 arena with a driver at (2,2).
The original Takeoff goes east to a sink at (3,2).
The second sink uses a different input at (3,2).
Record the busy masks and pin leases before routing.
Exercise the free and blocked versions of the same request.

## Checks

The new route references the original DST in its first record.
Require zero new JUMPs and a connection to LOCAL_18 through JOINT_8.
Keep the original eastbound JUMP and the first load connected.
When blocked, leave the occupied resources and route storage unchanged.
Remove the new branch and compare all masks to the original state.
In another run remove the original binding first.
Check the remaining path and the lease of its input pin.
Release the final path and check the driver resources.

## History

The fixture originally expected every sink to store the driver pin.
It now verifies the exact departure and the private JUMP count.
