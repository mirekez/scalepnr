# moving_numeric_input_anchor

Moving Trunks must finish a register's enable input after changing its placement.
The enable driver already has a routed branch to a sibling register.
A retained landing on that branch can reach the moved register in the open case.
The same landing has no connection to the register in the closed case.

## Fixture

Place the enable driver at (6,0) and the sibling at (3,0).
Move the input receiver from (7,0) to (1,0) before routing its CE input.
Use the production input-routing entry point with preemption disabled.
Run the open and closed cases once for each retained-route representation.
One representation stores the existing route as compact Crossbar fragments.
The other stores its transit connections as numeric edges.
Both keep the original Takeoff and use the same physical resources.

## Checks

Require the open case to complete the CE binding in the requesting call.
Require the closed case to leave that binding incomplete.
Fix the receiver at its selected position before checking the disconnected case.
Check the enable driver and sibling positions after routing.
Compare every sibling fragment's geometry, node identity, and ownership flags.
Audit the Tiles for missing or conflicting leases and registrations.

## History

The original fixture compared both encodings after moving a receiver.
The fixed receiver now keeps recursive routing from selecting a different placement.
