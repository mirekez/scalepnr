# fpga.remote_local_reservation

## Purpose

Check a packed input's LOCAL reservation after a forward jump into its Tile.
The placed input owns a reservation even before any route leases that LOCAL.

## Fixture

Three Tiles use abstract numeric crossbar nodes.
The trace arrives in the middle Tile through a physical SRC-to-DST jump.
The middle arrival reaches a LOCAL which can relay to an outgoing SRC.
A packed input on the middle Tile reserves that same LOCAL.
The cold case starts before the Tile's placement reservation index is built.

## Checks

The trace rejects foreign transit through the packed input's LOCAL.
The same restriction applies once the reservation index has been initialized.
The terminal callback accepts the LOCAL when it is the connection's own input.
A second, unreserved LOCAL remains available as a single-node transit bridge.
The accepted endpoint fragment retains the LOCAL input's numeric identity.
Each return leaves committed occupancy and pin leases intact.

## History

Originally used a dedicated LOCAL link between Tiles.
Updated to check reservations through ordinary angle-guided transit.
The backward reservation fixture covers dedicated incoming LOCAL links.
Both fixtures preserve the packed input reservation rule.
