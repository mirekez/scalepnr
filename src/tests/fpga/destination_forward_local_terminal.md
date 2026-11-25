# destination_forward_local_terminal

Finish a forward trace at a sink reached through two LOCAL nodes.
The source LOCAL jumps into the target Tile at DST21.
Inside that crossbar, DST21 connects to LOCAL31 and then to LOCAL0.
Only LOCAL0 may serve as the requested terminal.

## Required checks

The successful trace enters exactly two Tiles.
Docking finds the internal LOCAL chain within the target Tile.
The result starts with the physical jump from the source Tile.
The next two fragments preserve the exact typed arcs inside the target.
The last fragment identifies the sink pin at LOCAL0.
The probe may accept a reservation that belongs to its own input.
A declined reservation must never be used as transit.
A reservation on LOCAL31 blocks the path before the terminal.
An occupied LOCAL0 blocks both a routed arrival and a LOCAL0 root.
An existing input pin lease also blocks both arrivals.
Failed probes return an empty path.
No attempt may change the fixture's SRC, DST, JOINT, LOCAL or pin leases.

## Scope

The test exercises the forward trace and its Docking callback directly.

## History

The original test counted visits to individual nodes as trace frames.
It now counts Tile frames and checks the pin lease before terminal probing.
