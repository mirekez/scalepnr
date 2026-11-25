# destination_forward_resolved_local_src

Follow a resolved LOCAL connection that lands on a SRC in another Tile.
The fixture uses a source, a relay, a bridge, and a sink Tile in a line.
The source jumps to a DST on the relay Tile.
The relay reaches a LOCAL with an exact loaded connection to the bridge SRC.
The bridge SRC jumps directly to the sink Tile's DST.

## Required checks

The free case must invoke the sink callback once and complete.
The trace enters the four Tiles in the physical route.
The route starts with the ordinary crossbar jump from the source.
The relay's DST-to-LOCAL arc retains both numeric node roles.
The physical LOCAL-to-SRC arc retains both coordinates and node numbers.
The bridge contributes a typed SRC-to-DST arc to the sink Tile.
The sink Tile preserves its DST-to-LOCAL arc and mapped input pin.
An occupied bridge SRC blocks the route before the terminal.
A three-frame budget stops the trace before it can accept the sink.
Neither failed control may return a partial route or probe an accepted pin.
All attempts preserve live resource and pin leases.

## Scope

The graph uses typed connectivity and vendor-agnostic fixture names.
Internal arcs are route fragments even when they consume no Tile frame.

## History

The frame assertion tracks Tile arrivals after internal routing moved to Docking.
