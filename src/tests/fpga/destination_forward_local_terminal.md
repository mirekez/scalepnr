# destination_forward_local_terminal

Finish a forward trace at the exact LOCAL of the mapped sink.
The output LOCAL jumps directly to the sink Tile at DST21.
DST21 has a direct arc to the requested input LOCAL0.

## Required checks

The trace enters exactly two Tiles.
The first route fragment records the physical jump.
The next fragment keeps the numeric DST-to-LOCAL arc.
The last fragment identifies the input pin at LOCAL0.
The terminal callback can accept a reservation for its own input.
A declined reservation cannot be used to continue the route.
An occupied LOCAL blocks both a routed arrival and a LOCAL root.
A pin lease also blocks both probes.
Failed probes return an empty path.
Every probe preserves the fixture's existing occupancy.

## Two-LOCAL control

Replace the direct arc with DST21 to LOCAL31 to LOCAL0.
The forward fast trace reaches DST21 and exhausts its short choices.
It returns failure with two Tile frames and no route fragments.

## History

The fixture now uses the direct terminal as its success case.
The original multi-LOCAL terminal path is an exhaustion control.
