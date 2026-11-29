# outside_deadend

Check fixed Grounding on inbound jumps at the edge of the Docking square.

## Fixture

An owned DST sits one Tile from the sink's Crossbar.
The only free route first jumps away from the sink and then back.
The positive route visits a detour five Tiles from the sink.
The negative route uses a detour seven Tiles from the sink.
The aggregate repeats both paths in four directions and with a relay.
A shared reverse index can provide the same physical incoming topology.

## Checks

Accept the free route along the eligible five-Tile boundary.
Require the completed path to use the fixture's precise detour jump.
Reject the otherwise free route through the out-of-window Tile.
Keep the in-window positive available after the index is warmed.
Reject the positive when its physical detour SRC is occupied.
An SRC deadend alone leaves the in-window reverse route available.
Keep the blocked route outside the window after setting an SRC deadend.
Preserve the original anchor lease and the sink's unleased input.
Keep the independently occupied terminal DST intact in its control.

## History

The earlier test allowed a reverse excursion beyond the Docking square.
It now keeps the same incoming geometry on both sides of the boundary.
The existing CTest dispatch continues to exercise both lease controls.
