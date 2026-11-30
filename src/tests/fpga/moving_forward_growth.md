# moving_forward_growth

## Purpose

Check that Moving destinations probes placement only along its connected trace.
A path can use a JOINT in a Crossbar before taking its next physical jump.
That internal connection uses the current Tile entrance.

## Fixture

Use a row of five Tiles, numbered 0 through 4.
The retained branch starts at an occupied DST in Tile 0.
The first physical jump bypasses Tile 1 and reaches Tile 2.
A JOINT connects the arrival DST to the outgoing SRC within Tile 2.
The second physical jump bypasses Tile 3 and reaches the sink in Tile 4.
The diagnostic callback keeps the pre-search state of each visited Tile.

## Assertions

A persistently marked departure rejects every attempt and keeps its mark.
After clearing that fixture mark, placement probes run on Tiles 0, 2 and 4.
The final probe sees the live prefix leases and a single entrance in Tile 2.
The diagnostic baseline excludes those new leases.
The resulting route includes the JOINT and both physical jumps.
Returning from the trace restores its temporary leases.
A one-expansion budget stops the trace at its root.
An occupied outgoing SRC stops the trace and retains its lease.

## History

Replaced two zero-offset jumps with a directed JOINT bridge in Tile 2.
