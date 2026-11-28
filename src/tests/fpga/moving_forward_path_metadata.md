# fpga.moving_forward_path_metadata

## Purpose

Keep wire metadata intact when the forward trace crosses a Tile.
The trace must carry the exact numeric node IDs and the selected arc aliases
into the recorded jump.

## Fixture

Two Tiles use a single JOINT bridge to reach a physical SRC.
The source arrival, JOINT, SRC, and landing DST use high node IDs.
The jump has distinct departure and landing aliases in the numeric tables.
The two cases start from a driver LOCAL or an already-owned DST.

## Checks

The placement probe receives the expected landing DST.
The SRC and JOINT are leased while the child checks the landing.
The resulting compact fragment has the selected source, JOINT and DST IDs.
The departure and landing aliases survive fragment construction.
An existing DST anchor retains its fork ownership.
A LOCAL anchor retains source takeoff metadata.
After return, the trace releases its temporary SRC and JOINT leases.
The pre-existing DST lease remains owned.

## History

The fixture uses the single-JOINT fast bridge supported in forward transit.
Longer chains are the responsibility of bounded Docking.
