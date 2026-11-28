# fpga.moving_forward_observer_work

## Purpose

Check the placement observer's snapshot work in an angle-guided trace.
Each actual DST placement probe gets one preceding observer call.

## Fixture

The trace starts from a source-connected LOCAL in the first Tile.
A single local bridge reaches a physical SRC.
A long alternate LOCAL chain also leads to that SRC.
The SRC jumps to a DST in the second Tile.
That DST is the only placement candidate in the fixture.

## Checks

One run accepts the terminal and records the short typed route.
The other run declines it and returns with the fast cursor exhausted.
There is exactly one actual placement probe in either case.
Observer calls precede their probe and copy only the path's occupied Tiles.
Expansion counts describe the two physical frames.
The long alternate chain causes no additional placement probe.
The proof restores its temporary leases on return.

## History

Added to measure snapshot work during forward placement.
Updated to exercise a legal single-node bridge after transit full search
was removed from the forward trace.
