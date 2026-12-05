# angle_source_length_priority

Check that GAP Repair follows the shorter of two exits with the same angle.
The gap starts at DST12 in Tile (10,2).
The driver arrives through a retained prefix and the far DST20 keeps its Grounding.

## Fixture

- Direct SRC1 jumps ten Tiles east to the retained suffix.
- Direct SRC30 makes a one-Tile hop in the same direction.
- The next Tile provides a second jump to the retained suffix.
- Both alternatives are free and legally ordered by jump length.
- The short first jump appears first in the Crossbar angle cursor.

## Checks

- Immediate cancellation preserves route fragments and leases.
- GAP decisions show traversal of SRC30 before the longer exit.
- The completed binding contains the retained prefix and the two-jump bridge.
- Repair reports exactly one GAP success and no source search.
- The original Takeoff, suffix and Grounding leases stay registered.
- Teardown releases the binding and passes the ownership audit.

Run with `ctest -R '^fpga.angle_source_length_priority$'`.
The fixture is mode 2 in `angle_gap_priority_case`.
The numeric node names designate abstract fixture Crossbar resources.

## History

Both departures now use direct arcs so the comparison isolates jump length.
