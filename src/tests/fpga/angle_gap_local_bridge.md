# angle_gap_local_bridge

Check that the angle-guided far GAP search takes a direct LOCAL bridge.
The retained prefix arrives at DST12 in Tile (10,2).
The retained suffix keeps LOCAL22 in Tile (20,2) after normalization.
The far GAP search has a fixed 16-state allowance.

## Fixture

- Direct SRC2 reaches one dead end and is tried first.
- LOCAL32 reaches SRC1, which jumps to 18 dead ends in the wrong direction.
- LOCAL32 also reaches the eastward SRC30 and the sink's DST20.
- The fixture preserves the original Takeoff and Grounding leases.
- The numeric node names denote abstract fixture Crossbar resources.

## Checks

- Immediate cancellation preserves the binding and existing SRC marks.
- Three labels account for the root, the direct dead end and the successful arrival.
- Repair reaches the mapped input via DST20 and preserves the original Takeoff.
- The completed binding uses two physical jumps and starts no source search.
- Teardown unroutes the binding and passes the ownership audit.

Run with `ctest -R '^fpga.angle_gap_local_bridge$'`.
The fixture is mode 1 in `angle_gap_priority_case`.
Mode 0 exercises the same geometry with a JOINT bridge.

## History

The fixture now compares angle priority within the bridged exits after the direct trial.
