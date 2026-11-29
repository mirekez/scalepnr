# angle_gap_local_bridge

Check that the angle-guided far GAP search takes a direct LOCAL bridge.
The retained prefix arrives at DST12 in Tile (10,2).
The retained suffix starts at DST20 in Tile (20,2).
The far GAP search has a fixed 16-state allowance.

## Fixture

- SRC1 leads to 18 physical landings in the wrong direction.
- Each landing exposes a LOCAL with no path to the retained suffix.
- The eastward path enters LOCAL32 directly from DST12 and leaves through SRC30.
- The fixture preserves the original Takeoff and Grounding leases.
- The numeric node names denote abstract fixture Crossbar resources.

## Checks

- Immediate cancellation preserves the binding and existing SRC marks.
- Angle order finds the eastward route before the wrong-direction exits consume the allowance.
- Repair joins the exact DST20 and keeps the original Takeoff and Grounding.
- The completed binding uses two physical jumps and starts no source search.
- Teardown unroutes the binding and passes the ownership audit.

Run with `ctest -R '^fpga.angle_gap_local_bridge$'`.
The fixture is mode 1 in `angle_gap_priority_case`.
Mode 0 exercises the same geometry with a JOINT bridge.

## History

2026-11-29: shared fast search exercises an eastward LOCAL bridge.
