# angle_gap_local_bridge

Check that an exhausted far GAP search leaves its retained route intact.
The retained prefix arrives at DST12 in Tile (10,2).
The retained suffix starts at DST20 in Tile (20,2).
The far GAP search has a fixed 16-state allowance.

## Fixture

- SRC1 leads to 18 physical landings in the wrong direction.
- Each landing exposes a LOCAL with no path to the retained suffix.
- A separate path to the suffix would need a LOCAL followed by a JOINT.
- The fixture preserves the original Takeoff and Grounding leases.
- The numeric node names denote abstract fixture Crossbar resources.

## Checks

- Immediate cancellation preserves the binding and existing SRC marks.
- The supported angle scan exhausts its state allowance.
- Repair leaves the binding incomplete and keeps its retained leases.
- The attempt produces no GAP success and starts no source search.
- Teardown unroutes the incomplete binding and passes the ownership audit.

Run with `ctest -R '^fpga.angle_gap_local_bridge$'`.
The fixture is mode 1 in `angle_gap_priority_case`.
Numbered case 6.4 checks a nearby direct LOCAL-to-SRC relay.

## History

2026-11-29: replaced the source fallback expectation with bounded GAP failure.
