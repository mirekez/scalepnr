# angle_gap_joint_priority

Verify that GAP Repair ranks JOINT departures by angle after trying direct JUMPs.
The retained driver prefix ends at DST12 in Tile (10,2).
The normalized GAP ends at the mapped input LOCAL22 in Tile (20,2).

## Fixture

- Direct SRC2 leads to a single dead end.
- JOINT31 reaches two further SRCs from DST12.
- SRC1 jumps away from the sink to 18 dead ends.
- SRC30 jumps toward the sink and reaches DST20.
- The exact Repair allowance is 16 labels.

## Checks

- Cancel Repair and compare route fragments, leases, and committed deadends.
- Spend three labels on the root, the direct dead end, and the eastward arrival.
- Verify the completed route uses SRC30 and DST20.
- Keep the original source prefix and input reservation.
- Count zero ordinary source searches.
- Unroute the completed binding and audit ownership.

Run with `ctest -R '^fpga.angle_gap_joint_priority$'`.
The fixture is mode 0 in `angle_gap_priority_case`.
Mode 1 uses a LOCAL for the same comparison.

## History

Moved the competing westward exit into the JOINT phase to exercise direct-first Repair.
