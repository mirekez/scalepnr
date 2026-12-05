# angle_source_preset_deadend

Check that GAP Repair honors a persistent SRC deadend on its preferred exit.
The gap starts at DST12 in Tile (10,2).
The retained prefix arrives from the driver through the preceding Tile.
The retained suffix starts at DST20 and reaches its original Grounding.

## Fixture

- DST12 connects directly to both SRCs and gives the short eastward SRC30 priority.
- A longer eastward jump from SRC1 goes directly to the retained suffix.
- The fixture marks SRC30 as a deadend while leaving its lease free.
- The SRC30 jump leads to an intermediate Tile, before the retained suffix.

## Checks

- Immediate cancellation preserves the route and all current leases.
- The GAP decision trace rejects SRC30 before descending through SRC1.
- The completed bridge keeps the direct exit and its original suffix.
- Repair reports exactly one GAP success and no source search.
- The existing SRC30 mark and retained boundary leases stay in place.
- Teardown passes the route ownership audit.

Run with `ctest -R '^fpga.angle_source_preset_deadend$'`.
The fixture is mode 7 in `angle_gap_priority_case`.
The numeric node names designate abstract fixture Crossbar resources.

## History

Both departures now use direct arcs so the preset mark is needed to skip SRC30.
