# angle_source_blocked_priority

Verify that source repair skips an occupied best-angle SRC.
The next best free exit should be tried before an opposite-angle exit.
Run the focused case with `ctest -R '^fpga.angle_source_blocked_priority$'`.

## Fixture

- Keep a routed prefix and a sink ingress separated by a gap.
- The gap starts at DST12 in Tile (10,2).
- Two JOINTs provide three exits from that Crossbar.
- The best exit has an encoded offset of (+6,0).
- The middle exit has an encoded offset of (+1,+1).
- The worst exit has an encoded offset of (-7,0).
- Each SRC's physical jump matches its encoded offset.
- A foreign complete route owns the best exit.

## Checks

- Confirm that the fixture orders the three exits as intended.
- Check that cancellation preserves all original leases.
- Check trace order before accepting the completed route.
- Verify that the route uses the middle exit and reaches the sink.
- Compare the foreign owner's route before and after repair.
- Unrouting the requester must leave the foreign lease in place.
- Audit the remaining occupancy and ownership.

## History

2026-11-26: encoded the fixture exits for bitmap-only SRC ordering.
