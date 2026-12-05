# fanout_retained_audit

Compare read-only whole-route reachability with exact GAP repair.

## Fixture

- Retain the source Takeoff, the GAP start and the private sink tail.
- The tail starts at DST21 and Grounds through its leased JOINT.
- A second arrival through DST22 can reach the same input LOCAL.
- Only DST22 has a physical jump from the retained source prefix.

## Checks

- The bound audit can find the sink through its own retained resources.
- The unbound audit cannot borrow the retained private terminal.
- The larger audit records the search frontier after the small probe exhausts.
- The audit rejects a different physical sink and a disconnected terminal.
- All diagnostic probes preserve fragments and ownership.
- GAP Repair enters through DST22 and preserves the mapped LOCAL and its JOINT.
- Audit the completed route against its leases.

## Run

`ctest --test-dir build -R '^fpga.fanout_retained_audit$' --output-on-failure`

## History

Updated to check the normalized input LOCAL boundary during exact Repair.

Connectivity uses abstract numeric node identifiers.
