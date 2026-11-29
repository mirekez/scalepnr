# fanout_retained_audit

Compare read-only whole-route reachability with exact GAP repair.

## Fixture

- Retain the source Takeoff, the GAP start and the private sink tail.
- The tail starts at DST21 and Grounds through its leased JOINT.
- A second arrival through DST22 can reach the same input LOCAL.
- Later add a free departure that lands at the original DST21.

## Checks

- The bound audit can find the sink through its own retained resources.
- The unbound audit cannot borrow the retained private terminal.
- The larger audit records the search frontier after the small probe exhausts.
- The audit rejects a different physical sink and a disconnected terminal.
- All diagnostic probes preserve fragments and ownership.
- GAP Repair rejects the different arrival and closes at the exact DST21.
- Audit the completed route against its leases.

## Run

`ctest --test-dir build -R '^fpga.fanout_retained_audit$' --output-on-failure`

## History

The fixture distinguishes the read-only witness from the exact Repair boundary.

Connectivity uses abstract numeric node identifiers.
