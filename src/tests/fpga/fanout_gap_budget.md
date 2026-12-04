# fanout_gap_budget

Close a retained GAP in the presence of a broad free dead-end frontier.

## Fixture

- The raw cut ends at (5,6)/DST3537. Repair keeps (5,6)/SRC902.
- Another net owns the original cut SRC and its physical landing.
- The fixture adds 256 distinct, resolved exits with no continuation.
- The positive control adds one hop between the exact GAP boundaries.
- The original Takeoff and two-JOINT Grounding stay in the fixture.

## Checks

- A cancelled raw Repair preserves the retained route and leases.
- One state leaves the normalized DST-to-SRC GAP and its boundary leases intact.
- A zero-hop retry leaves the normalized route and its owners unchanged.
- Closing the new exit gives an unreachable cancellation control.
- The open exit connects exactly to DST3537 within the work allowance.
- The completed binding keeps its eleven physical hops and sink LOCAL.
- The preempting owner keeps its full route and registration.

## Run

`ctest --test-dir build -R '^fpga.fanout_gap_budget$' --output-on-failure`

## History

The bypass now starts at the retained DST so the test measures GAP work.
Connectivity and names are vendor-agnostic.
