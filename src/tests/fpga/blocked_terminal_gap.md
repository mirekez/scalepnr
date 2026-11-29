# blocked_terminal_gap

Verify that exact GAP Repair requires a usable terminal entry before tracing.

## Fixture

- Keep a driver Takeoff, a retained starting DST and a sink input LOCAL.
- Add a two-jump approach to the sink and 256 unrelated exits at the GAP start.
- Give the sink a direct Grounding entry, one JOINT or two JOINTs.
- Vary the entry owner between foreign transit and a sibling of the same signal.
- Add a second free entry in a separate control.
- Supply a preemption hook willing to approve one of the blocked cases.

## Checks

- A cancelled probe leaves fragments, owners and leases intact.
- Foreign transit on every entry makes the exact GAP search fail before expansion.
- A free entry or the exact same-signal approach closes the GAP.
- Repair never requests terminal preemption in any of these cases.
- Verify all three physical jumps in each completed route.
- Audit every lease against the retained, repaired or foreign route that owns it.

## Run

`ctest --test-dir build -R '^fpga.blocked_terminal_gap$' --output-on-failure`

## History

Updated the test when Repair became limited to closing the retained GAP.
The fixtures use typed numeric connectivity.
