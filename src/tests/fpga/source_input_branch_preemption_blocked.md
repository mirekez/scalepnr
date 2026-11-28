# source_input_branch_preemption_blocked

Verify Moving Trunks cannot preempt transit for a disconnected CE path.
Reachability must include the moved register's real input LOCAL.

## Fixture

- Start with an independently routed sibling on the CE driver tree.
- Place a foreign transit owner at the common branch hop.
- Map the candidate register's CE to the numeric input LOCAL.
- Remove the connection feeding the candidate's last incoming DST.
- Give the transit owner an independent bypass.
- Keep the new register output Takeoff available.

## Checks

- Attempt the move through the production Moving Trunks entry.
- Require explicit stage failure after the requesting route was cut.
- Reject the incomplete CE connection.
- Require zero successful foreign cuts.
- Keep the transit owner complete.
- Keep the retained CE sibling complete.
- Leave no repair task queued by this failed candidate.
- Verify placement and routing state through the fixture audit.
- Exercise the same last-mile requirement as the connected control.

## History

Adjusted the disconnected case to inspect the blocking failure. The closed case checks that exhausting placements ends Moving Trunks with its input unfinished.
Run `ctest --test-dir build-release -R '^fpga.source_input_branch_preemption_blocked$'`.
