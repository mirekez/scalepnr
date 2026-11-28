# fpga.source_input_preflight

Moving Trunks retries a rejected placement after routing its actual inputs.
The first placement has a legal Takeoff and an accessible control input.
Its data input has a free terminal disconnected from its driver.

## Fixture

Place the register at (7,2), with its data and control drivers on the same row.
Expose two register slots with distinct Takeoff directions from the sink.
The exit at (2,0) has the better angle toward the old driver.
The fallback at (1,1) has free routes from both input drivers.
Keep the fixture's existing control tree registered as background traffic.

## Execution

Call `moveUnfinishedTrunk()` for the register's output connection.
Let the ordinary Moving Trunks path route other inputs in the call stack.
Keep the preemption setting and stage deadline from the fixture.

## Checks

Require the first placement to appear before the successful fallback.
Require complete output, control, and data bindings at the fallback.
Audit all occupied resources against registered owners.
Check that no private speculative input proof runs at the first placement.

## History

The fallback geometry was offset to retain the intended order after
backward ingress began ranking physical angles before numeric DST IDs.
