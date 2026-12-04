# fanout_remote_takeoff_blocked

Reject the captured remote bypass when its second hop is also foreign transit.

## Fixture

- Load the same retained route as the remote Takeoff regression.
- The original cut is disconnected from the source-side GAP boundary.
- A possible driver restart would use a resolved intermediate LOCAL.
- Install a real foreign owner on the second physical SRC of that route.
- The second jump is outside Grounding and does not belong to the driver.

## Checks

- Raw GAP Repair rejects the disconnected retained boundary.
- No leases move during the raw failure.
- Fanouts preserves the connected source prefix and queues only the failed binding.
- The unrelated Takeoff and the occupied second hop survive intact.
- The preemption counter stays at zero even with preemption enabled.
- Audit registered owners for both independent signals.

## Run

`ctest --test-dir build -R '^fpga.fanout_remote_takeoff_blocked$' --output-on-failure`

## History

Kept the extra transit owner as the control for remote endpoint policy.

Connectivity and names are vendor-agnostic.
