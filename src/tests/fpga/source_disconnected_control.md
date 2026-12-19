# source_disconnected_control

Verify Moving Trunks rejects a register position with disconnected CE.
The trial output route alone cannot establish a valid candidate.

## Fixture

- Use the source candidate fixture's output and input maps.
- Provide a physical Q path from a candidate position.
- Keep the CE route disconnected at that position.
- Maintain real ownership for all fixture routes.
- Keep the register's receiver fixed.
- Retain the neighboring routed controls.

## Checks

- Call production Moving Trunks.
- Reject a candidate whose required CE cannot be routed.
- Verify that rejecting the trial restores the driver without failing the stage.
- Do not report an incomplete input as complete.
- Preserve unrelated routes.
- Ensure there were no successful foreign preemptions.
- Leave no queued foreign repair work.
- Check the fixture's pin and CB ownership.
- Exercise an unavailable CE with an otherwise eligible output.

## History

Updated the negative case for blocking failure after a requesting cut. The closed case now checks that the driver returns to its original slot.
Run `ctest --test-dir build-release -R '^fpga.source_disconnected_control$'`.
