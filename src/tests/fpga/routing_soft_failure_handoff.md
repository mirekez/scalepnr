# routing_soft_failure_handoff

The first failure report also records the placed endpoint positions and their
mapped Crossbar LOCAL nodes for replay.

Check how Basic and Fanout dispatch continue after a soft route failure.

Fixture

- Use an abstract mesh with numeric, unit-length physical jumps.
- Permanently occupy the first task’s mapped sink LOCAL.
- Keep its source and sink placed at `(2,4)` and `(20,4)`.
- Place the second task’s free sink at `(6,6)`.
- Keep the second connection within the short routing allowance.
- Give the Fanout case a completed trunk from the shared source.
- Run the standard two-task batch in Basic and Fanout modes.

Checks

- Require the first task to remain incomplete and report a soft failure.
- Require the second task to complete in the same batch.
- Retire the first task from the active batch.
- Verify a single handoff, to Moving Trunks for Basic and Moving destinations for Fanout.
- Confirm both soft failure and endpoint details in the diagnostic report.
- Preserve the first sink’s occupied pin.
- Check that the remaining live binding is complete.

History

- Added an explicit test for the two soft-failure stages.
- Shortened the independent route to isolate handoff behavior from search depth.
