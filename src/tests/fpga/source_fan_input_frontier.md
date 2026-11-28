# source_fan_input_frontier

Verify Moving Trunks routes a candidate input from the retained Fanout frontier.
The disconnected control removes the approach to the input.

## Fixture

- Keep a completed sibling branch on the input driver's tree.
- Use the numeric fanout frontier defined by the fixture.
- Map the moved source's required input LOCAL.
- Provide more than one possible candidate position.
- Leave the requesting output route available.
- Disconnect the final approach in the negative variant.

## Checks

- Find the reachable branch point in the connected case.
- Verify the new position routes its input and output.
- Preserve the original sibling branch.
- Reject a candidate whose last mile is disconnected.
- Handle the hard stage failure of the disconnected control.
- Preserve real foreign transit owners on rejection.
- Leave no deferred repair task.
- Check endpoint ownership after the attempt.
- Audit CB leases and route registrations.

## History

Updated the disconnected variant for blocking Moving Trunks failure. The closed case checks that exhausting placements ends Moving Trunks with its input unfinished.
Run `ctest --test-dir build-release -R '^fpga.source_fan_input_frontier$'`.
