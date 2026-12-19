# destination_input_preemption_component

Exercise Destination Moving when an independent input shares a contested path.

Fixture

- Leave the far end of the converging reverse component disconnected.
- Keep a completed trigger trunk from a stationary register.
- Move a sink with an independent input and an existing output.
- Give its independent input a numeric Takeoff toward the new Tile.
- Install a foreign transit whose bypass reaches its original Landing DST.
- Register the owning binding of every occupied node.

Checks

- Run the real Destination Moving entry point.
- Require zero expansions by the retired input proof.
- Require Destination Moving to reject the current move without latching a stage failure.
- Check that the original input, output and sink placement survive rollback.
- Require zero preemptions and preserve the complete foreign transit.
- Audit ownership on the live routes after the failure.
- Use the topology control to distinguish an available path from a cut.
- Exercise the ordinary completed transit eligibility checks.
- Preserve stationary endpoint placements in the open control.
- Check the route and lease registries for orphan or conflicting owners.
- Keep placement and routing checks within the same operation.

History
- This 104-slot fixture retains its explicit test depth of 200 in both component cases.
- Added the ownership check for a Takeoff with no Landing path and checked that a rejected move restores its original routes.
