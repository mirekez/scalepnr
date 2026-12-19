# destination_input_late_reject_closed

Exercise complete incident routing during Destination Moving.

Fixture

- Leave the remote independent input disconnected at the relocated Tile.
- Keep a register and its completed sibling branch at their original Tiles.
- Map three sink inputs, including a trigger and an independent input.
- Retain an outgoing connection from the cell that can move.
- Provide many packable choices and one designated target Tile.
- Use numeric CB connections and registered route bindings.
- Populate the device's reverse routing tables before any timed placement probe.

Checks

- Run the real Destination Moving entry point.
- Count calls to the retired whole-input proof.
- Require zero input-proof expansions.
- Require Destination Moving to reject the current move without latching a stage failure.
- Verify both original input routes and the receiver placement after rollback.
- Keep the failed connection inspectable through its live endpoint.
- Audit live CB and pin leases.
- Preserve the completed sibling branch.
- Check that ordinary routing does not preempt a foreign owner.
- Keep the stationary drivers and load fixed in the open control.
- Use the corresponding closed or open case to distinguish feasibility.

History
- Changed completion checks to follow blocking incident routing and checked that a rejected move restores its original routes.
