# destination_input_probe_budget_saturated

Exercise complete incident routing during Destination Moving.

Fixture

- Connect the far end of the dense retained input graph to the sink.
- Keep its 48 relay Tiles and 256 lanes per layer inside the horizontal overshoot limit.
- Keep a register and its completed sibling branch at their original Tiles.
- Map three sink inputs, including a trigger and an independent input.
- Retain an outgoing connection from the cell that can move.
- Provide many packable choices and one designated target Tile.
- Use numeric CB connections and registered route bindings.

Checks

- Run the real Destination Moving entry point.
- Count calls to the retired whole-input proof.
- Require zero input-proof expansions.
- Require the sink to reach the designated Tile.
- Check all incident bindings immediately on return.
- Check their source and sink coordinates against live placement.
- Audit live CB and pin leases.
- Preserve the completed sibling branch.
- Check that ordinary routing does not preempt a foreign owner.
- Keep the stationary drivers and load fixed in the open control.
- Use the corresponding closed or open case to distinguish feasibility.

History

- Changed completion checks to follow blocking incident routing.
- Moved the dense route's rows so its JUMPs cross the target column legally.
