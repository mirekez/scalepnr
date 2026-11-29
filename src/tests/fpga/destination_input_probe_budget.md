# destination_input_probe_budget

Exercise complete incident routing during Destination Moving.

Fixture

- Use the dense retained graph with the wider input ordered first.
- Keep a register and its completed sibling branch at their original Tiles.
- Map three sink inputs, including a trigger and an independent input.
- Retain an outgoing connection from the cell that can move.
- Provide many packable choices and one designated target Tile.
- Use numeric CB connections and registered route bindings.

Checks

- Run the real Destination Moving entry point.
- Use the ordinary attempt budget with congestion tracing disabled.
- Keep the no-input-proof trace checks in the other ordering controls.
- Require the sink to reach the designated Tile.
- Check all incident bindings immediately on return.
- Check their source and sink coordinates against live placement.
- Audit live CB and pin leases.
- Preserve the completed sibling branch.
- Check that ordinary routing does not preempt a foreign owner.
- Keep the stationary drivers and load fixed in the open control.
- Use the corresponding closed or open case to distinguish feasibility.

History

- Followed blocking incident routing. The dense case now runs at ordinary tracing cost.
