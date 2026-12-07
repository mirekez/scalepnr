# destination_triangle

Exercise input and output reconnection in a three-cell Moving fixture.

Fixture

- Keep the register and original input driver at their stationary Tiles.
- Give the register a completed sibling branch before Moving starts.
- Route one receiver input internally at the old placement.
- Connect the moved receiver to the other input through the fabric.
- Retain a routed output from the original receiver.
- Exercise the ordinary, multiplexer, carry and register variants.
- Leave the independent input disconnected in the closed controls.
- Disable preemption to isolate physical input reachability.

Checks

- Complete the triggering route and incident connections in the open cases.
- Preserve the stationary placements and completed sibling branch.
- Require a fabric connection that ends at the moved receiver's Tile.
- Report the disconnected input to the enclosing destination move.
- Require hard failure on an exhausted top-level closed source move.
- Check that the closed input remains incomplete on its live binding.
- Audit Crossbar and pin leases after the move.
- Require zero expansions from the retired independent input proof.

History

- Closed destination probes now call the enclosing-return entry point.
- Closed source variants continue to exercise the stage-ending failure.
