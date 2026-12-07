# moving

Exercise the Moving stage and its route ownership rules.

Fixture

- Build small numeric crossbar meshes with explicit input and output maps.
- Install fixed and movable instances and register each initial route.
- Include interrupted branches, retained gaps, and source-connected trunks.
- Give a transit victim a bypass when the test expects blocking repair.
- Use protected owners and disconnected paths for negative controls.

Checks

- Use the production Source and Destination Moving entry points.
- Require a complete route whenever a move reports success.
- Preserve stationary placements and completed sibling routes.
- Repair cut bindings within the requesting operation.
- Keep the preceding Tile's SRC when its next Tile is unrouted.
- Keep the removed Tile's DST free when a replacement branch is released.
- Verify directional deadend marks survive failed search.
- Check probe limits without depending on saved iterative work.
- Compare the free retained branch and alternate Takeoff cases.
- Read timeout diagnostics from the active routing scope.
- Audit live node ownership and route registration.

History

- Updated aggregate cases for blocking repair and whole-Tile unrouting.
- Check that moving a driver with a deferred Fanout keeps that unattempted sink in the queue.
- Kept the near alternate child inside the fixed trace's overshoot bound.
