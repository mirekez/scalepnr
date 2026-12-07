# source_candidate_input_depth

Verify that a short output relocation can finish a longer incident input.

Fixture

- Give the moving register a single-JUMP route to its fixed output sink.
- Install a completed control route to a fixed sibling.
- Register the sibling’s route as the owner of its eight retained landings.
- Branch the only legal CE continuation from the retained `(0,1)/DST716`.
- Give that continuation twelve physical jumps to `(1,0)/DST1811`.
- Connect the final DST to the candidate register's CE LOCAL63.
- Keep the continuation within the anchor's five-Tile overshoot allowance.
- Disable the separate direct driver exit to force the retained branch.

Checks

- Run a backward input proof with a ten-hop limit and require failure.
- Run the same proof with a larger limit and require the retained anchor.
- Move the trunk using the normal Moving entry point.
- Require the register to occupy `(1,0)` on return.
- Require both the Q binding and all CE bindings to be complete.
- Preserve the control driver and output sink placements.
- Audit the registered leases and routes.

History

- Isolated the different path lengths behind a larger failed register move.
- Kept the twelve-JUMP path within the fixed Grounding direction bounds.
