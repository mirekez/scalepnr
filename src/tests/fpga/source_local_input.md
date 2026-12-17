# source_local_input

Verify Moving Trunks can complete a moved register's CE through a long resolved LOCAL chain.

## Fixture

- Place the original register at `(45,38)` and hold its downstream sink fixed.
- Put a packable register slot at `(25,5)`.
- Reproduce the captured Q and CE paths with numeric nodes.
- Keep the CE path’s resolved LOCAL links and its typed terminal chain.
- Provide an auxiliary D continuation inside the fixed endpoint direction bounds.
- Remove one required CE relay in the disconnected control.
- Disable preemption so the positive case requires three disjoint paths.

## Checks

- Install the three reference paths and audit their live leases.
- Verify the output search reaches the candidate's exact Takeoff.
- Check that a placement preview leaves the original packing unchanged.
- Run Moving Trunks and require the register to move to slot 4.
- Require Q, CE and D to be routed and leave fixed peers in place.
- Require no unrelated preemption and audit route ownership.
- In the disconnected control, require rejection before the move and unchanged input reservations.

## History

- Captured a long resolved LOCAL Landing after a register move.
- Moved the unrelated D relay from x16 to x20 to respect the fixed endpoint bound.
- Check that the missing CE relay prevents committing the candidate.
