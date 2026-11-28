# run_budget

Verify the cell counts used to configure Outline and incremental routing.
Run with `ctest -R '^pnr\.run_budget$'`.
The fixture connects 240 registers on a synthetic 20 by 20 routing mesh.
The mesh encodes each one-Tile jump's direction and lane in its numeric ID.

## Run layout

- Connect consecutive registers with the later register as the source.
- Group 239 registers together and retain one independent register.
- Request one cell per run so the large group exercises oversized admission.
- Record the Outline callback and the two completed PnR runs.

## Checks

- Outline sees all registers before chunk admission and runs once.
- Its whole-design iteration limit is 24.
- The first routing run has an iteration limit of 16.
- The second routing run derives its limit of 23 from its 239 cells.
- Require both runs to complete without losing eligible connections.

The four physical directions must remain distinct to the angle selector.
Correct jump IDs keep the exercise focused on incremental run budgeting.

## History

2026-11-26 — encoded the mesh IDs to avoid artificial congestion during Basic routing.
