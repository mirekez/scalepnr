# fanout_retained_wide

Replay a retained Fanout branch with a gap in its physical route.
Run with `ctest -R '^fpga\.fanout_retained_wide$'`.
Use the captured free frontier from `(45,197)` to `(57,51)`.
The retained sink terminates through two JOINTs.

## Fixture

- Install the captured Tile arcs, existing route fragments and live leases.
- Keep one registered owner for each retained path resource.
- Assign SRC IDs from the captured jumps and keep lane IDs distinct per Tile.
- Use the same SRC IDs for the free frontier and the retained fragments.
- Keep DST, LOCAL and JOINT identities from the capture.

## Checks

- Repair the binding within the default 262,144-state allowance.
- Keep the original physical endpoints and validate the completed route.
- Confirm that no gaps remain in the binding.
- Require at most two entrances into any Tile on the repaired path.
- Audit ownership after repair and after releasing the repaired binding.

The snapshot contains real displacements that can differ from the old
numeric SRC offsets. Wide replay maps those displacements into the current
angle range so the search follows the captured geometry.

## History

With Tile visit limits, the old Takeoff consumed all 262,144 labels before any other exit could run.
