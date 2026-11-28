# source_input_branch_preemption_cut_replay

Check that a remote source-connected Fanout branch can use Takeoff
preemption while Moving Trunks reconnects a register's CE input.

## Fixture

- Install a completed control trunk with a live branch at (30,1)/DST1880.
- Leave the register's original input incomplete.
- Give the remote branch an exact Takeoff through SRC1801 to (4,0).
- Another driver uses SRC1801 to pass through that same CB.
- Give the transit owner an independent bypass from its own DST1800.
- Provide the new branch with a free suffix to the mapped CE LOCAL.

## Checks

- Finish the requesting register's output and CE input in the same move.
- Preserve the existing control sibling and all of its fragments.
- Repair the remote transit owner immediately through its bypass.
- Leave no deferred work for that displaced binding.
- Keep the routed endpoints consistent with their actual placements.
- Audit all registered owners and occupancy bits on return.

The fixture also contains a free corridor leading into an unrelated DST.
It verifies that a physically connected branch point is required.

## History

The original replay allowed the remote owner to wait in a queue.
This version supplies a real bypass and requires blocking repair.
