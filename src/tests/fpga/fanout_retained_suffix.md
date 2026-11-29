# fanout_retained_suffix

Check retained Tile visits and the scheduler handoff for a blocked GAP.
Run with `ctest -R '^fpga\.fanout_retained_suffix$'`.
The replay uses numeric Crossbar nodes and their typed physical arcs.

## Tile entrances

- Connect an exact GAP between a retained prefix and a private tail.
- Let the tail revisit the source Tile through different DST and SRC nodes.
- Accept two entrances and confirm the complete six-jump path.
- Reject a third entrance and preserve every retained lease and fragment.
- Audit the completed route and the untouched route after rejection.

## Captured GAP

- Cut the recorded transit of a route with a completed sibling binding.
- Keep the eight foreign-owned exits that block the GAP boundary.
- Check the available driver path in a separate reachability audit.
- Break the retained private Grounding and check the audit rejects it.
- Before scheduler handoff, fail the sealed GAP with live leases intact.
- After handoff, release both source bindings and queue both connections.
- Keep every foreign binding and audit all remaining Tile leases.

The available driver path approaches the private island from a different
Takeoff than the retained prefix. The stage queue owns that new routing work.

History
- Replayed a captured Fanout cut followed by a retained-suffix join.
- Updated for GAP-only Repair and the two-entrance limit.
