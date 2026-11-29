# destination_output_island

## Purpose

Check destination Moving when a relocated driver cannot repair its output.

## Fixture

The moved sink and its generated output endpoint share a placement cluster.
A branch from the existing source tree reaches the selected replacement Tile.
The moved driver had a registered route to the load before relocation.
The captured output Takeoff enters a closed component short of its load.

## Checks

- The trigger reaches its input after the cluster moves.
- The generated output endpoint stays with its driver at the new placement.
- The output load stays at its old placement after all sink candidates fail.
- The closed output releases its saved route and Grounding lease.
- The hard failure identifies the unresolved output and its sink search.
- The triggering input remains complete and no output restart is queued.

## Failure signal

Returning success would leave an incident output disconnected after Moving.
The final audit checks all physical leases and registered owners.

## History

Updated for synchronous output Repair followed by sink Moving.
