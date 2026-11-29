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
- The original output load stays at its fixed placement.
- The closed output releases its saved route and Grounding lease.
- Its driver, sink and ports identify exactly one ordinary pending trunk.
- Moving returns success with the triggering input complete.

## Failure signal

An empty route without a pending task would lose the output connection.
The final audit checks all physical leases and registered owners.

## History

Added ordinary trunk handoff checks for an unreachable relocated output.
