# destination_output_island

## Purpose

Check that destination Moving repairs a published output after its driver moves.
The new output Takeoff enters a closed component short of its load.

## Fixture

The moved sink and its generated output endpoint share a placement cluster.
An existing source tree can branch to the selected replacement Tile.
The moved driver had a real route to a fixed load before its relocation.
The captured downstream component uses synthetic numeric nodes.

## Checks

- The move connects its triggering input at the new location.
- The generated output endpoint moves with its driver.
- The original output load remains at its fixed placement.
- The move reports a hard failure for the output during the same call.
- The output never becomes a task for a later pass.
- The final audit checks all physical leases and registered owners.

## Failure signal

A successful move with an incomplete output would conceal the broken binding.
An open case must keep the current route while any additional repair runs.

## History

Moved the old output follow-up checks into the relocation call’s result.
