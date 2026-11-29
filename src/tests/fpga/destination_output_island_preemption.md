# destination_output_island_preemption

## Purpose
Check that destination Moving repairs a published output after its driver moves.
The output bridge needs a JOINT leased by an unrelated transit route.

## Fixture

The moved sink and its generated output endpoint share a placement cluster.
An existing source tree can branch to the selected replacement Tile.
The moved driver had a real route to a fixed load before its relocation.
The captured downstream component uses synthetic numeric nodes.

## Checks

- The move connects its triggering input at the new location.
- The generated output endpoint moves with its driver.
- The original output load remains at its fixed placement.
- The output claims the JOINT and the displaced route finishes via a free SRC to its retained DST.
- The output never becomes a task for a later pass.
- The final audit checks all physical leases and registered owners.

## Failure signal

A successful move with an incomplete output would conceal the broken binding.
An open case must keep the current route while any additional repair runs.

## History

Moved the old output follow-up checks into the relocation call’s result.
