# destination_output_island_preemption

## Purpose

Destination Moving restores a published output through a JOINT leased by a transit route.

## Fixture

A source tree reaches the replacement Tile for the moved sink and generated endpoint.
The moved driver had a real route to a fixed load before its relocation.
The captured downstream component uses synthetic numeric nodes.

## Checks

- The move connects its triggering input at the new location.
- The generated output endpoint moves with its driver.
- The original output load remains at its fixed placement.
- The output claims the JOINT, and Repair reconnects the displaced transit through its free SRC.
- The two bypasses reach the preserved input LOCAL through different DSTs.
- Both variants finish Repair without a queued task and keep the source's first JUMP.
- The output never becomes a task for a later pass.
- The final audit checks all physical leases and registered owners.

## Failure signal

A successful move with an incomplete output would conceal the broken binding.

## History

Moved the old output follow-up checks into the relocation call’s result.
