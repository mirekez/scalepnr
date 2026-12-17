# fpga.source_input_preflight_open

Moving Trunks keeps the angle-preferred placement when both inputs can route.
This is the open control case for `fpga.source_input_preflight`.

## Fixture

Place the register at (7,2), with the two drivers at (5,1) and (6,1).
Expose a preferred Takeoff at (2,0) and a backup at (1,1).
Both candidates have routes to the output sink.
Give the first candidate an additional data ingress connected to its driver.
Retain the existing control tree and check its ownership before the move.

## Execution

Call `moveUnfinishedTrunk()` with the same settings as the blocked case.
The first placement routes the output and then both inputs in the same call.

## Checks

Require completion at the preferred placement.
Check the preferred placement was recorded in the tried-placement order.
Require complete output, control, and data bindings.
Audit all occupied resources against registered owners after the move.
Check that Moving Trunks did not run a speculative input proof.

## History

The backup was offset so the preferred slot wins by angle under the
physical backward ingress ordering used in Moving Trunks.
