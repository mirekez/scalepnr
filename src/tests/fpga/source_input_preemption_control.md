# source_input_preemption_control

## Purpose

Exercise the control input of a register when it needs a contested routing exit.
Basic routes the same input without moving its destination.

## Fixture

An independent transit owns the destination terminal DST.
The fixed control uses a free SRC landing at that same DST to isolate Grounding.
The requester and transit owner have independent registered bindings.
The test uses the production routing and Moving entry points.

## Checks

- The input and output outcomes match the fixture’s available paths.
- The input completes and the displaced transit has no pending restart.
- GAP Repair backs up to the prior DST and reconnects the original input using SRC1504.
- The lease audit passes before and after the dispatch.
- The ownership audit checks the final physical leases.

## Failure signal

Stopping after the first failed trace can miss a legal input fallback.

## History

The original fixture reproduced competition for the control input.
GAP Repair now reuses the surviving prefix after Grounding claims the cut DST.
