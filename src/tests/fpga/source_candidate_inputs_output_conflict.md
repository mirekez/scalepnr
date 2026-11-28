# fpga.source_candidate_inputs_output_conflict

Exercise Moving Trunks when the preferred Takeoff consumes a resource needed
by the control input. The backup routes both connections.

## Fixture

Give the old register a fixed control driver and an output sink.
At the preferred (2,0) slot, the first valid output exit also lies on the
control path. Keep other output exits to exercise the failed placement case.
At the off-angle (1,1) backup, provide independent routes for both nets.
Register the existing control tree so its leases have real owners.

## Execution

Call `moveUnfinishedTrunk()` for the output.
The first Takeoff secures its route before Moving Trunks routes the input.
The control conflict rejects that placement and the call tries the backup.

## Checks

Require a complete move at the backup and verify the first slot was tried.
Require complete control and output bindings and fixed peer placements.
Audit occupied resources against binding ownership.
Check that the removed private input-proof search was never called.

## History

The backup was offset so the preferred placement wins the physical angle
comparison instead of depending on numeric ingress IDs.
