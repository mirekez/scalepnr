# fpga.source_candidate_inputs

Exercise Moving Trunks when the best-angle output placement has a disconnected
control input. The placement succeeds only after all inputs route in the same
call.

## Fixture

Place a register, a control driver, and an output sink on the numeric grid.
At (2,0), provide many valid Takeoff exits and a disconnected control ingress.
Provide a complete output and control route at the off-angle (1,1) backup.
Register the existing control tree and keep the two peer cells fixed.

## Execution

Route the register output with `moveUnfinishedTrunk()`.
Let the first candidate route its output and attempt its control input.
After the input rejects that placement, try the backup.

## Checks

Require a move to the backup and prove the first placement was tried before it.
Check complete output and control bindings and stable positions for fixed peers.
Audit live lease ownership across the fixture.
Check that the removed private input-proof search was never called.

## History

The fallback geometry was offset to preserve the intended order once
backward ingress began ranking physical hop direction and length.
