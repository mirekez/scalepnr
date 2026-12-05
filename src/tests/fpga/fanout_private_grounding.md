# fanout_private_grounding

Close exact GAPs while preserving private Grounding and same-source replicas.

## Fixture

- A captured path has two GAPs and a mapped input LOCAL111.
- The retained variant owns a two-JOINT Grounding on DST3848.
- A second variant keeps the input LOCAL with a missing terminal approach.
- Replicas include a sibling and an alias of the same physical driver.
- The foreign-owner control carries a separate signal at the input.

## Checks

- Read-only probes check the captured alternate source path.
- Cancellation keeps the original state. Failure releases the obsolete DST and keeps the retained jump and input leases.
- A new exact bypass reconnects the retained tail or a free terminal DST.
- The two existing JOINT leases survive when Grounding was retained.
- The physical alias and sibling replicas acquire the repaired GAP.
- The foreign-owner control remains protected and lease audits pass.

## Run

`ctest --test-dir build -R '^fpga.fanout_private_grounding$' --output-on-failure`

## History

Added checks for SRC boundary normalization before both recorded GAP closures.

Connectivity and names are vendor-agnostic.
