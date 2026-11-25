# moving_source_exit_dst_protected

## Purpose

Check that a protected route keeps its transit DST during destination Moving.
The requesting sink has one packable destination served by the blocked exit.
Continuing the request would require cutting the binding that owns (5, 0).

## Fixture

The registered owner uses the contested DST on its way to a different sink.
Its driver and sink are fixed at their original locations.
The test isolates the occupied DST from the other side of the jump.
Each busy node belongs to a real installed route.

## Checks

- The occupancy and eligibility checks identify the protected binding.
- The move returns failure without registering a preemption.
- The owner's route remains complete and the requesting sink stays in place.
- The scheduler has no pending victim repair.
- The final audit checks physical leases against registered ownership.

## Failure signal

An unexpected success means Moving accepted a location that requires protected
transit. A cut counter or incomplete owner route means the eligibility check
allowed a protected binding to be damaged.

## History

Extended the existing source-exit fixture when cut repairs became blocking.
