# partial_preemption

Purpose. Verify that preemption opens a gap without damaging retained routing.
## Fixture

One driver serves 32 sinks through registered routes.
Eight fanouts share a contested transit path.
The other fanouts branch before the contested path.

## Checks

Preemption releases the complete affected CB visit.
An incoming jump can retain its landing identity without owning the DST.
The preceding Tile retains its SRC and complete CB path.
The following Tile retains its Grounding, DST and input pin.
The read-only preview reports the same releases as the cut.
Unchanged fanouts retain their path and ownership.

A missing bypass or an exhausted budget leaves the gap intact.
After a second cut, DST500 is a decoy beyond the retained boundary at DST220.
Repair uses the new bypass into DST220 and preserves the remaining route.
The requesting Grounding holds its leases before the eight repairs run.
All eight cut bindings complete in that call with no deferred victim work.
The resulting routes keep both fixed endpoints.
Ownership and registrations are audited after the cut and after repair.
Distributed LOCAL routing preserves the occupied transit JOINT and its fanouts.

## History

Added exact-boundary coverage for an extended cut during the routing bring-up.
