# partial_preemption

Purpose. Verify that preemption opens a gap without damaging retained routing.

## Fixture

One driver serves 32 sinks through registered routes, with eight sharing a contested transit path.
The other fanouts branch before the contested path.

## Checks

Preemption releases the complete affected CB visit.
An incoming jump can retain its landing identity without owning the DST.
The preceding Tile retains its SRC and complete CB path.
The following Tile retains its Grounding, DST and input pin.
The read-only preview reports the same releases as the cut.
Unaffected fanouts keep their paths and one survivor can own the shared Takeoff landing.
A missing bypass or an exhausted search leaves the GAP at its trimmed boundaries.
After a second cut, retain the driver DST200 and the sink SRC400 with its jump to DST500.
Expose DST506 as a decoy that cannot reach SRC400 on the sink-side Tile.
Restore the bypass through DST220 to SRC400, then repair the other trimmed bindings.
The requesting Grounding holds its leases before the eight repairs run.
All eight cut bindings complete in that call with no deferred victim work.
The resulting routes keep both fixed endpoints.
Ownership and registrations are audited after the cut and after repair.
Distributed LOCAL routing preserves the occupied transit JOINT and its fanouts.

## History

December 2026. Updated the extended-cut checks to keep the driver DST and sink SRC.
