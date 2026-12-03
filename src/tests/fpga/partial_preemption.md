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
Unaffected fanouts keep their paths and a survivor can take ownership of the shared Takeoff.

A missing bypass or an exhausted search leaves the GAP at its trimmed boundaries.
After a second cut, disable the path to the retained DST500 and expose DST506 as a decoy.
Restore the bypass through DST220 to DST500, then repair the other trimmed bindings.
The requesting Grounding holds its leases before the eight repairs run.
All eight cut bindings complete in that call with no deferred victim work.
The resulting routes keep both fixed endpoints.
Ownership and registrations are audited after the cut and after repair.
Distributed LOCAL routing preserves the occupied transit JOINT and its fanouts.

## History

Updated the extended-cut checks when Repair began trimming both boundary visits.
