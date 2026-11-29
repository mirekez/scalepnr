# gap_source_completion_policy

Check terminal completion of a recorded GAP using exact retained boundaries.
Use two straight numeric corridors of lengths seventy-two and ninety-six.
Each requester has a connected prefix and a private retained input LOCAL.
The GAP begins at the prefix's last DST.

## Fixture

- A foreign completed route occupies the primary terminal DST.
- A secondary terminal DST can drive the same input LOCAL.
- The positive control connects the corridor to this free DST.
- The negative control exposes it only from an unrelated branch.
- Both controls have the same endpoints and foreign owner.

## Checks

- Cancellation leaves the recorded routes and leases intact.
- Profiling calls the original stateful cancellation callback once.
- The positive control preserves Takeoff and completes the whole path.
- The negative control retains its GAP and every lease.
- The foreign terminal owner is preserved in both controls.
- The statistics suite counts two exact GAP successes.
- Every successful path starts with the original driver Takeoff.
- No Repair call starts at the driver LOCAL.
- Audit every occupied node against its live route owner.

## History

2026-11-29 — changed the terminal controls to exercise exact GAP search.
