# moving_wire_first_takeoff_protected

Exercise wire repair after Grounding displaces a transit binding.
The competing driver and unrelated branches use explicit routed owners.

## Fixture

- Start with a registered route, a sibling and a foreign transit owner.
- Route a requester that intersects the incumbent path.
- Make the receiver movable while protecting the conflicting Takeoff.
- Give an eligible transit owner a separate bypass.
- Use numeric nodes and explicit source and sink port maps.
- Keep any fixed pin on its original Tile and CB.

## Checks

- Complete the requesting route and keep the stable sibling complete.
- Verify the real transit owner is repaired.
- Keep the protected Takeoff unchanged.
- Require explicit stage failure for the protected case.
- Keep the originally placed endpoints at their coordinates.
- Ensure Moving does not retain a placement focus.
- Verify there are no deferred repairs for a successful run.
- Confirm route entries and owner indexes stay consistent.
- Audit every occupied CB node in the fixture.

## History

Updated the fixture for blocking repair and the current stage handoff.
Run `ctest --test-dir build-release -R '^fpga.moving_wire_first_takeoff_protected$'`.
