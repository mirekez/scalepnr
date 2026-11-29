# moving_wire_first_takeoff_protected

Exercise wire repair after Grounding displaces a transit binding.
The competing driver owns a real protected Takeoff on a separate net.

## Fixture

- Start with a registered route, a sibling and a foreign transit owner.
- Route a requester that intersects the incumbent path.
- Make the receiver movable while protecting the conflicting Takeoff.
- Give the victim a single alternate approach through that Takeoff.
- Use numeric nodes and explicit source and sink port maps.
- Keep any fixed pin on its original Tile and CB.

## Checks

- Complete and keep the requesting route.
- Release the exhausted trunk and its same-net sibling.
- Leave the failed trunk's Takeoff, transit, and Grounding free and rebuild the independent sibling in Basic.
- Require explicit failure from Moving Trunks when the retry cannot route.
- Keep the originally placed endpoints at their coordinates.
- Ensure Moving does not retain a placement focus.
- Keep the protected foreign route complete and its route history identical.
- Confirm route entries and owner indexes stay consistent.
- Audit every occupied CB node in the fixture.

## History

Updated the fixture for whole-tree restart and Basic's continuation after a soft failure.
Run `ctest --test-dir build-release -R '^fpga.moving_wire_first_takeoff_protected$'`.
