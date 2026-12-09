# moving_wire_first_takeoff_protected

Exercise a Grounding request when its incumbent transit cannot be replaced.
The competing driver owns a real protected Takeoff on a separate net.

## Fixture

- Start with a registered route, a sibling and a foreign transit owner.
- Route a requester that intersects the incumbent path.
- Make the receiver movable while protecting the conflicting Takeoff.
- Give the victim a single alternate approach through that Takeoff.
- Use numeric nodes and explicit source and sink port maps.
- Keep any fixed pin on its original Tile and CB.

## Checks

- Reject the requester when it cannot take the contested Grounding.
- Keep the original trunk complete with its Takeoff, transit and Grounding.
- Verify the original sibling stays complete.
- Check the recorded hard Moving Trunks failure after dispatch restores stage flags.
- Keep the originally placed endpoints at their coordinates.
- Ensure Moving does not retain a placement focus.
- Keep the protected foreign route complete and its route history identical.
- Confirm route entries and owner indexes stay consistent.
- Audit every occupied CB node in the fixture.

## History

Updated to preserve every incumbent when replacement proof fails.
Read the failure stage from the exception after the Moving scope unwinds.
Run `ctest --test-dir build-release -R '^fpga.moving_wire_first_takeoff_protected$'`.
