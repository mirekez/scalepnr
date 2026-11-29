# fixed_endpoint_blocked

Verify routing with two fixed endpoints when the requester needs occupied transit.
Check that the original binding either completes in place or has an explicit stage failure.

## Fixture

- Route the incumbent and an independent stable sibling before adding the requester.
- Use a real occupied JOINT on the incumbent's transit.
- Remove the original owner's repair bypass.
- Hold the original source and both original sinks fixed.
- Hold the requesting driver and receiver fixed.
- Use the same abstract node maps across the fixture variants.

## Checks

- Complete the requesting connection through Basic Grounding.
- Rebuild the stable sibling as part of the whole-net restart.
- Release the blocked owner’s Takeoff, transit and Grounding leases.
- Keep the blocked binding unfinished after its fresh Basic trace.
- Check the hard failure in Moving Trunks.
- Keep all original cell coordinates.
- Keep both requester endpoints at their fixed placements.
- Verify pin and CB leases agree with the live routes.
- Accept the stage handoff based on ownership and completion.

## History

Updated the fixture to check whole-net restart after Repair exhaustion.
Run `ctest --test-dir build-release -R '^fpga.fixed_endpoint_blocked$'`.
