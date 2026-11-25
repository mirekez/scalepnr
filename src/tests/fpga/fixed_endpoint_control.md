# fixed_endpoint_control

Verify routing with two fixed endpoints when the requester needs occupied transit.
Check that the original binding either completes in place or has an explicit stage failure.

## Fixture

- Route the incumbent and an independent stable sibling before adding the requester.
- Use a real occupied JOINT on the incumbent's transit.
- Allow the ordinary Fanouts time budget.
- Hold the original source and both original sinks fixed.
- Hold the requesting driver and receiver fixed.
- Use the same abstract node maps across the fixture variants.

## Checks

- Complete the requesting connection through Basic Grounding.
- Keep the stable sibling route complete.
- Keep the displaced binding registered.
- Repair the displaced branch via its private bypass.
- Return without deferred repair work.
- Keep all original cell coordinates.
- Keep both requester endpoints at their fixed placements.
- Verify pin and CB leases agree with the live routes.
- Accept the stage handoff based on ownership and completion.

## History

Updated the fixture's stage checks for immediate post-cut repair.
Run `ctest --test-dir build-release -R '^fpga.fixed_endpoint_control$'`.
