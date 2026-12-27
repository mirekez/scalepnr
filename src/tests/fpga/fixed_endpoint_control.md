# fixed_endpoint_control

Verify routing with two fixed endpoints when the requester needs occupied transit.
Check that the original binding either completes in place or has an explicit stage failure.

## Fixture

- Route the incumbent and an independent stable sibling before adding the requester.
- Use a real occupied JOINT on the incumbent's transit.
- Allow the ordinary Fanouts time budget.
- Hold the original source and both original sinks fixed.
- Hold the requesting driver and receiver fixed.

## Checks

- Complete the requesting connection through Basic Landing.
- Keep the stable sibling route complete.
- Keep the displaced binding registered.
- Prove a replacement through JOINT_34 before transferring JOINT_33.
- Return with every binding complete.
- Keep all original cell coordinates.
- Keep both requester endpoints at their fixed placements.
- Verify pin and CB leases agree with the live routes.

## History

Both paths to DST_20 now use a JOINT. The shorter path occupies JOINT_33
before the requester arrives, so the test exercises actual preemption.

Run `ctest --test-dir build-release -R '^fpga.fixed_endpoint_control$'`.
