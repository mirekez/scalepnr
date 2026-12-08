# fixed_endpoint_blocked

Verify routing with two fixed endpoints when the requester needs occupied transit.
Check that a fixed incumbent keeps its route when it has no free replacement.

## Fixture

- Route the incumbent and a stable sibling on the same net before adding the requester.
- Use a real occupied JOINT on the incumbent's transit.
- Remove the alternative route from the original owner’s last live DST.
- Hold the original source and both original sinks fixed.
- Hold the requesting driver and receiver fixed.
- Use the same abstract node maps across the fixture variants.

## Checks

- Refuse the requesting Grounding when replacement proof fails.
- Preserve the stable sibling and all resources it already holds.
- Keep the incumbent’s Takeoff, transit and Grounding leases.
- Keep the requester incomplete because the occupied route cannot be taken.
- Check the recorded hard Moving Trunks failure after dispatch restores stage flags.
- Keep all original cell coordinates.
- Keep both requester endpoints at their fixed placements.
- Verify pin and CB leases agree with the live routes.
- Verify the router records no successful preemption.

## History

Updated to enforce replacement proof before preemption.
Run `ctest --test-dir build-release -R '^fpga.fixed_endpoint_blocked$'`.
