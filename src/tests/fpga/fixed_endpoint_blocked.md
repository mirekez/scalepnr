# fixed_endpoint_blocked

Verify routing with two fixed endpoints when the requester needs occupied transit.
Check whole-net release when the fixed incumbent has no remaining route.

## Fixture

- Route the incumbent and a stable sibling on the same net before adding the requester.
- Use a real occupied JOINT on the incumbent's transit.
- Remove the original owner's repair bypass.
- Hold the original source and both original sinks fixed.
- Hold the requesting driver and receiver fixed.
- Use the same abstract node maps across the fixture variants.

## Checks

- Complete the requesting connection through Basic Grounding.
- Empty both the displaced route and its same-net sibling.
- Release both sink Grounding leases and keep the net bindings registered.
- Requeue the blocked trunk and park the sibling as a Fanout.
- Require terminal failure from Moving Trunks after that retry.
- Keep all original cell coordinates.
- Keep both requester endpoints at their fixed placements.
- Verify pin and CB leases agree with the live routes.
- Preserve the new requester throughout that handoff.

## History

Updated the fixture when exhausted Repair began releasing every sink on its net.
Run `ctest --test-dir build-release -R '^fpga.fixed_endpoint_blocked$'`.
