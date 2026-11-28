# moving_preemption_cycle_free

Reproduce the route dependency shared by four connections on three drivers.
Provide a free route at the original sink and a reachable replacement site.

## Fixture

- Install the full path of the requesting net before making a transit cut.
- Keep its protected Grounding in the next CB after the contested landing.
- Use two sibling branches on one driver and one independent transit owner.
- Use the fixture's independent free feasibility control.
- Register each route's real physical owners.
- Keep the other endpoints stationary.

## Checks

- Release the whole contested transit CB during setup.
- Preserve the requester's retained prefix and destination binding.
- Keep shared ownership valid when registering the competing routes.
- Route at the original sink in the explicit wire-routing control.
- Require Destination Moving to select the new site when asked to relocate.
- Avoid a cycle of cutting completed competitors.
- Require no deferred repairs.
- Check the selected endpoints remain correct.
- Verify occupied nodes have a live registered owner.
- Audit the final route storage and physical leases.

## History

Separated the contested transit CB from the protected Grounding endpoint.
The two entry points now verify their distinct placement policies.
