# fanout_docking_owner

Verify a Fanout branch has a Takeoff even when its free exit mask is empty.
The existing trunk gives the Fanout a live DST in its branch CB.

## Fixture

- Install the trunk through (7,7)/DST3079.
- Put a foreign transit owner on the branch's first SRC162.
- That jump lands on (7,1)/DST162.
- Keep the remainder of the Fanout approach free.
- Give the foreign owner an independent bypass through SRC890.
- Keep the requester and displaced owner at fixed endpoints.

## Checks

- Admit the saturated live branch as a Takeoff candidate.
- Verify the path from the branch to the new sink LOCAL.
- Release the occupied first jump and its landing.
- Keep the existing trunk complete.
- Complete the new Fanout through the exact released Takeoff.
- Restore the displaced binding through SRC890.
- Finish both routes within the requesting call.
- Keep the repair queue empty.
- Audit the final ownership and leases.

## History

Replaced a fixture that required arbitrary transit cuts with an explicit branch Takeoff.
The protected control keeps a real Grounding owner at the contested landing.
