# moving_test

Exercise placement and routing decisions in Moving, including diagnostic replay.

Forward Landing controls

- Start at a retained branch or a mapped output and find the moved input.
- Use separate cases for packable, blocked and nonpacking arrivals.
- Keep the source and generated endpoint at their original positions.
- Keep a protected alternative Reset arrival occupied by its own route.
- Give the Reset and triggering input overlapping Landing resources.
- Return the failed Reset connection to the enclosing destination move.

Replay checks

- Retain the source tree and replay candidate reports when the move fails.
- Preserve the protected Reset owner and route identifiers in its report.
- Render each distinct candidate once when several STEP passes visit it.
- Validate the candidate images and compare live Crossbar and pin leases.
- Check that successful moves retain their decisions without failure replay.
- Distinguish observer notification from copying diagnostic Crossbar state.

Other coverage

- Check the last Fanout backtrack at level 15 and a fresh search from the shorter branch.
- Exercise retained branches and placed endpoints through the Moving entry points.

History

- The blocked Reset replay now exercises failure returned to an enclosing move.
