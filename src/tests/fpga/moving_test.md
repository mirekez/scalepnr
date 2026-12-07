# moving_test

Exercise placement and routing decisions in Moving, including diagnostic replay.

Forward Grounding controls

- Start at a retained branch or a mapped output and find the moved input.
- Use separate cases for packable, blocked and nonpacking arrivals.
- Keep the source and generated endpoint at their original positions.
- Keep a protected alternative Reset arrival occupied by its own route.
- Give the Reset and triggering input overlapping Grounding resources.
- Return the failed Reset connection to the enclosing destination move.

Replay checks

- Retain the source tree and replay candidate reports when the move fails.
- Preserve the protected Reset owner and route identifiers in its report.
- Check the original candidate order and bounded replay output.
- Validate the candidate images and compare live Crossbar and pin leases.
- Check that successful moves retain their decisions without failure replay.
- Distinguish observer notification from copying diagnostic Crossbar state.

Other coverage

- Exercise forward traversal, deadlines, ownership metadata and anchor order.
- Exercise retained branches and placed endpoints through the Moving entry points.

History

- The blocked Reset replay now exercises failure returned to an enclosing move.
