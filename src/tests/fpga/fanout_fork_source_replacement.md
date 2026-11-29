# fanout_fork_source_replacement

Check lease transfer at a retained Fanout fork.
Replace one released binding while its sibling stays attached.

## Fixture

Install a complete trunk followed by two outgoing branches.
Give the first branch the lease for the fork DST.
Let its sibling share the arrival without claiming the DST.
Cut the first branch past the retained fork.
Remove its disconnected departure from the physical graph.
Provide an independent Takeoff for the released branch.

## Checks

Audit all installed ownership before the cut.
Require the exact GAP to refuse the replacement Takeoff.
Release the damaged binding through ordinary unroute.
Route the vacant binding from its physical output pin.
Verify both logical sinks reach their original pins.
Keep the surviving sibling attached at the fork DST.
Check that the retained fork continues to hold that lease.
Remove the surviving branch and check the lease is released.
Audit all registrations after teardown.

## History

Originally covered the next-fragment DST owner during source replacement.
Updated to perform replacement via ordinary source routing.
