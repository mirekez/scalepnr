# moving_recursive_destination_failure

Verify Destination Moving fails on an unresolved nested upstream input.
A completed trigger cannot make the whole placement succeed by itself.

## Fixture

Install a trigger path to a packable alternate receiver.
Attach actual upstream input obligations to that moved receiver.
Give its parent source a legal relocation and make the next input disconnected.
Keep unrelated transit routes complete and owned.
Record specific input names in routing diagnostics.
Use the ordinary Destination Moving entry point.

## Checks

Require rejection of the requesting move when the upstream input fails.
Check the failed upstream input remains unfinished.
Require the backward-trunk rejection and hard stage failure to name the grandchild.
Preserve successful nested placements and the incomplete input obligation.
Require no deferred task for the failed recursive input.
Preserve unrelated owner registrations and leases.
Check the router exits its nested Moving scopes.
Audit every live route after failure.
Reject broad source- or gap-search proofs during Moving.

## History

Align the negative control with blocking recursive routing.
The hard failure identifies the disconnected grandchild and both physical ports.
