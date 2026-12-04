# moving_complete_input

Verify reuse of a completed sibling at the same physical input during Moving.
Reject reuse when a different input has no legal terminal ingress.

## Fixture

Two completed sibling bindings share a source and one physical input.
A third binding has a private cut branch with a retained GAP.
Run same-input and different-input controls in Moving, Moving Trunks, and recursive inputs.
The wrong-input control grounds both siblings at LOCAL41 while the cut targets LOCAL40.
The source-side output reference is the shared LOCAL154 at (50, 8).

## Checks

Attach the same-input binding with zero GAP calls or deferred work.
Keep both completed siblings on their original physical paths.
Never start a source search or a two-ended search.
Reject the wrong input with zero search expansions in every Moving context.
Moving Trunks may make one exact GAP call to check terminal ingress.
Keep only the rejected branch's shared output reference after that call fails.
Release the private DST3619 and LOCAL40 while preserving the siblings' LOCAL41.
Queue exactly the rejected Fanout binding, including its source, sink and ports.
Keep the full cut binding and an empty restart queue in the other Moving contexts.
Audit physical leases and binding registrations after each call.

## History

Extended the complete-input regression to cover Moving Trunks branch-only recovery.
The same-input control still attaches directly to its completed sibling.
