# fanout_shared_input_repair_blocked

Verify exhausted Repair in Fanouts retains the cut route's connected prefix
and leaves the stable branch intact.

## Fixture

- Route the original trunk and a stable sibling before adding a requester.
- Place the later sibling at the same physical input as the original sink.
- Force the requesting Fanout through occupied transit.
- Remove the displaced trunk's only repair bypass.
- Use fixed endpoints and synthetic Crossbar node names.
- Run through Fanouts and Moving destinations.

## Checks

- Complete the requesting Fanout through the transit.
- Retry the displaced connection in Fanouts and defer it when it cannot complete.
- Require Moving destinations to report the already queued sibling when no candidate can host it.
- Check that the stable branch keeps its original physical route.
- Keep both blocked endpoints unfinished and retain the owner's first two fragments.
- Release the displaced Grounding DST and LOCAL.
- Verify no binding claims the released input and no restart remains queued.
- Maintain the fixed placements.
- Audit live routes, registered owners and physical leases.

## History

Updated the blocked control for suffix-only release and the resulting Moving queue order.
Run `ctest --test-dir build-release -R '^fpga.fanout_shared_input_repair_blocked$'`.
