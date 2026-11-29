# fanout_shared_input_repair_blocked

Verify a Fanout waits for a replacement trunk after an exhausted Repair
releases its logical net during Fanouts.

## Fixture

- Route the original trunk and a stable sibling before adding a requester.
- Place the later sibling at the same physical input as the original sink.
- Force the requesting Fanout through occupied transit.
- Remove the displaced trunk's only repair bypass.
- Use fixed endpoints and synthetic Crossbar node names.
- Run through Fanouts and Moving destinations.

## Checks

- Complete the requesting Fanout through the transit.
- Restart the displaced net in Fanouts and keep the blocked owner unfinished.
- Require Moving destinations to report the original owner when no candidate can host it.
- Rebuild the stable branch, which has an independent exit.
- Do not claim that the later sibling has a route.
- Release the displaced Grounding DST and LOCAL.
- Verify no binding claims the released input and no restart remains queued.
- Maintain the fixed placements.
- Audit live routes, registered owners and physical leases.

## History

Updated the blocked control to check the reported owner after Fanouts defers it to Moving destinations.
Run `ctest --test-dir build-release -R '^fpga.fanout_shared_input_repair_blocked$'`.
