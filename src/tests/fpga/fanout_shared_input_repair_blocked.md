# fanout_shared_input_repair_blocked

Verify a sibling cannot share an input whose original binding cannot be repaired.
The requesting Fanout and a stable branch must stay complete.

## Fixture

- Route the original owner and a stable sibling before adding a requester.
- Place the later sibling at the same physical input.
- Force the requesting Fanout through occupied transit.
- Remove the displaced owner's only repair bypass.
- Use real fixed endpoints and named synthetic nodes.
- Run through Fanouts and Moving destinations.

## Checks

- Complete the requesting Fanout through the transit.
- Restart the displaced net in Fanouts and keep the blocked owner unfinished.
- Stop Moving destinations explicitly when the victim lacks a legal route.
- Rebuild the stable branch, which has an independent exit.
- Do not claim that the later sibling has a route.
- Release the displaced Grounding DST and LOCAL.
- Verify no binding claims the released input and no restart remains queued.
- Maintain the fixed placements.
- Audit live routes, registered owners and physical leases.

## History

Updated the blocked control to verify whole-net restart after Repair exhaustion.
Run `ctest --test-dir build-release -R '^fpga.fanout_shared_input_repair_blocked$'`.
