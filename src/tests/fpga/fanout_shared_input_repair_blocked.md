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
- Keep its original victim registered as unfinished.
- Stop Moving destinations explicitly when the victim lacks a legal route.
- Keep the independent stable branch complete.
- Do not claim that the later sibling has a route.
- Retain the leased input LOCAL in the original sink suffix.
- Check the original owner is still the only binding that claims it.
- Maintain the fixed placements.
- Audit live routes, registered owners and physical leases.

## History

The blocked control checks the retained Grounding Tile after an internal cut.
Run `ctest --test-dir build-release -R '^fpga.fanout_shared_input_repair_blocked$'`.
