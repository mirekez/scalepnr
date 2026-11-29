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

- Complete and preserve the requesting net's trunk and Fanout.
- Release the original trunk and stable sibling with their Grounding leases.
- Keep the released route bindings registered with empty wires.
- Carry the fresh trunk and both dependent Fanouts to Moving destinations.
- Try restoring the replacement trunk backward from Grounding before either Fanout.
- Report terminal failure because the replacement trunk is physically blocked.
- Audit live routing, registrations, and physical leases after the failure.

## History
The blocked control originally checked a retained Grounding lease after a cut.
With whole-net release, the Fanout barrier must find the queued replacement
trunk and send its siblings to Moving with it.
The released trunk now reports failure after its backward search is exhausted.
Run `ctest --test-dir build-release -R '^fpga.fanout_shared_input_repair_blocked$'`.
