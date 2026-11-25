# moving_input_peer_scope

Verify Source Moving protects other required inputs during recursive routing.
A separate control exercises eligible foreign transit and immediate repair.

## Fixture

- Two drivers approach the same terminal DST using different SRCs.
- In the peer cases both inputs belong to the same receiver.
- Try both orders of the peer input tasks.
- In the foreign case the incumbent grounds at a separate cell.
- Only the foreign case provides an owner-only bypass.
- Seed a pre-existing protected source key for the foreign case.

## Checks

- Reject the impossible peer placement without cutting either input.
- Keep the existing peer route complete.
- Compare its live fragments with their original physical nodes.
- Finish before the peer-case deadline.
- Release the contested Grounding DST for the requested input in the foreign case.
- Repair the foreign binding through its private bypass.
- Finish both routes before the call returns.
- Leave the outer protection key in place.
- Audit registered route owners and leases.

## History

The foreign case now verifies blocking repair through an independent SRC.
Run `ctest --test-dir build-release -R '^fpga.moving_input_peer_scope$'`.
