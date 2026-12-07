# moving_input_peer_scope

Verify Moving Trunks protects other required inputs during recursive routing.
A separate control exercises preemption with a proved replacement for eligible foreign transit.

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
- Replace the suffix from DST80 through SRC106 to DST92 and preserve Takeoff and Grounding.
- Verify exclusive ownership of the bypass and the requester's DST90 with no queued work.
- Leave the outer protection key in place.
- Audit registered route owners and leases.

## History

Updated the foreign case when the corrected retained driver DST made its bypass reachable.
Run `ctest --test-dir build-release -R '^fpga.moving_input_peer_scope$'`.
