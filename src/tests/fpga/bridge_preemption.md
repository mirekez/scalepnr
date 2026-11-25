# bridge_preemption

Exercise preemption admission and whole-Tile lease release.

Fixture

- A requester proposes a full path through a busy JOINT.
- The existing victim owns a Takeoff and a complete route to its sink.
- The proposed terminal uses a DST, two JOINTs, and a pin LOCAL.
- An independent owner can share one terminal JOINT with the victim.
- All live owners have registered route bindings.

Checks

- Try each unrelated blocker on the proposed route.
- Reject an infeasible replacement before invoking the cut.
- Preserve the original routes and every unrelated lease.
- Keep a shared JOINT busy while its independent owner remains.
- Verify the cut preview includes the DST in the removed Tile.
- Keep the preceding Tile's Takeoff and its outgoing SRC.
- Record the landing as unrouted when the corresponding DST is freed.
- Lease the replacement's terminal pin along with its CB LOCAL.
- Confirm the old transit SRC and its owner disappear after the cut.
- Confirm the replacement does not restore the removed tail.
- Exercise the same cut routine used by production routing.

History

- Aligned the expected release footprint with whole-Tile unrouting.
