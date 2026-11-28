# moving_fixed_destination

Check that Moving repairs a fixed sink's retained gap in place.

Fixture

- Install a routed Takeoff, transit chain, and Grounding.
- Cut a transit Tile and retain the sink-side route fragment.
- Run a Fanout attempt with an expired deadline before Moving starts.
- Vary whether a foreign transit owns the required DST in the sink CB.
- Provide the victim a private repair bypass around the sink CB.
Use distinct DSTs for the detached terminal and the contested entry.

Checks

- Preserve the source and fixed sink locations.
- Complete the retained connection when a free path exists.
- Try a free alternate before cutting a foreign transit.
- Keep protected and preemption-disabled controls blocked.
- Verify a cut victim finishes on its bypass in the same call.
- Preserve the victim's Takeoff across the cut.
- Exercise direct wire routing and Moving batch dispatch.
- On failure retain the source-connected prefix.
- Reject any attempt to cut an occupied upstream SRC.
- Audit live leases and binding registration on every Tile.
- Unroute both connections and check their leases clear.

History

- Added a victim bypass and replaced deferred repair expectations.
- Fixed-sink repair uses wire routing. Destination relocation searches for a new sink.
