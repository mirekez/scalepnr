# moving_movable_gap

Check that a movable sink with a retained gap can route in place.

Fixture

- Start with a complete route and cut its transit approach.
- Retain the Takeoff and the sink's previously routed fragment.
- Place another complete connection through the requested Grounding DST.
- Keep the detached terminal on a different DST.
- Give the foreign connection a private repair bypass.
- Exercise both an explicit Moving focus and an unfocused dispatch.

Checks

- Try a free Grounding entry before requesting preemption.
- Complete the route without relocating the movable sink.
- Leave the original movable flag and source placement intact.
- Reject the occupied path when preemption is disabled.
- Preserve a protected foreign connection.
- Repair the cut victim immediately through its free bypass.
- Keep the victim’s original Takeoff, exact sink and terminal lease.
- Verify the same eligibility from direct and batch dispatch.
- Keep unrelated nodes in the approach free.
- Audit all retained leases and their owners.
- Clear both routes and verify no leases remain.

History

- Assert immediate exact Repair when the victim’s retained GAP still has a bypass.
