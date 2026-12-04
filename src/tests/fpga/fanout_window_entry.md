# fanout_window_entry

Check that a Fanout repair treats a busy DST as transit even when that
DST lies inside the sink's bounded Grounding window.

## Fixture

- Rebuild the recorded requester route with two retained gaps.
- Verify each arc of the recorded path through the window.
- The hop from (25,10)/SRC3539 to (21,6)/DST3539 is physically free at departure.
- Another route occupies the landing at (21,6)/DST3539.
- The requester needs a further jump to enter its sink CB at (16,6).
- Include variants with the first-jump blocker removed or the owner protected.

## Checks

- Keep both fixed cells in their original locations.
- Preserve the occupied DST and the existing route that owns it.
- Count zero endpoint preemptions and queue only the requester for ordinary Fanouts routing.
- Verify Moving declines standalone GAP Repair and Fanouts retains the connected prefix of the failed requester.
- Audit the fixture before and after the attempt.

A mode with no first-jump blocker isolates the window location as the cause.
The protected control verifies this result also holds with preemption disabled
for the owner. No mode needs to move either cell.

## History

The earlier expectation treated any blocked window entry as Grounding.
This replay now checks that only the sink CB's final entry qualifies.
