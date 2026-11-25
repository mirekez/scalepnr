# moving_source_exit_blocked

Exercise source-exit selection during Destination Moving.

Fixture

- Fill the old branch resource and leave the source without a second exit.
- Install the sibling as a complete route before cutting its transit Tile.
- Keep the sibling's Takeoff and the downstream sink fragment.
- Free the incoming DST of the unrouted Tile.
- Give the new sink a separate physical binding.
- Use abstract numeric CB connectivity.

Checks

- Run Destination Moving through its production entry point.
- Reject the move and keep the old sink placement.
- Keep the interrupted sibling's Takeoff SRC leased.
- Keep all of the sibling route fragments and landing flags consistent.
- Remove the new binding if the movement succeeds.
- Verify removal does not lease the sibling's unrouted DST.
- Audit physical owners and authoritative route registrations.
- Clear fixture routes and audit the cleanup.
- Compare results with the corresponding branch or source-exit control.

History

- Aligned the ownership regression with whole-Tile unrouting.
