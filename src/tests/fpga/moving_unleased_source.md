# moving_unleased_source

Check that a source LOCAL can be a reference while its Takeoff is shared.

Fixture

- Route a sibling and then cut its transit Tile.
- Retain the Takeoff and the disconnected sink-side fragment.
- Leave the source LOCAL available as a reference without a pin lease.
- Use the retained Takeoff to reach a second sink.
- Exercise separate logical aliases and both index configurations.

Checks

- Require the second sink to move and complete through the retained Takeoff.
- Keep the source LOCAL unleased after the move.
- Preserve the original interrupted sibling fragments.
- Remove the completed route first in one control.
- In that control keep the sibling's SRC and leave its unrouted DST free.
- Remove the interrupted route first in the other control.
- In that control preserve the completed route's incoming DST.
- Verify both removal orders keep the Takeoff SRC until the last user goes away.
- Audit registrations, missing leases, and foreign owners on all Tiles.
- Verify final cleanup releases every route-owned resource.

History

- Matched the landing checks to the actual surviving binding.
