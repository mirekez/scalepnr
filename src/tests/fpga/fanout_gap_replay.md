# fanout_gap_replay

Reproduce a captured trapped GAP and verify repair through an exact LOCAL relay.

## Fixture

- Recreate the cut binding, its sibling routes and real foreign owners.
- The two raw GAPs have explicit numeric DST boundaries.
- The captured frontier has no route from the cut start to the island.
- An imported witness from the driver reaches the sink by a different route.
- Add a separate pair of exact bypasses for the positive controls.

## Checks

- Audit both boundaries, the arrival at `(22,28)`, and its three blocked targets.
- Expand the starting DST and that one free arrival within eight Tiles of the sink-side boundary.
- Confirm that neither state reaches the retained island.
- Check the normalized DST-to-SRC GAP and both retained physical jumps.
- Require a failed retry to leave normalized routes and ownership intact.
- Managed failure keeps the trunk and sibling routes and queues only the cut binding.
- A missing arc or packed reservation blocks the intermediate LOCAL bypass.
- The free LOCAL is leased as wire and both retained GAPs close.
- Cut the relay again and require the same exact repair to work.
- Finally unroute the repaired binding and verify the LOCAL lease is released.

## Run

`ctest --test-dir build -R '^fpga.fanout_gap_replay$' --output-on-failure`

## History

December 2026. Kept the captured replay and added checks for the normalized driver DST and sink SRC.
Updated the captured frontier for the eight-Tile FullSearch range.
