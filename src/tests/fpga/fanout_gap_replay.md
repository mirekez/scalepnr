# fanout_gap_replay

Reproduce a captured trapped GAP and verify repair through an exact LOCAL relay.

## Fixture

- Recreate the cut binding, its sibling routes and real foreign owners.
- The two GAPs have explicit numeric DST boundaries.
- The captured frontier has no route from the cut start to the island.
- An imported witness from the driver reaches the sink by a different route.
- Add a separate pair of exact bypasses for the positive controls.

## Checks

- Audit both boundaries and the rejected landing while expanding only the starting DST.
- Managed failure releases the physical source tree without changing other signals.
- A missing arc or packed reservation blocks the intermediate LOCAL bypass.
- The free LOCAL is leased as wire and both retained GAPs close.
- Cut the relay again and require the same exact repair to work.
- Finally unroute the repaired binding and verify the LOCAL lease is released.

## Run

`ctest --test-dir build -R '^fpga.fanout_gap_replay$' --output-on-failure`

## History

Kept the captured failure and moved the positive bypass to its recorded GAPs.

Connectivity and names are vendor-agnostic.
