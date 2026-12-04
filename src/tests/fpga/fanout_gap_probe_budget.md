# fanout_gap_probe_budget

Close an exact GAP while preserving the work bound of the wide fixture.

## Fixture

- Use the retained route and cut in the narrow GAP budget test.
- Load 2,000 different resolved exits from the starting DST.
- Each additional landing has a dead-end LOCAL with no exit.
- A separate SRC from the same DST reaches the retained island.
- Another signal holds the old cut SRC and the old landing.

## Checks

- Check that immediate cancellation preserves the raw cut.
- Check the sink SRC and its JUMP after one state, then retry with zero hops.
- Close the bypass and check cancellation after 2,500 polls.
- Restore the bypass and give Repair time for the wide frontier.
- The requested path crosses the one-hop bypass to the retained DST.
- Keep the other signal and the original sink pin lease intact.
- Audit each Tile before and after the bounded attempt.

## Run

`ctest --test-dir build -R '^fpga.fanout_gap_probe_budget$' --output-on-failure`

## History

Updated the bypass to exercise the wide GAP frontier directly.
Connectivity and names are vendor-agnostic.
