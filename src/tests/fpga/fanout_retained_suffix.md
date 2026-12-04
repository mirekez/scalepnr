# fanout_retained_suffix

Join an exact retained DST and preserve the existing path beyond it.

## Fixture

- A captured cut traps the remaining prefix before a four-hop suffix.
- A read-only witness can reach the suffix from a different source anchor.
- Separate controls keep repeated Tile visits in the retained fragments.
- One control has a cyclic tail and a different direct driver route.
- The positive case adds a free path from the actual GAP start.

## Checks

- A sealed GAP remains unchanged even when a driver-based witness exists.
- A broken terminal arc removes the independent witness.
- A small limit normalizes the cyclic tail to its retained SRC without connecting it.
- Verify the same suffix jumps and leases before trying a second search budget.
- The positive closes the exact GAP and keeps the intact suffix.
- The full binding accepts a second Tile entrance and rejects a third.
- Verify the connected sibling and foreign owners after the repair.

## Run

`ctest --test-dir build -R '^fpga.fanout_retained_suffix$' --output-on-failure`

## History

Updated the captured suffix check to use a retained anchor and exact landing.
Connectivity and names are vendor-agnostic.
