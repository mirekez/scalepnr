# Packing a grounded dedicated input

`fpga.passthrough_grounded_predecessor` checks a MUXF7 whose I0 input
must be driven by the linked LUT predecessor in the same Tile.

## Fixture

- An abstract Tile contains the MUXF7 and adjacent LUT slots.
- The LUT in the first slot drives I1 through a dedicated element link.
- I0 follows logical ground. Its linked LUT slot is available.
- The linked LUT's input maps to LOCAL121 in the routing Crossbar.
- Ground reaches LOCAL121 from root LOCAL79 through LOCAL77 in the live-lease case.
- The sparse case has four LUT slots and a quota of two.

## What it checks

- Lease LOCAL77 and require packing to reject the mux whose predecessor is blocked.
- Release LOCAL77 and require packing and endpoint preparation to succeed.
- Fill the sparse quota before packing the mux and require rejection.
- Pack the mux first and reject an unrelated LUT in both preview and actual packing.
- Require preparation to use the counted quota when it places the LUT predecessor.

The mux input has no fabric LOCAL of its own. Its generated predecessor
needs both a legal placement and a path to a local constant root.

## History

Real 50K runs stopped in Const routing after packing a mux that needed a
predecessor with a blocked path or an exhausted sparse quota.
