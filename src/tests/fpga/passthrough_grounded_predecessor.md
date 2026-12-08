# Packing a grounded dedicated input

`fpga.passthrough_grounded_predecessor` checks a MUXF7 whose I0 input
must be driven by the linked LUT predecessor in the same Tile.

## Fixture

- One abstract Tile contains the MUXF7 and two adjacent LUT slots.
- The LUT in the first slot drives I1 through a dedicated element link.
- I0 follows logical ground. Its linked LUT slot is available.
- The linked LUT's input maps to LOCAL121 in the routing Crossbar.
- Ground reaches LOCAL121 from root LOCAL79 through LOCAL77.

## What it checks

1. Lease LOCAL77 to block the physical predecessor's Grounding path.
2. Try to pack the MUXF7 at the slot whose I0 requires that predecessor.
3. Require placement to reject the slot while the branch is blocked.
4. Release LOCAL77 and retry the same slot.
5. Require placement to accept the slot and endpoint preparation to place the helper.

The MUX input has no fabric LOCAL of its own. Checking the MUX alone
misses the live Crossbar occupancy that determines whether the generated
predecessor can connect to a constant root.

## History

The third admission of the real 50k design packed a MUX with a free LUT
predecessor slot whose LOCAL path was blocked. Const routing received an
unplaced helper and failed. The numeric replay catches that placement
before endpoint preparation creates the helper.
