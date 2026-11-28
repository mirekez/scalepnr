# placing.outline_design.anchored_capacity

Check localized physical Outline capacity spreading with fixed package pins.
The capacity planner publishes targets for packing and later placement stages.
It has the physical tile grid and the fixed locations of the package pins.

## Fixture

Give each tile one register site and give two registers the same preferred tile.
Visit the unrelated register first so that its target fills the tile.
Connect the second register to a fixed output on the right edge.
Use a package buffer that does not consume a register or LUT site.

## Execution

Assign virtual positions with the physical Outline capacity planner.
Start the search at the shared preferred tile.
Consider the nearest Manhattan ring that has a free register site.
Record the tile chosen for each register in the capacity history.

## Checks

The first register keeps its preferred tile.
The second chooses the free tile one step toward the output.
Relaxation then shortens the wire further while respecting register capacity.
The registers remain physically unplaced and the output remains fixed.
A separate fixture checks that ordinary overflow also stays in the nearest ring.

## History

The spider workloads showed thousands of target cells crossing tiles during
capacity spreading. The planner scored only previously assigned logic cells.
The fixed output was absent from that set, so enumeration order broke the tie
and sent the second register away from its output. The later relaxation pass
skipped anchored designs even when overflow had stretched their connections.
