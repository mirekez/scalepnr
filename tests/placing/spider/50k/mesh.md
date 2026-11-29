# 50k/mesh

This tier exercises many chunks on a grid with thousands of tiles.

## Fixture

Use a 39 × 40 mesh with 16 registered bits per node.
Each node mixes north, south, east and west neighbors on every clock.
North and west boundary nodes take inputs from the data bus.
Six taps along the last row drive the output bus.
The setup period is 6 ns for every mesh size.

## Execution

Run placing.spider.50k.mesh.tight with opposite-edge data pins.
Run placing.spider.50k.mesh.bangle with both buses on the west edge.
Run placing.spider.50k.mesh.random with seeded perimeter pins.
The three placements share a single Yosys netlist.

## Checks

Compare occupied tiles and data-wire distances at Outline and final placement.
Core wire length shows how much of the four-neighbor locality survives.
Check package pin positions, legal capacity and frozen chunks throughout.
Check setup WNS and TNS after the last placement chunk.

## History

Added with the first four-tier spider matrix.
See the [suite instructions](../README.md) for artifacts and CSV reporting.
