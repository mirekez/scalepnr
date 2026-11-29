# 100k/mesh

This tier checks full-size layout quality across roughly one hundred chunks.

## Fixture

Use a 55 × 57 mesh with 16 registered bits per node.
Each node mixes north, south, east and west neighbors on every clock.
North and west boundary nodes take inputs from the data bus.
Six taps along the last row drive the output bus.
The setup period is 6 ns for every mesh size.

## Execution

Run placing.spider.100k.mesh.tight with opposite-edge data pins.
Run placing.spider.100k.mesh.bangle with both buses on the west edge.
Run placing.spider.100k.mesh.random with seeded perimeter pins.
The three placements share a single Yosys netlist.

## Checks

Compare occupied tiles and data-wire distances at Outline and final placement.
Core wire length shows how much of the four-neighbor locality survives.
Check package pin positions, legal capacity and frozen chunks throughout.
Check setup WNS and TNS after the last placement chunk.

## History

Added with the first four-tier spider matrix.
This test exposed native stack exhaustion in Estimate and Outline's bunch walks.
See the [deep bunch regression](../../../../src/tests/placing/estimate_design.deep_bunches.md).
See the [suite instructions](../README.md) for artifacts and CSV reporting.
