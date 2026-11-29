# 100k/wide_pipeline

This tier checks full-size layout quality across roughly one hundred chunks.

## Fixture

Use 521 successive 96-bit registered stages.
Each stage mixes four rotations of the previous stage’s data.
The first stage reads the data bus and the last stage drives the output.
The register boundaries keep the stage sequence through synthesis.
The setup period is 5 ns for every pipeline size.

## Execution

Run placing.spider.100k.wide_pipeline.tight with opposite-edge data pins.
Run placing.spider.100k.wide_pipeline.bangle with both buses on the west edge.
Run placing.spider.100k.wide_pipeline.random with seeded perimeter pins.
The three placements share a single Yosys netlist.

## Checks

Compare occupied tiles and data-wire distances at Outline and final placement.
Core wire length shows how close the placement keeps adjacent stages.
Check package pin positions, legal capacity and frozen chunks throughout.
Check setup WNS and TNS after the last placement chunk.

## History

Added with the first four-tier spider matrix.
The tight and bangle runs revealed long connections after capacity spreading.
See the [fixed-pin locality regression](../../../../src/tests/placing/outline_design.anchored_capacity.md).
See the [suite instructions](../README.md) for artifacts and CSV reporting.
