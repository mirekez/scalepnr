# routing.synth.100k.spider.wide_pipeline.bangle

## Workload

[wide_pipeline.sv](../../../placing/spider/100k/wide_pipeline.sv) supplies the 100k workload.
The 521-stage pipeline carries a 96-bit word.
Each stage mixes four rotations of the preceding word.
The stage registers share a 5 ns clock.
The last stage drives the entire output bus.

## I/O layout

The clock and both data buses share separate sites in the west IOB column.
The clock uses a bonded MRCC input on the Artix-7 package.
The 96 input bits and 96 output bits each have a distinct package pin.
The generated constraints.tcl records every pin assignment.

## Routing checks

Clock connects the mapped register loads and Const serves local constant pins.
Basic and Moving Trunks establish ordinary driver paths.
Fanouts and Moving destinations must finish the outstanding sink branches.
The test checks routed clock loads and the final admitted cell count.

## Reproduction

`ctest --test-dir build -R '^routing\.synth\.100k\.spider\.wide_pipeline\.bangle$' --output-on-failure`

## History
Added to the long routing evaluation with the placement spider workloads.
