# routing.synth.100k.spider.mesh.bangle

## Workload

[mesh.sv](../../../placing/spider/100k/mesh.sv) supplies the 100k workload.
The 55 × 57 mesh has 16 registered bits per node.
North and west boundary nodes receive data from the input bus.
Each interior node mixes four neighbors on a 6 ns clock.
Six taps on the last row drive the output bus.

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

`ctest --test-dir build -R '^routing\.synth\.100k\.spider\.mesh\.bangle$' --output-on-failure`

## History
Added to the long routing evaluation with the placement spider workloads.
