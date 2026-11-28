# routing.synth.100k.spider.2clk.mesh.shared

## Workload

[mesh.sv](../../../../placing/spider/100k/2clk/mesh.sv) supplies the 100k design.
Each clock drives a 39 × 40 mesh of 16-bit nodes.
The two physical domains have independent 48-bit input and output buses.
The manifest sets clk_a to 4.52 ns and clk_b to 5.44 ns.
Each mapped register clock must trace to one of those two inputs.

## I/O layout

Both domains use distinct IOBs in the west column.
Each clock has its own bonded MRCC package pin.
The 192 data bits and both clock inputs have distinct pins.
The fixed edge slots exclude the ends of both IOB columns.

## Routing checks

Clock and Const must each finish their admitted loads.
Basic and Moving Trunks must establish ordinary source paths.
Fanouts and Moving destinations must finish the other sink branches.
The final admitted cell count and total clock sink coverage are checked.

## Reproduction

`ctest --test-dir build -R '^routing\.synth\.100k\.spider\.2clk\.mesh\.shared$' --output-on-failure`

## History
Added with the dual-clock spider placement workloads.
