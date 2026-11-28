# routing.synth.100k.spider.2clk.wide_pipeline.split

## Workload

[wide_pipeline.sv](../../../../placing/spider/100k/2clk/wide_pipeline.sv) supplies the 100k design.
Each clock drives a 521-stage registered pipeline.
The two physical domains have independent 48-bit input and output buses.
The manifest sets clk_a to 3.7 ns and clk_b to 4.92 ns.
Each mapped register clock must trace to one of those two inputs.

## I/O layout

Domain A uses west IOBs and domain B uses east IOBs.
Each clock has its own bonded MRCC package pin.
The 192 data bits and both clock inputs have distinct pins.
The fixed edge slots exclude the ends of both IOB columns.

## Routing checks

Clock and Const must each finish their admitted loads.
Basic and Moving Trunks must establish ordinary source paths.
Fanouts and Moving destinations must finish the other sink branches.
The final admitted cell count and total clock sink coverage are checked.

## Reproduction

`ctest --test-dir build -R '^routing\.synth\.100k\.spider\.2clk\.wide_pipeline\.split$' --output-on-failure`

## History
Added with the dual-clock spider placement workloads.
