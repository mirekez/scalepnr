# routing.synth.100k.spider.2clk.wide_pipeline.random

## Workload

[wide_pipeline.sv](../../../../placing/spider/100k/2clk/wide_pipeline.sv) supplies the 100k design.
Each clock drives a 521-stage registered pipeline.
The two physical domains have independent 48-bit input and output buses.
The manifest sets clk_a to 3.7 ns and clk_b to 4.92 ns.
Each mapped register clock must trace to one of those two inputs.

## I/O layout

Seed 314159 draws distinct pins from both bonded columns.
Each clock has its own bonded MRCC package pin.
The 192 data bits and both clock inputs have distinct pins.
The deterministic allocation can be reproduced from the package pin list.

## Routing checks

Clock and Const must each finish their admitted loads.
Basic and Moving Trunks must establish ordinary source paths.
Fanouts and Moving destinations must finish the other sink branches.
The final admitted cell count and total clock sink coverage are checked.

## Reproduction

`ctest --test-dir build -R '^routing\.synth\.100k\.spider\.2clk\.wide_pipeline\.random$' --output-on-failure`

## History
Added with the dual-clock spider placement workloads.
