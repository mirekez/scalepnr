# 100k/2clk/wide_pipeline

Compare the spatial and setup timing effects of clock-domain pin layouts at 100k cells.

## Fixture

Each clock drives a 48-bit pipeline with 521 registered stages.
Each domain has its own 48-bit input and output and an independently constrained clock.
Both domains share the same physical device and placement resource budget.
Yosys maps the workload once for all three layouts.

## Execution

Run placing.spider.100k.2clk.wide_pipeline.split with one domain on each edge.
Run placing.spider.100k.2clk.wide_pipeline.shared with both domains on the west edge.
Run placing.spider.100k.2clk.wide_pipeline.random with seeded perimeter sites.
Each run performs global Outline and completes every placement chunk.

## Checks

Trace each synthesized bus through mapped logic to the correct inputs and clock.
Check fixed pins, register density by domain and legal placement through each stage.
Record projected and final WNS and TNS for each capture clock.
Compare the number of tiles occupied by each domain and by both domains together.
Check the final setup slack and compare the I/O wire lengths for both domains.

## History

Added with the independent-clock extensions to the spider matrix.
See the [suite instructions](../../README.md) for layouts, artifacts, and CSV reporting.
