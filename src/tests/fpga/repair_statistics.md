# repair_statistics
Verify Repair profiling and preserve the expected routed paths.
Reuse the retained-GAP source completion policy fixture.
Run the same four repairs with profiling disabled and enabled.
Two corridor lengths exercise different amounts of routing work.
Each length includes an allowed-cut and a refused-cut case.
Disabled profiling must leave repair call counters at zero.
An unrelated net filter must suppress both GAP and source counters.
A binding-name filter must select the intended connection.
Filtering must not depend only on the logical net name.
Count eight GAP calls across the four selected cases.
Count four immediately cancelled calls.
Count four real free source searches.
Do not report any reused cached frontiers.
Count two successful GAP completions.
Count two successful source completions.
Success counts must agree with installed complete routes.
The straight corridors must not require repeated node expansions.
Count common nodes visited by GAP and source searches within their unique counts.
The existing GAP walker reports its parent reconstruction work.
Recursive source leasing must report zero parent-chain lease checks.
Preserve completed paths, refused cuts, callback counts, and owner audits.
Reconnect a retained Grounding across two reverse SRC expansions.
Check the installed path and the numeric predecessor decision.
Require reverse phase time in both binding records and stage totals.
Print totals using the documented parseable repair record format.
The record must identify its supplied context and GAP call count.
Resetting profiling must clear accumulated counters.
History tracked one uncached source search per repair and the profiling filters.
The retained Grounding case added reverse timing and decision coverage.
