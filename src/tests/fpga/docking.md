# docking

Exercise bounded combinatorial Grounding and Takeoff.

## Fixture

The aggregate covers boundaries, cycles, ownership and endpoints.
Inter-Tile relay corridors also reject synthetic SRC-to-DST self-landings.

## Checks

Full Docking reads directional masks independently and preserves unrelated occupied resources.
Inbound detours and source LOCALs follow the fixed Grounding window and check physical predecessors before testing relay switches.
A rejected Takeoff placement lets recursion continue to the next legal candidate.
Keep backward cycle checks active outside the sink window and index the occupied jump for late Takeoff.
The 4,102-Tile fixture distinguishes a work cutoff from exhausted topology and reports the suffix from its deepest Crossbar.
Backward search and materialized routes admit three Tile visits and reject the fourth.
A relay LOCAL and JOINT with the same numeric ID must stay distinct in both mask widths.
The closed bridge cycle must exhaust, and the open version must emit the typed exit.

## Directional contract

Forward routing reads SRC deadends, and reverse routing reads DST deadends.
Only TraceRouteForward and TraceRouteBackward write the respective masks.

## Failure evidence and history

Cycle rejection must occur without retaining a duplicate negative cache.
Preserve unrelated leases and occupied transit when reverse search cannot prove Takeoff.
The long fixture protects the compact backward stack and the complete suffix assembled from it.
