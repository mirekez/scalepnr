# docking

Exercise bounded combinatorial Grounding and Takeoff.

## Fixture

The aggregate covers boundaries, cycles, ownership and endpoints.
Inter-Tile relay corridors also reject synthetic SRC-to-DST self-landings.

## Checks

Full Docking reads directional masks independently of physical occupancy.
Inbound detours and source LOCALs follow the fixed Grounding window.
Unrelated occupied resources must remain unchanged.
A rejected Takeoff placement lets recursion continue to the next legal candidate.
A free departure outside the sink window keeps the backward cycle check active.
The late Takeoff fixture supplies the complete reverse index for its occupied jump.
The long linear fixture distinguishes a work cutoff from exhausted topology.
Its diagnostic suffix starts at the deepest visited Crossbar and ends at the input.
A relay LOCAL and JOINT with the same numeric ID must stay distinct in both mask widths.
The closed bridge cycle must exhaust, and the open version must emit the typed exit.

## Directional contract

Forward routing reads SRC deadends, and reverse routing reads DST deadends.
Only TraceRouteForward and TraceRouteBackward write the respective masks.

## Failure evidence and history

Cycle rejection must occur without retaining a duplicate negative cache.
Preserve unrelated leases and occupied transit when reverse search cannot prove Takeoff.
The cycle fixture covers saturated anchors, and the deepest backward suffix is now assembled on return.
