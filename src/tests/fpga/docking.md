# docking

Exercise bounded combinatorial Grounding and Takeoff.

## Fixture

The aggregate covers boundaries, cycles, ownership and endpoints.
The in-window corridor checks the explicit jump budget independently of its geometry.

## Checks

Full Docking reads directional masks independently of physical occupancy.
Inbound detours and source LOCALs follow the fixed Grounding window.
Unrelated occupied resources must remain unchanged.
A rejected Takeoff placement lets recursion continue to the next legal candidate.
A failed Grounding call visits the sink's seeds once and reports zero forward expansions.
The late Takeoff fixture supplies the complete reverse index for its occupied jump.

## Directional contract

Forward routing reads SRC deadends, and reverse routing reads DST deadends.
Only TraceRouteForward and TraceRouteBackward write the respective masks.

## Failure evidence

Lost valid completion indicates a wrong directional filter or a missed recursive alternative.
Changed unrelated masks indicate an incorrect lease restoration.

Reverse search preserves occupied transit when it cannot prove Takeoff.
Updated the isolated boundary and hop-budget controls for sink-originated Grounding.
